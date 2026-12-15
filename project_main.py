#!/usr/bin/env python3
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion

import rospy
from yahboomcar_msgs.msg import ArmJoint
import math
from robotics2026_pathfinding_project.srv import Objective, ObjectiveResponse, MoveRequest
from sensor_msgs.msg import LaserScan


class Goal:
    def __init__(self, x, y, slope=0.0, open_len=0.5):
        self.x = x
        self.y = y
        self.slope = slope
        self.open_len = open_len
        self.next = []
        self.expanded = False
        self.spins = 0


class PathTree:
    def __init__(self, finalGoal):
        self.finalGoal = finalGoal
        self.curGoal = Goal(0.0, 0.0)
        self.goalStack = [self.curGoal]
        self.visited = []
        self.empty = False

    def addNew(self, x, y, slope=0.0, open_len=0.5):
        self.curGoal.next.append(Goal(x, y, slope, open_len))

    def isEmpty(self):
        return self.empty


class PathFinder:
    def __init__(self):
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=5)
        self.arm_pub = rospy.Publisher("/TargetAngle", ArmJoint, queue_size=10)
        self.objective_in = rospy.Service("set_objective", Objective, self.path_to_objective)
        self.lidar_in = rospy.Subscriber("/scan", LaserScan, self.lidar_callback)
        rospy.Subscriber("/odom", Odometry, self.odom_callback)

        self.lidar_scan = None
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.got_odom = False

    def move_request(self, x, y):
        rospy.wait_for_service("move_to_waypoint")
        try:
            move_robot = rospy.ServiceProxy("move_to_waypoint", MoveRequest)
            return move_robot(x, y).success
        except rospy.ServiceException as e:
            rospy.logerr("Service call failed: %s", e)
            return False

    def odom_callback(self, data):
        self.odom_x = data.pose.pose.position.x
        self.odom_y = data.pose.pose.position.y
        q = data.pose.pose.orientation
        _, _, self.odom_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.got_odom = True

    def lidar_callback(self, data):
        self.lidar_scan = data

    def is_valid_dist(self, dist_input):
        if math.isinf(dist_input) or math.isnan(dist_input):
            return False
        # Filter chassis standoffs (<= 0.24m) while keeping real walls (0.25m+)
        return dist_input > 0.24

    def clear_check(self, dist, rel_angle, lidar):
        if lidar is None or len(lidar.ranges) == 0:
            return False
        if rel_angle < (lidar.angle_min + 0.08) or rel_angle > (lidar.angle_max - 0.08):
            return False
        half_ang = max(math.atan2(0.18, max(dist, 0.1)), 0.21)
        dist_safe_margin = max(dist + 0.10, 0.42)

        for i, cur in enumerate(lidar.ranges):
            ray_ang = lidar.angle_min + i * lidar.angle_increment
            diff = math.atan2(math.sin(ray_ang - rel_angle), math.cos(ray_ang - rel_angle))
            if abs(diff) <= half_ang:
                if self.is_valid_dist(cur) and cur < dist_safe_margin:
                    return False
        return True

    def celebrate_wave(self):
        """Raise arm straight up and do a 'whoop whoop' wave + claw pump on arrival."""
        try:
            rospy.loginfo("Objective reached! Doing celebratory 'whoop whoop' wave...")
            for sid, ang in [(2, 90.0), (3, 90.0), (4, 90.0)]:
                self.arm_pub.publish(ArmJoint(id=sid, run_time=500, angle=ang))
                rospy.sleep(0.15)
            rospy.sleep(0.45)

            for _ in range(2):
                self.arm_pub.publish(ArmJoint(id=4, run_time=300, angle=55.0))
                self.arm_pub.publish(ArmJoint(id=6, run_time=300, angle=40.0))
                rospy.sleep(0.35)
                self.arm_pub.publish(ArmJoint(id=4, run_time=300, angle=125.0))
                self.arm_pub.publish(ArmJoint(id=6, run_time=300, angle=135.0))
                rospy.sleep(0.35)

            for sid, ang in [(6, 90.0), (4, 0.0), (3, 0.0), (2, 135.0)]:
                self.arm_pub.publish(ArmJoint(id=sid, run_time=500, angle=ang))
                rospy.sleep(0.15)
            rospy.sleep(0.45)
        except Exception as e:
            rospy.logwarn("Celebrate wave skipped: %s", e)

    def backup_slightly(self, duration=1.8):
        """Back up ~0.32m when an obstacle blocks forward motion."""
        rospy.loginfo("Backing up to clear obstacle...")
        rate = rospy.Rate(20)
        tw = Twist()
        tw.linear.x = -0.18
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < duration:
            self.cmd_pub.publish(tw)
            rate.sleep()
        self.cmd_pub.publish(Twist())
        rospy.sleep(0.2)

    def rotate_in_place(self, delta_rad):
        """Physically rotate the robot so front LiDAR can scan new angles."""
        target_yaw = math.atan2(math.sin(self.odom_yaw + delta_rad), math.cos(self.odom_yaw + delta_rad))
        rate = rospy.Rate(20)
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - t0).to_sec() < 4.5:
            err = math.atan2(math.sin(target_yaw - self.odom_yaw), math.cos(target_yaw - self.odom_yaw))
            if abs(err) < 0.08:
                break
            tw = Twist()
            tw.angular.z = 0.60 if err > 0 else -0.60
            self.cmd_pub.publish(tw)
            rate.sleep()
        self.cmd_pub.publish(Twist())
        rospy.sleep(0.25)

    def discover_branches(self, cur_x, cur_y, yaw, cur_scan, obj, tree):
        """Scan real front LiDAR FOV for all open corridors & corner openings."""
        candidates = []

        # 1. Corner depth-jump openings (walls ending into side corridors)
        valid_hist = []
        for idx, r in enumerate(cur_scan.ranges):
            if self.is_valid_dist(r):
                if len(valid_hist) >= 4:
                    prev_idx, prev_r = valid_hist[-4]
                    if (r - prev_r) > 0.85 and r > 1.4:
                        raw_ang = cur_scan.angle_min + idx * cur_scan.angle_increment
                        step_ang = yaw + raw_ang + 0.55
                        wp_d = min(prev_r + 0.45, 1.25)
                        candidates.append((wp_d, step_ang, raw_ang + 0.55))
                    elif (prev_r - r) > 0.85 and prev_r > 1.4:
                        raw_ang = cur_scan.angle_min + prev_idx * cur_scan.angle_increment
                        step_ang = yaw + raw_ang - 0.55
                        wp_d = min(r + 0.45, 1.25)
                        candidates.append((wp_d, step_ang, raw_ang - 0.55))
                valid_hist.append((idx, r))

        # 2. Radial sweep across real front FOV (angle_min .. angle_max)
        min_deg = int(math.degrees(cur_scan.angle_min)) + 8
        max_deg = int(math.degrees(cur_scan.angle_max)) - 8
        for deg in range(min_deg, max_deg + 1, 8):
            rel_ang = math.radians(deg)
            world_ang = yaw + rel_ang
            for step_d in [1.25, 0.90, 0.65]:
                if self.clear_check(step_d, rel_ang, cur_scan):
                    candidates.append((step_d, world_ang, rel_ang))
                    break

        # Filter out already-visited waypoints & score by distance to final objective
        scored = []
        for step_d, world_ang, rel_ang in candidates:
            if not self.clear_check(step_d, rel_ang, cur_scan):
                continue
            wx = cur_x + step_d * math.cos(world_ang)
            wy = cur_y + step_d * math.sin(world_ang)
            if any(math.hypot(wx - vx, wy - vy) < 0.45 for vx, vy in tree.visited):
                continue
            dist_to_obj = math.hypot(obj.x - wx, obj.y - wy)
            scored.append((dist_to_obj - 0.15 * step_d, wx, wy))

        scored.sort(key=lambda item: item[0])

        # Keep up to 3 distinct spatial branches so dead-ends have real alternatives
        picked = []
        for _, wx, wy in scored:
            if all(math.hypot(wx - px, wy - py) > 0.55 for px, py in picked):
                picked.append((wx, wy))
            if len(picked) == 3:
                break

        for wx, wy in picked:
            tree.visited.append((wx, wy))
            tree.addNew(wx, wy)
            rospy.loginfo("Added branch waypoint: (%.2f, %.2f)", wx, wy)

        tree.curGoal.expanded = True

    def path_to_objective(self, obj):
        while (self.lidar_scan is None or not self.got_odom) and not rospy.is_shutdown():
            rospy.sleep(0.05)

        tree = PathTree(obj)
        tree.curGoal.x = self.odom_x
        tree.curGoal.y = self.odom_y
        tree.visited.append((self.odom_x, self.odom_y))

        max_steps = 24
        steps = 0
        direct_failed_at = []

        while not tree.isEmpty() and steps < max_steps and not rospy.is_shutdown():
            steps += 1
            cur_x = self.odom_x
            cur_y = self.odom_y
            yaw = self.odom_yaw
            cur_scan = self.lidar_scan

            # Check if already within 0.65m of final objective
            dist_to_obj = math.hypot(obj.x - cur_x, obj.y - cur_y)
            if dist_to_obj <= 0.65:
                rospy.loginfo("Arrived within 0.65m of objective (%.2f, %.2f)!", obj.x, obj.y)
                self.celebrate_wave()
                return ObjectiveResponse(f"Successfully pathed to [{obj.x}, {obj.y}]")

            world_ang_to_obj = math.atan2(obj.y - cur_y, obj.x - cur_x)
            rel_ang_to_obj = math.atan2(math.sin(world_ang_to_obj - yaw), math.cos(world_ang_to_obj - yaw))

            # 1. Direct line of sight to final objective
            already_tried_direct = any(math.hypot(cur_x - fx, cur_y - fy) < 0.65 for fx, fy in direct_failed_at)
            if not already_tried_direct and self.clear_check(dist_to_obj, rel_ang_to_obj, cur_scan):
                rospy.loginfo("Direct path clear to objective (%.2f, %.2f)", obj.x, obj.y)
                if self.move_request(obj.x, obj.y):
                    self.celebrate_wave()
                return ObjectiveResponse(f"Successfully pathed to [{obj.x}, {obj.y}]")
                direct_failed_at.append((cur_x, cur_y))
                self.backup_slightly()
                continue

            # 2. Expand open branches from current waypoint if not yet expanded
            if not tree.curGoal.expanded:
                self.discover_branches(cur_x, cur_y, yaw, cur_scan, obj, tree)

            # 3. If front FOV found zero open branches (e.g. facing a wall), physically spin 120 deg to look around
            if len(tree.curGoal.next) == 0 and tree.curGoal.spins < 2:
                tree.curGoal.spins += 1
                rospy.loginfo("No open path in front FOV; rotating 120 deg (%d/2) to scan...", tree.curGoal.spins)
                self.rotate_in_place(2.094)
                tree.curGoal.expanded = False
                continue

            # 4. Dead end (all branches exhausted): physically backtrack to parent waypoint on goalStack
            if len(tree.curGoal.next) == 0:
                if len(tree.goalStack) <= 1:
                    tree.empty = True
                    break
                dead_node = tree.goalStack.pop()
                parent_node = tree.goalStack[-1]
                tree.curGoal = parent_node
                rospy.logwarn("Dead end at (%.2f, %.2f)! Physically backtracking to parent waypoint (%.2f, %.2f)",
                              dead_node.x, dead_node.y, parent_node.x, parent_node.y)
                if not self.move_request(parent_node.x, parent_node.y):
                    self.backup_slightly()
                    self.move_request(parent_node.x, parent_node.y)
                continue

            # 5. Pop the best untried child waypoint and drive to it
            next_goal = tree.curGoal.next.pop(0)
            rospy.loginfo("Driving to waypoint (%.2f, %.2f) [remaining branches here: %d]",
                          next_goal.x, next_goal.y, len(tree.curGoal.next))

            if self.move_request(next_goal.x, next_goal.y):
                # Reached waypoint: push onto goalStack so we can backtrack here later if needed
                next_goal.x = self.odom_x
                next_goal.y = self.odom_y
                tree.curGoal = next_goal
                tree.goalStack.append(next_goal)
            else:
                # Blocked mid-drive: back up slightly and try next sibling branch from here
                rospy.logwarn("Blocked heading to (%.2f, %.2f)! Backing up to try alternate branch.",
                              next_goal.x, next_goal.y)
                self.backup_slightly()
                tree.curGoal.x = self.odom_x
                tree.curGoal.y = self.odom_y

        return ObjectiveResponse(f"Pathing to [{obj.x}, {obj.y}] Failed!")


if __name__ == "__main__":
    rospy.init_node("project_main")
    node = PathFinder()
    rospy.spin()
