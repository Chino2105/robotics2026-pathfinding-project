#! usr/bin/env python3

import rospy
import math
from robotics2026_pathfinding_project.srv import Objective, ObjectiveResponse, MoveRequest
from sensor_msgs.msg import LaserScan



class Goal:
        def __init__(self, x, y, slope, open_len):
                self.x = x
                self.y = y
                self.slope = slope
                self.open_len = open_len
                self.next = []
                self.modified = False
        
        def isModified(self):
                return self.modified
                
class PathTree:
        def __init__(self, finalGoal):
                self.finalGoal = finalGoal
                self.curGoal = Goal(0, 0, 0, 0.5)
                self.goalStack = []
                self.goalStack.append(self.curGoal)
                self.empty = False
        
        def addNew(self, x, y, slope, open_len=0.5):
                self.curGoal.next.append(Goal(x, y, slope, open_len))
                self.curGoal.modified = True
        
        def goNext(self):
                goal_next = Goal(0, 0, 0, 0)
                if len(self.curGoal.next) == 0:
                        goal_next = self.goBack()
                else:
                        goal_next = self.curGoal.next[0]
                        smallest = goal_next
                        smallestDist = math.sqrt(math.pow(self.finalGoal.x - goal_next.x, 2) + math.pow(self.finalGoal.y - goal_next.y, 2))
                        for i in self.curGoal.next:
                                tempDist = math.sqrt(math.pow(self.finalGoal.x - i.x, 2) + math.pow(self.finalGoal.y - i.y, 2))
                                if tempDist < smallestDist:
                                        smallest = i
                                        smallestDist = tempDist
                        self.curGoal = smallest
                        self.goalStack.append(self.curGoal)
                        goal_next = smallest
                        
                return goal_next
        
        def goBack(self):
                if self.curGoal == self.goalStack[0]:
                        self.empty = True
                else:
                        back = self.goalStack.pop()
                        self.curGoal = self.goalStack[len(self.goalStack)-1]
                        self.curGoal.next.remove(back)
                return self.curGoal
        def isEmpty(self):
                return self.empty
        
class PathFinder:
        def __init__(self):
                
                self.objective_in = rospy.Service('set_objective', Objective, self.path_to_objective)
                self.lidar_in = rospy.Subscriber("/scan", LaserScan, self.lidar_callback)
                
                self.lidar_scan = LaserScan()
                
        def move_request(self, x, y):
                rospy.wait_for_service("move_to_waypoint")
                try:
                        move_robot = rospy.ServiceProxy("move_to_waypoint", MoveRequest)
                        movement = move_robot(x, y)
                        return movement.success
                except rospy.ServiceException as e:
                        print("Service call failed: %s"%e)
                
        def lidar_callback(self, data):
                self.lidar_scan = data
                
        def compare_min_dist(self, distance_input, min_distance):
                out = False
                if not self.is_valid_dist(distance_input) or distance_input >= min_distance:
                        out = True
                return out
        
        def is_valid_dist(self, dist_input):
                if math.isinf(dist_input) or math.isnan(dist_input):
                        return False
                if dist_input <= 0.33:
                        return False
                return True
        
        def clear_index_start(self, dist, angle, lidar):
                half_ang = math.atan2(0.25, max(dist, 0.1))
                return int(((angle - half_ang) - lidar.angle_min) / lidar.angle_increment)
        
        def clear_index_end(self, dist, angle, lidar):
                half_ang = math.atan2(0.25, max(dist, 0.1))
                return int(((angle + half_ang) - lidar.angle_min) / lidar.angle_increment)
        
        def clear_check(self, dist, angle, lidar):
                if lidar is None or len(lidar.ranges) == 0:
                        return False
                start = max(0, self.clear_index_start(dist, angle, lidar))
                end = min(len(lidar.ranges) - 1, self.clear_index_end(dist, angle, lidar))
                dist_safe_margin = max(dist + 0.15, 0.45)
                
                for clear_index in range(start, end + 1):
                        cur = lidar.ranges[clear_index]
                        if not self.compare_min_dist(cur, dist_safe_margin):
                                return False
                return True
        
        def opening_add(self, ind_left, lidar, tree):
                
                left = lidar.ranges[ind_left]
                right = 0.0
                ind_right = ind_left
                found = False
                while ind_right < len(lidar.ranges) and not found:
                        if self.is_valid_dist(lidar.ranges[ind_right]):
                                right = lidar.ranges[ind_right]
                                found = True
                        else:
                                ind_right += 1
                
                robot_left_ang = lidar.angle_min + (ind_left * lidar.angle_increment)
                left_x = tree.curGoal.x + left * math.cos(robot_left_ang)
                left_y = tree.curGoal.y + left * math.sin(robot_left_ang)

                robot_right_ang = lidar.angle_min + (ind_right * lidar.angle_increment)
                right_x = tree.curGoal.x + right * math.cos(robot_right_ang)
                right_y = tree.curGoal.y + right * math.sin(robot_right_ang)

                slope = (right_y - left_y) / (right_x - left_x) if not math.isclose(right_x, left_x, abs_tol=1e-6) else 1e6
                dist = math.hypot(right_x - left_x, right_y - left_y)

                mid_x = (right_x + left_x) / 2.0
                mid_y = (right_y + left_y) / 2.0

                if dist >= 0.5 and mid_x > 0 and mid_x <= 15 and mid_y >= -7.5 and mid_y <= 7.5:
                        tree.addNew(mid_x, mid_y, slope, dist / 2.0)

        def path_to_objective(self, obj):

                goal_tree = PathTree(obj)
                at_objective = False
        
                while not at_objective and not goal_tree.isEmpty() and not rospy.is_shutdown():
        
                        dist_to_obj = math.dist((goal_tree.curGoal.x, goal_tree.curGoal.y), (obj.x, obj.y))
                        angle_to_obj = math.atan2(obj.y - goal_tree.curGoal.y, obj.x - goal_tree.curGoal.x)
                        cur_location = goal_tree.curGoal
                        cur_scan = self.lidar_scan
        
                        # if we have a clear path to the objective, go there
                        if self.clear_check(dist_to_obj, angle_to_obj, cur_scan):
                                goal_tree.addNew(obj.x, obj.y, (-1/math.tan(angle_to_obj) if not math.isclose(math.tan(angle_to_obj), 0.0, abs_tol=1e-6) else 1e6), 0.5)
                        elif self.clear_check(dist_to_obj - 0.4, angle_to_obj, cur_scan):
                                if obj.x - goal_tree.curGoal.x == 0:
                                        goal_tree.addNew(obj.x, obj.y - 0.4, (-1/math.tan(angle_to_obj) if not math.isclose(math.tan(angle_to_obj), 0.0, abs_tol=1e-6) else 1e6), 0.5)
                                else:
                                        rise_run_obj = (obj.y - goal_tree.curGoal.y) / (obj.x - goal_tree.curGoal.x)
                                        adjust_obj_x = goal_tree.curGoal.x + (dist_to_obj - 0.4)/(math.sqrt(1 + math.pow(rise_run_obj, 2)))
                                        adjust_obj_y = goal_tree.curGoal.y + (dist_to_obj - 0.4) * (rise_run_obj)/(math.sqrt(1 + math.pow(rise_run_obj, 2)))
                                        goal_tree.addNew(adjust_obj_x, adjust_obj_y, (-1/math.tan(angle_to_obj) if not math.isclose(math.tan(angle_to_obj), 0.0, abs_tol=1e-6) else 1e6), 0.5)
                        elif len(goal_tree.curGoal.next) == 0 and not goal_tree.curGoal.isModified():
                                last = 0.0
                                index = 0
                                while index < len(cur_scan.ranges):
                                        if not self.is_valid_dist(cur_scan.ranges[index]) and self.is_valid_dist(last):
                                                self.opening_add(index, cur_scan, goal_tree)
                                        last = cur_scan.ranges[index]
                                        index += 1
                                                
                        next_goal = goal_tree.goNext()
                        dist_to_goal = math.dist((cur_location.x, cur_location.y), (next_goal.x, next_goal.y))
                        angle_to_goal = math.atan2((next_goal.y - cur_location.y), (next_goal.x - cur_location.x))

                        if self.clear_check(dist_to_goal, angle_to_goal, cur_scan):
                                success = self.move_request(next_goal.x, next_goal.y)
                                if success and math.isclose(next_goal.x, obj.x, abs_tol=0.05) and math.isclose(next_goal.y, obj.y, abs_tol=0.05):
                                        at_objective = True
                                if not success:
                                        backtrack = goal_tree.goBack()
                                        self.move_request(backtrack.x, backtrack.y)
                        else:
                                inverse_slope = (-1 / next_goal.slope if not math.isclose(next_goal.slope, 0.0, abs_tol=1e-6) else 1e6)
                                sign_mod = -1
                                if next_goal.slope < 0:
                                        sign_mod = 1
                                sub_one_x_mod = 0.4 / math.sqrt(1 + math.pow(inverse_slope, 2))
                                sub_one_y_mod = (0.4 * inverse_slope) / math.sqrt(1 + math.pow(inverse_slope, 2))

                                sub_one_x_pos = next_goal.x + sub_one_x_mod
                                sub_one_y_pos = next_goal.y + sub_one_y_mod
                                dist_sub_one_pos = math.dist((cur_location.x, cur_location.y), (sub_one_x_pos, sub_one_y_pos))
                                dist_one_goal_pos = math.dist((next_goal.x, next_goal.y), (sub_one_x_pos, sub_one_y_pos))
                                ang_sub_one_pos = math.atan2((sub_one_y_pos - cur_location.y), (sub_one_x_pos - cur_location.x))
                                ang_one_goal_pos = math.atan2((next_goal.y - sub_one_y_pos), (next_goal.x - sub_one_x_pos))

                                sub_one_x_neg = next_goal.x - sub_one_x_mod
                                sub_one_y_neg = next_goal.y - sub_one_y_mod
                                dist_sub_one_neg = math.dist((cur_location.x, cur_location.y), (sub_one_x_neg, sub_one_y_neg))
                                dist_one_goal_neg = math.dist((next_goal.x, next_goal.y), (sub_one_x_neg, sub_one_y_neg))
                                ang_sub_one_neg = math.atan2((sub_one_y_neg - cur_location.y), (sub_one_x_neg - cur_location.x))
                                ang_one_goal_neg = math.atan2((next_goal.y - sub_one_y_neg), (next_goal.x - sub_one_x_neg))

                                if self.clear_check(dist_sub_one_pos, ang_sub_one_pos, cur_scan):
                                        success = self.move_request(sub_one_x_pos, sub_one_y_pos)
                                        if success and self.clear_check(dist_one_goal_pos, ang_one_goal_pos, cur_scan):
                                                success = self.move_request(next_goal.x, next_goal.y)
                                                if success and math.isclose(next_goal.x, obj.x, abs_tol=0.05) and math.isclose(next_goal.y, obj.y, abs_tol=0.05):
                                                        at_objective = True
                                                if not success:
                                                        self.move_request(sub_one_x_pos, sub_one_y_pos)
                                                        backtrack = goal_tree.goBack()
                                                        self.move_request(backtrack.x, backtrack.y)
                                        else:
                                                backtrack = goal_tree.goBack()
                                                self.move_request(backtrack.x, backtrack.y)
                                elif self.clear_check(dist_sub_one_neg, ang_sub_one_neg, cur_scan):
                                        success = self.move_request(sub_one_x_neg, sub_one_y_neg)
                                        if success and self.clear_check(dist_one_goal_neg, ang_one_goal_neg, cur_scan):
                                                success = self.move_request(next_goal.x, next_goal.y)
                                                if success and math.isclose(next_goal.x, obj.x, abs_tol=0.05) and math.isclose(next_goal.y, obj.y, abs_tol=0.05):
                                                        at_objective = True
                                                if not success:
                                                        self.move_request(sub_one_x_neg, sub_one_y_neg)
                                                        backtrack = goal_tree.goBack()
                                                        self.move_request(backtrack.x, backtrack.y)
                                        else:
                                                backtrack = goal_tree.goBack()
                                                self.move_request(backtrack.x, backtrack.y)
                                else:
                                        sub_two_x = next_goal.x + sign_mod * (next_goal.open_len + 0.4 / math.sqrt(1 + math.pow(next_goal.slope, 2)))
                                        sub_two_y = next_goal.y + sign_mod * (next_goal.open_len + (0.4 * next_goal.slope) / math.sqrt(1 + math.pow(next_goal.slope, 2)))
                                        dist_sub_two = math.dist((cur_location.x, cur_location.y), (sub_two_x, sub_two_y))
                                        ang_sub_two = math.atan2((sub_two_y - cur_location.y), (sub_two_x - cur_location.x))

                                        dist_two_one_pos = math.dist((sub_two_x, sub_two_y), (sub_one_x_pos, sub_one_y_pos))
                                        ang_two_one_pos = math.atan2((sub_one_y_pos - sub_two_y), (sub_one_x_pos - sub_two_x))
                                        dist_two_one_neg = math.dist((sub_two_x, sub_two_y), (sub_one_x_neg, sub_one_y_neg))
                                        ang_two_one_neg = math.atan2((sub_one_y_neg - sub_two_y), (sub_one_x_neg - sub_two_x))

                                        if self.clear_check(dist_sub_two, ang_sub_two, cur_scan):
                                                success = self.move_request(sub_two_x, sub_two_y)
                                                if not success:
                                                        backtrack = goal_tree.goBack()
                                                        self.move_request(backtrack.x, backtrack.y)
                                                elif self.clear_check(dist_two_one_pos, ang_two_one_pos, cur_scan):
                                                        success = self.move_request(sub_one_x_pos, sub_one_y_pos)
                                                        if not success:
                                                                self.move_request(sub_two_x, sub_two_y)
                                                                backtrack = goal_tree.goBack()
                                                                self.move_request(backtrack.x, backtrack.y)
                                                        elif self.clear_check(dist_one_goal_pos, ang_one_goal_pos, cur_scan):
                                                                success = self.move_request(next_goal.x, next_goal.y)
                                                                if success and math.isclose(next_goal.x, obj.x, abs_tol=0.05) and math.isclose(next_goal.y, obj.y, abs_tol=0.05):
                                                                        at_objective = True
                                                                if not success:
                                                                        self.move_request(sub_one_x_pos, sub_one_y_pos)
                                                                        self.move_request(sub_two_x, sub_two_y)
                                                                        backtrack = goal_tree.goBack()
                                                                        self.move_request(backtrack.x, backtrack.y)
                                                elif self.clear_check(dist_two_one_neg, ang_two_one_neg, cur_scan):
                                                        success = self.move_request(sub_one_x_neg, sub_one_y_neg)
                                                        if not success:
                                                                self.move_request(sub_two_x, sub_two_y)
                                                                backtrack = goal_tree.goBack()
                                                                self.move_request(backtrack.x, backtrack.y)
                                                        elif self.clear_check(dist_one_goal_neg, ang_one_goal_neg, cur_scan):
                                                                success = self.move_request(next_goal.x, next_goal.y)
                                                                if success and math.isclose(next_goal.x, obj.x, abs_tol=0.05) and math.isclose(next_goal.y, obj.y, abs_tol=0.05):
                                                                        at_objective = True
                                                                if not success:
                                                                        self.move_request(sub_one_x_neg, sub_one_y_neg)
                                                                        self.move_request(sub_two_x, sub_two_y)
                                                                        backtrack = goal_tree.goBack()
                                                                        self.move_request(backtrack.x, backtrack.y)

                output = ObjectiveResponse(f"Pathing to [{obj.x}, {obj.y}] Failed!")
                if at_objective:
                        output = ObjectiveResponse(f"Successfully pathed to [{obj.x}, {obj.y}]")
                return output

if __name__ == "__main__":
        rospy.init_node("project_main")
        node = PathFinder()
        rospy.spin()
