#!/usr/bin/env python3
import math
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion

try:
    from robotics2026_pathfinding_project.srv import MoveRequest, MoveRequestResponse
except ImportError:
    MoveRequest = None


class RobotMover:
    def __init__(self, start_service=False):
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/scan', LaserScan, self.scan_callback)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.got_odom = False
        self.latest_scan = None

        self.LINEAR_SPEED = 0.20                      # m/s
        self.ANGULAR_SPEED = 0.60                     # rad/s
        self.STOP_DIST = 0.45                         # meters emergency stop threshold
        self.MIN_VALID_DIST = 0.33                    # ignore front chassis posts
        self.FRONT_MARGIN = math.radians(15.0)        # +/- 15 degree safety cone

        if start_service and MoveRequest is not None:
            self.srv = rospy.Service('move_to_waypoint', MoveRequest, self.handle_service)
            rospy.loginfo("move_to_waypoint (MoveRequest bool) service ready.")

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.got_odom = True

    def scan_callback(self, msg):
        self.latest_scan = msg

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def stop(self):
        self.cmd_pub.publish(Twist())

    def front_is_blocked(self):
        if self.latest_scan is None:
            return True
        scan = self.latest_scan
        for i, dist in enumerate(scan.ranges):
            if math.isinf(dist) or math.isnan(dist) or dist <= self.MIN_VALID_DIST:
                continue
            angle = self.normalize_angle(scan.angle_min + i * scan.angle_increment)
            if abs(angle) <= self.FRONT_MARGIN and dist < self.STOP_DIST:
                return True
        return False

    def move_to(self, target_x, target_y):
        while not self.got_odom and not rospy.is_shutdown():
            rospy.sleep(0.05)

        rate = rospy.Rate(20)
        cmd = Twist()

        # 1. Rotate in place toward (target_x, target_y)
        while not rospy.is_shutdown():
            dx = target_x - self.current_x
            dy = target_y - self.current_y
            if math.hypot(dx, dy) < 0.05:
                self.stop()
                return "arrived"

            target_yaw = math.atan2(dy, dx)
            yaw_err = self.normalize_angle(target_yaw - self.current_yaw)
            if abs(yaw_err) < 0.05:
                self.stop()
                break

            cmd.linear.x = 0.0
            cmd.angular.z = self.ANGULAR_SPEED if yaw_err > 0 else -self.ANGULAR_SPEED
            self.cmd_pub.publish(cmd)
            rate.sleep()

        # 2. Drive straight while checking +/- 15 deg LiDAR safety cone
        while not rospy.is_shutdown():
            if self.front_is_blocked():
                self.stop()
                rospy.logwarn("Obstacle detected within +/- 15 deg cone! Stopping.")
                return "blocked"

            dx = target_x - self.current_x
            dy = target_y - self.current_y
            dist = math.hypot(dx, dy)

            if dist < 0.05:
                self.stop()
                rospy.loginfo("Reached target (%.2f, %.2f)!", target_x, target_y)
                return "arrived"

            target_yaw = math.atan2(dy, dx)
            yaw_err = self.normalize_angle(target_yaw - self.current_yaw)

            cmd.linear.x = self.LINEAR_SPEED
            cmd.angular.z = max(-0.4, min(0.4, 1.5 * yaw_err))
            self.cmd_pub.publish(cmd)
            rate.sleep()

        self.stop()
        return "aborted"

    def move_relative(self, move_up, move_left):
        while not self.got_odom and not rospy.is_shutdown():
            rospy.sleep(0.05)
        return self.move_to(self.current_x + move_up, self.current_y + move_left)

    def handle_service(self, req):
        status = self.move_to(req.x, req.y)
        return MoveRequestResponse(success=(status == "arrived"))


if __name__ == '__main__':
    rospy.init_node('robot_movement_node')
    mover = RobotMover(start_service=True)
    rospy.spin()
