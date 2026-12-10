#!/usr/bin/env python3
import rospy
from yahboomcar_msgs.msg import ArmJoint
from robotics2026_pathfinding_project.srv import Objective


class ArmController:
    def __init__(self):
        self.arm_pub = rospy.Publisher('/TargetAngle', ArmJoint, queue_size=10)
        rospy.sleep(0.5)

        # Preset joint arrays: [J1, J2, J3, J4, J5, J6(gripper: ~30 open, ~135 closed)]
        self.CARRY_OPEN   = [90.0, 145.0, 0.0, 45.0, 90.0, 30.0]
        self.CARRY_CLOSED = [90.0, 145.0, 0.0, 45.0, 90.0, 135.0]
        self.REACH_OPEN   = [90.0, 60.0, 45.0, 30.0, 90.0, 30.0]
        self.REACH_CLOSED = [90.0, 60.0, 45.0, 30.0, 90.0, 135.0]

    def move_joints(self, joints, run_time=1000):
        msg = ArmJoint()
        msg.id = 0
        msg.run_time = run_time
        msg.angle = 0.0
        msg.joints = joints
        self.arm_pub.publish(msg)
        rospy.sleep(run_time / 1000.0 + 0.4)

    def grab_cube(self):
        rospy.loginfo("Lowering arm to grab cube...")
        self.move_joints(self.REACH_OPEN, 1200)
        self.move_joints(self.REACH_CLOSED, 800)
        self.move_joints(self.CARRY_CLOSED, 1200)

    def drop_cube(self):
        rospy.loginfo("Lowering arm to drop cube...")
        self.move_joints(self.REACH_CLOSED, 1200)
        self.move_joints(self.REACH_OPEN, 800)
        self.move_joints(self.CARRY_OPEN, 1200)


def run_mission():
    rospy.init_node('arm_mission_node')
    arm = ArmController()

    rospy.wait_for_service('set_objective')
    go_to = rospy.ServiceProxy('set_objective', Objective)

    # Start holding the Red Cube
    rospy.loginfo("Holding Red Cube in carry pose...")
    arm.move_joints(arm.CARRY_CLOSED, 1000)

    # Leg 1: Deliver Red Cube to Drop-off A
    rospy.loginfo("Leg 1: Navigating to Red Cube Drop-off (0.8, 0.0)...")
    res = go_to(0.8, 0.0)
    rospy.loginfo(res.response)
    arm.drop_cube()

    # Leg 2: Go to Green Cube Pick-up B
    rospy.loginfo("Leg 2: Navigating to Green Cube Pick-up (0.8, 0.6)...")
    res = go_to(0.8, 0.6)
    rospy.loginfo(res.response)
    arm.grab_cube()

    # Leg 3: Deliver Green Cube to Drop-off C
    rospy.loginfo("Leg 3: Navigating to Green Cube Drop-off (0.0, 0.6)...")
    res = go_to(0.0, 0.6)
    rospy.loginfo(res.response)
    arm.drop_cube()

    rospy.loginfo("Multi-cube mission complete!")


if __name__ == '__main__':
    run_mission()
