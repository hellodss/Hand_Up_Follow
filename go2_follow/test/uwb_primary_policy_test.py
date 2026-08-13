#!/usr/bin/env python3
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from go2_follow.msg import FollowCommand, SelectedTarget, TrackedTarget, UwbState


class UwbPrimaryPolicyTest:
    def __init__(self):
        self.selected = None
        self.command = None
        self.velocity = None
        self.uwb_pub = rospy.Publisher("uwb/state", UwbState, queue_size=1)
        self.visual_pub = rospy.Publisher("follow/visual_target", TrackedTarget, queue_size=1)
        rospy.Subscriber("follow/selected_target", SelectedTarget, self.on_selected, queue_size=1)
        rospy.Subscriber("follow/command", FollowCommand, self.on_command, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=1)

    def on_selected(self, message):
        self.selected = message

    def on_command(self, message):
        self.command = message

    def on_velocity(self, message):
        self.velocity = message

    def publish_inputs(self, seconds, uwb=None, visual=None):
        deadline = time.monotonic() + seconds
        rate = rospy.Rate(30)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if uwb is not None:
                distance, bearing, available = uwb
                self.uwb_pub.publish(UwbState(distance, bearing, 0, available))
            if visual is not None:
                x, y, valid = visual
                target = TrackedTarget()
                target.header.stamp = rospy.Time.now()
                target.header.frame_id = "base_link"
                target.pose.position.x = x
                target.pose.position.y = y
                target.pose.orientation.w = 1.0
                target.state = TrackedTarget.STATE_TRACKED if valid else TrackedTarget.STATE_NONE
                target.source = TrackedTarget.SOURCE_VISUAL_RANGE
                target.valid = valid
                target.confidence = 0.9
                self.visual_pub.publish(target)
            rate.sleep()

    @staticmethod
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    def run(self):
        deadline = time.monotonic() + 5.0
        while (self.uwb_pub.get_num_connections() == 0 or self.visual_pub.get_num_connections() == 0) \
                and time.monotonic() < deadline:
            rospy.sleep(0.05)
        self.require(self.uwb_pub.get_num_connections() > 0, "UWB adapter did not subscribe")

        rospy.wait_for_service("follow/set_armed", timeout=3.0)
        arm = rospy.ServiceProxy("follow/set_armed", SetBool)

        self.publish_inputs(0.7, uwb=(2.0, 0.4, True), visual=(0.0, 0.0, False))
        self.require(self.selected.mode == SelectedTarget.MODE_FOLLOW, "UWB target must drive FOLLOW")
        self.require(self.selected.target.source == TrackedTarget.SOURCE_UWB, "FOLLOW must select owner target")
        self.require(self.command.vx > 0.2 and self.command.wz > 0.0, "UWB distance/bearing must command motion")
        self.require(abs(self.velocity.linear.x) < 1e-5, "controller must default to disarmed")
        self.require(arm(True).success, "arming service failed")
        self.publish_inputs(0.35, uwb=(2.0, 0.4, True), visual=(0.0, 0.0, False))
        self.require(self.velocity.linear.x > 0.0, "controller must accept FOLLOW velocity")

        self.publish_inputs(0.5, uwb=(2.0, 0.0, True), visual=(2.0, -0.4, True))
        self.require(self.selected.mode == SelectedTarget.MODE_APPROACH, "stable vision must enter APPROACH")
        self.require(self.selected.target.source == TrackedTarget.SOURCE_VISUAL_RANGE,
                     "APPROACH must select visual target")
        self.require(self.command.wz < 0.0, "visual target on right must command negative yaw")

        self.publish_inputs(0.3, uwb=(2.0, 0.0, True), visual=(1.2, 0.0, True))
        self.require(self.selected.mode == SelectedTarget.MODE_HOLD, "reached visual target must HOLD")
        self.require(abs(self.velocity.linear.x) < 1e-5, "HOLD must stop")

        self.publish_inputs(0.8, uwb=(2.0, 0.0, True), visual=(0.0, 0.0, False))
        self.require(self.selected.mode == SelectedTarget.MODE_FOLLOW, "visual loss must fall back to FOLLOW")
        self.require(self.selected.target.source == TrackedTarget.SOURCE_UWB,
                     "visual loss must select owner target")
        self.require(self.velocity.linear.x > 0.0, "UWB fallback must continue following")

        self.publish_inputs(0.7, uwb=(0.0, 0.0, False), visual=(0.0, 0.0, False))
        self.require(not self.selected.target.valid, "loss of both sources must invalidate selection")
        self.require(self.selected.mode == SelectedTarget.MODE_IDLE,
                     "loss of both sources must enter IDLE")
        self.require(abs(self.velocity.linear.x) < 1e-5 and abs(self.velocity.angular.z) < 1e-5,
                     "loss of both sources must stop")


class UwbPrimaryPolicyTestCase(unittest.TestCase):
    def test_uwb_primary_policy(self):
        UwbPrimaryPolicyTest().run()
        rospy.loginfo("uwb_primary policy integration test passed")


if __name__ == "__main__":
    rospy.init_node("uwb_primary_policy_test")
    rostest.rosrun("go2_follow", "uwb_primary_policy", UwbPrimaryPolicyTestCase)
