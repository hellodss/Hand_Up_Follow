#!/usr/bin/env python3
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from hand_up_follow.msg import FollowCommand, FollowStatus, SelectedTarget, TrackedTarget


class PolicyTest:
    def __init__(self):
        self.selected = None
        self.command = None
        self.velocity = None
        self.status = None
        self.publisher = rospy.Publisher("follow/visual_target", TrackedTarget, queue_size=1)
        rospy.Subscriber("follow/selected_target", SelectedTarget, self.on_selected, queue_size=1)
        rospy.Subscriber("follow/command", FollowCommand, self.on_command, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=1)
        rospy.Subscriber("follow/status", FollowStatus, self.on_status, queue_size=1)

    def on_selected(self, message):
        self.selected = message

    def on_command(self, message):
        self.command = message

    def on_velocity(self, message):
        self.velocity = message

    def on_status(self, message):
        self.status = message

    def publish_target(self, x, y, valid=True, state=TrackedTarget.STATE_TRACKED, seconds=0.6):
        deadline = time.monotonic() + seconds
        rate = rospy.Rate(30)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            target = TrackedTarget()
            target.header.stamp = rospy.Time.now()
            target.header.frame_id = "base_link"
            target.track_id = 1
            target.pose.position.x = x
            target.pose.position.y = y
            target.pose.orientation.w = 1.0
            target.state = state if valid else TrackedTarget.STATE_NONE
            target.source = TrackedTarget.SOURCE_VISUAL_RANGE
            target.valid = valid
            target.confidence = 0.9
            target.position_variance = 0.25
            self.publisher.publish(target)
            rate.sleep()

    def require(self, condition, message):
        if not condition:
            raise AssertionError(message)

    def run(self):
        deadline = time.monotonic() + 5.0
        while self.publisher.get_num_connections() == 0 and time.monotonic() < deadline:
            rospy.sleep(0.05)
        self.require(self.publisher.get_num_connections() > 0, "behavior manager did not subscribe")

        deadline = time.monotonic() + 2.0
        while self.selected is None and time.monotonic() < deadline:
            rospy.sleep(0.05)
        self.require(self.selected is not None and self.selected.mode == SelectedTarget.MODE_IDLE,
                     "visual policy without a target must be IDLE")

        # Motion is calculated while disarmed, but the physical output stays zero.
        self.publish_target(2.0, 0.0)
        self.require(self.selected.mode == SelectedTarget.MODE_FOLLOW,
                     "visual primary target must use FOLLOW, not APPROACH")
        self.require(self.command.vx > 0.2, "far target must command forward motion")
        self.require(abs(self.velocity.linear.x) < 1e-5, "controller must default to disarmed")
        self.require(self.status is not None and self.status.stop_reason == "disarmed",
                     "status must explain disarmed stop")

        rospy.wait_for_service("follow/set_armed", timeout=3.0)
        arm = rospy.ServiceProxy("follow/set_armed", SetBool)
        estop = rospy.ServiceProxy("follow/set_emergency_stop", SetBool)
        self.require(arm(True).success, "arming service failed")
        self.publish_target(2.0, 0.0, seconds=0.35)
        self.require(self.velocity.linear.x > 0.0, "controller must publish forward velocity")

        self.publish_target(2.0, -0.5)
        self.require(self.command.wz < -0.1, "right-side target must command negative yaw")

        self.publish_target(1.2, 0.0, seconds=1.2)
        self.require(self.selected.mode == SelectedTarget.MODE_FOLLOW,
                     "visual primary tracking remains FOLLOW inside the deadband")
        self.require(abs(self.command.vx) < 1e-5 and abs(self.command.wz) < 1e-5,
                     "FOLLOW deadband must request zero motion")
        self.require(abs(self.velocity.linear.x) < 0.03,
                     "controller must smoothly settle in the FOLLOW deadband")

        # Moving away resumes within the same continuous FOLLOW behavior.
        self.publish_target(2.0, 0.0, seconds=0.35)
        self.require(self.selected.mode == SelectedTarget.MODE_FOLLOW,
                     "target movement must remain FOLLOW")
        self.require(self.velocity.linear.x > 0.0, "resume must not wait for cooldown")

        self.require(estop(True).success, "emergency stop service failed")
        self.publish_target(2.0, 0.0, seconds=0.2)
        self.require(abs(self.velocity.linear.x) < 1e-5, "emergency stop must override motion")
        self.require(self.status.emergency_stop and self.status.stop_reason == "emergency_stop",
                     "status must report emergency stop")
        self.require(not arm(True).success, "arming while emergency stop is active must fail")
        self.require(estop(False).success, "clearing emergency stop failed")
        self.require(arm(True).success, "re-arming after emergency stop failed")

        self.publish_target(0.0, 0.0, valid=False, seconds=0.25)
        self.require(not self.selected.target.valid, "invalid source must invalidate selection")
        self.require(self.selected.mode == SelectedTarget.MODE_IDLE, "target loss must enter IDLE")
        self.require(self.status.mode_name == "IDLE" and self.status.selected_source_name == "NONE",
                     "status must expose readable mode and source names")
        self.require(abs(self.velocity.linear.x) < 1e-5 and abs(self.velocity.angular.z) < 1e-5,
                     "confirmed target loss must stop immediately")


class VisualRangePolicyTestCase(unittest.TestCase):
    def test_visual_range_policy(self):
        PolicyTest().run()
        rospy.loginfo("visual_range policy integration test passed")


if __name__ == "__main__":
    rospy.init_node("visual_range_policy_test")
    rostest.rosrun("hand_up_follow", "visual_range_policy", VisualRangePolicyTestCase)
