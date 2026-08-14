#!/usr/bin/env python3
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from hand_up_follow.msg import FollowCommand, FollowStatus, SelectedTarget, TrackedTarget


class BehaviorModesSafetyTest:
    def __init__(self):
        self.velocity = None
        self.status = None
        self.decision_command = None
        self.publisher = rospy.Publisher("follow/selected_target", SelectedTarget, queue_size=1)
        self.controller_publisher = rospy.Publisher(
            "follow/controller_test_command", FollowCommand, queue_size=1)
        rospy.Subscriber("follow/decision_command", FollowCommand,
                         self.on_decision_command, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=1)
        rospy.Subscriber("follow/status", FollowStatus, self.on_status, queue_size=1)

    def on_velocity(self, message):
        self.velocity = message

    def on_status(self, message):
        self.status = message

    def on_decision_command(self, message):
        self.decision_command = message

    @staticmethod
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    def publish_mode(self, mode, valid=True, source=TrackedTarget.SOURCE_VISUAL_RANGE,
                     controller_mode=None, seconds=0.4):
        deadline = time.monotonic() + seconds
        rate = rospy.Rate(30)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            selected = SelectedTarget()
            selected.header.stamp = rospy.Time.now()
            selected.header.frame_id = "base_link"
            selected.policy = "mode_safety_test"
            selected.mode = mode
            selected.target.header = selected.header
            selected.target.track_id = 1
            selected.target.pose.position.x = 2.0
            selected.target.pose.orientation.w = 1.0
            selected.target.state = TrackedTarget.STATE_TRACKED if valid else TrackedTarget.STATE_NONE
            selected.target.source = source
            selected.target.valid = valid
            selected.target.position_variance = 0.25
            self.publisher.publish(selected)
            command = FollowCommand()
            command.mode = mode if controller_mode is None else controller_mode
            command.has_target = True
            command.target_state = FollowCommand.TARGET_TRACKED
            command.vx = 0.4
            command.wz = 0.2
            self.controller_publisher.publish(command)
            rate.sleep()

    def stopped(self):
        return (self.velocity is not None and abs(self.velocity.linear.x) < 1e-5
                and abs(self.velocity.angular.z) < 1e-5)

    def run(self):
        deadline = time.monotonic() + 5.0
        while self.publisher.get_num_connections() == 0 and time.monotonic() < deadline:
            rospy.sleep(0.05)
        self.require(self.publisher.get_num_connections() > 0, "decision did not subscribe")
        rospy.wait_for_service("follow/set_armed", timeout=3.0)
        self.require(rospy.ServiceProxy("follow/set_armed", SetBool)(True).success, "arming failed")

        self.publish_mode(SelectedTarget.MODE_FOLLOW)
        self.require(self.decision_command.has_target and self.decision_command.vx > 0.0,
                     "decision must produce FOLLOW motion")
        self.require(self.velocity.linear.x > 0.0, "FOLLOW must allow motion")
        self.require(self.status.mode_name == "FOLLOW", "FOLLOW status name is wrong")

        self.publish_mode(SelectedTarget.MODE_HOLD)
        self.require(abs(self.decision_command.vx) < 1e-5
                     and self.decision_command.mode == FollowCommand.MODE_HOLD,
                     "decision must request zero motion in HOLD")
        self.require(self.stopped(), "HOLD must stop")
        self.require(self.status.stop_reason == "hold", "HOLD stop reason is wrong")

        self.publish_mode(SelectedTarget.MODE_ACTION)
        self.require(abs(self.decision_command.vx) < 1e-5
                     and self.decision_command.mode == FollowCommand.MODE_ACTION,
                     "decision must request zero motion in ACTION")
        self.require(self.stopped(), "ACTION must remain stopped")
        self.require(self.status.stop_reason == "action", "ACTION stop reason is wrong")

        self.publish_mode(SelectedTarget.MODE_APPROACH)
        self.require(self.decision_command.has_target and self.decision_command.vx > 0.0,
                     "decision must produce APPROACH motion")
        self.require(self.velocity.linear.x > 0.0, "APPROACH must allow motion")

        self.publish_mode(SelectedTarget.MODE_IDLE, valid=True)
        self.require(abs(self.decision_command.vx) < 1e-5
                     and self.decision_command.mode == FollowCommand.MODE_IDLE,
                     "decision must request zero motion in IDLE")
        self.require(self.stopped(), "IDLE must stop")
        self.require(self.status.mode_name == "IDLE" and self.status.stop_reason == "idle",
                     "IDLE status is wrong")

        self.publish_mode(255, valid=True)
        self.require(abs(self.decision_command.vx) < 1e-5 and self.decision_command.mode == 255,
                     "decision must request zero motion for unknown mode")
        self.require(self.stopped(), "unknown mode must fail closed")
        self.require(self.status.mode_name == "UNKNOWN" and self.status.stop_reason == "unsupported_mode",
                     "unknown mode diagnostics are wrong")

        self.publish_mode(SelectedTarget.MODE_APPROACH, valid=True,
                          source=TrackedTarget.SOURCE_UWB,
                          controller_mode=FollowCommand.MODE_IDLE)
        self.require(abs(self.decision_command.vx) < 1e-5 and not self.decision_command.has_target,
                     "decision must reject unsupported mode/source")
        self.require(self.stopped(), "unsupported mode/source combination must fail closed")
        self.require(self.status.stop_reason == "unsupported_mode_source",
                     "unsupported mode/source diagnostics are wrong")


class BehaviorModesSafetyTestCase(unittest.TestCase):
    def test_behavior_modes_safety(self):
        BehaviorModesSafetyTest().run()
        rospy.loginfo("behavior mode safety test passed")


if __name__ == "__main__":
    rospy.init_node("behavior_modes_safety_test")
    rostest.rosrun("hand_up_follow", "behavior_modes_safety", BehaviorModesSafetyTestCase)
