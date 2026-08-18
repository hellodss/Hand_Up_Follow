#!/usr/bin/env python3
"""Verify wall-clock fail-closed behavior while ROS /clock is frozen."""

import copy
import threading
import time
import unittest

import rospy
import rostest
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

from hand_up_follow.msg import PlannerGoal, SelectedTarget, TrackedTarget


class FrozenClockGoalTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.goals = []
        self.clock_value = 1000.0
        self.clock_frozen = False
        self.clock_stop = threading.Event()
        self.clock_publisher = rospy.Publisher("/clock", Clock, queue_size=1)
        self.selected_publisher = rospy.Publisher(
            "/tracking_goal_frozen_test/selected_target",
            SelectedTarget, queue_size=10)
        self.odom_publisher = rospy.Publisher(
            "/tracking_goal_frozen_test/odom", Odometry, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(
            "/tracking_goal_frozen_test/goal", PlannerGoal,
            self.on_goal, queue_size=100)
        self.clock_thread = threading.Thread(
            target=self.run_clock, name="tracking_goal_test_clock",
            daemon=True)
        self.clock_thread.start()

    def tearDown(self):
        self.clock_stop.set()
        self.clock_thread.join(timeout=1.0)

    def run_clock(self):
        last_wall = time.monotonic()
        while not self.clock_stop.wait(0.005) and not rospy.is_shutdown():
            now_wall = time.monotonic()
            with self.lock:
                if not self.clock_frozen:
                    self.clock_value += now_wall - last_wall
                stamp = rospy.Time.from_sec(self.clock_value)
            last_wall = now_wall
            self.clock_publisher.publish(Clock(stamp))

    def freeze_clock(self):
        with self.lock:
            self.clock_frozen = True
            return rospy.Time.from_sec(self.clock_value)

    def on_goal(self, message):
        with self.lock:
            self.goals.append((time.monotonic(), copy.deepcopy(message)))

    @staticmethod
    def wait_until(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.005)
        if not predicate():
            raise AssertionError(label)

    def events_since(self, started):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.goals
                    if received >= started]

    def wait_goal(self, predicate, started, timeout, label):
        matched = None

        def find_match():
            nonlocal matched
            for received, message in reversed(self.events_since(started)):
                if predicate(message):
                    matched = (received, message)
                    return True
            return False

        self.wait_until(find_match, timeout, label)
        return matched

    @staticmethod
    def make_transform(stamp):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"
        transform.transform.rotation.w = 1.0
        return transform

    @staticmethod
    def make_odom(stamp):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.orientation.w = 1.0
        return odom

    @staticmethod
    def make_selected(selection_stamp, target_stamp=None, track_id=301):
        target_stamp = selection_stamp if target_stamp is None else target_stamp
        selected = SelectedTarget()
        selected.header.stamp = selection_stamp
        selected.header.frame_id = "base_link"
        selected.policy = "frozen_clock_test"
        selected.mode = SelectedTarget.MODE_FOLLOW
        selected.target.header.stamp = target_stamp
        selected.target.header.frame_id = "base_link"
        selected.target.track_id = track_id
        selected.target.pose.position.x = 3.0
        selected.target.pose.orientation.w = 1.0
        selected.target.state = TrackedTarget.STATE_TRACKED
        selected.target.source = TrackedTarget.SOURCE_VISUAL_RANGE
        selected.target.valid = True
        selected.target.confidence = 0.95
        selected.target.position_variance = 0.04
        return selected

    def publish_bundle(self, selected, odom, transform=None, duration=0.12):
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if transform is not None:
                self.tf_broadcaster.sendTransform(transform)
            self.odom_publisher.publish(odom)
            self.selected_publisher.publish(selected)
            time.sleep(0.008)
        return started

    @staticmethod
    def is_active(message, stamp):
        return (message.valid
                and message.state == PlannerGoal.STATE_ACTIVE
                and message.target_header.stamp == stamp)

    def test_frozen_clock_wall_safety(self):
        self.wait_until(
            lambda: (self.clock_publisher.get_num_connections() > 0
                     and self.selected_publisher.get_num_connections() > 0
                     and self.odom_publisher.get_num_connections() > 0
                     and rospy.Time.now() != rospy.Time(0)),
            4.0, "simulated clock or manager subscriptions did not start")

        valid_stamp = rospy.Time.now()
        selected = self.make_selected(valid_stamp)
        odom = self.make_odom(valid_stamp)
        transform = self.make_transform(valid_stamp)
        valid_at = self.publish_bundle(selected, odom, transform)
        _, valid = self.wait_goal(
            lambda message: self.is_active(message, valid_stamp),
            valid_at, 1.0, "pre-freeze planner goal was not active")

        frozen_stamp = self.freeze_clock()
        self.assertGreaterEqual(frozen_stamp, valid_stamp)
        cut_at = time.monotonic()
        stale_received, stale = self.wait_goal(
            lambda message: (not message.valid
                             and message.state == PlannerGoal.STATE_INVALID
                             and message.detail == "selection_receipt_stale"),
            cut_at, 1.0,
            "frozen ROS time prevented wall-clock target revocation")
        self.assertLessEqual(
            stale_received - cut_at, 0.25,
            "frozen-clock receipt watchdog exceeded revoke budget")
        self.assertEqual(stale.header.stamp, frozen_stamp)
        self.assertNotEqual(stale.goal_generation, valid.goal_generation)

        # The identical, still-fresh-in-ROS-time sample may refresh receipt
        # liveness and recover; this establishes a valid state immediately
        # before the missing exact-time TF fault.
        recovery_at = self.publish_bundle(selected, odom, transform)
        _, recovered = self.wait_goal(
            lambda message: self.is_active(message, valid_stamp),
            recovery_at, 1.0,
            "manager did not recover while /clock remained frozen")

        # There is no transform after valid_stamp.  Query a later target stamp
        # while repeatedly refreshing the old, consistent odometry sample.
        # lookup_transform must time out on wall time rather than hang forever
        # waiting for simulated time to advance.
        missing_stamp = frozen_stamp - rospy.Duration(0.02)
        self.assertGreater(missing_stamp, valid_stamp)
        missing_selected = self.make_selected(
            frozen_stamp, target_stamp=missing_stamp, track_id=302)
        missing_at = self.publish_bundle(
            missing_selected, odom, transform=None, duration=0.08)
        missing_received, missing = self.wait_goal(
            lambda message: (not message.valid
                             and message.target_header.stamp == missing_stamp
                             and message.detail.startswith("tf_unavailable:")),
            missing_at, 0.75,
            "missing exact-time TF hung the worker under frozen /clock")
        self.assertLessEqual(missing_received - missing_at, 0.25)
        self.assertGreater(missing.sequence, recovered.sequence)

        # Continued invalid heartbeats prove the wall-rate worker returned from
        # tf2 and remains live while both the TF sample and /clock are frozen.
        later_started = time.monotonic()
        later_received, later = self.wait_goal(
            lambda message: (not message.valid
                             and message.target_header.stamp == missing_stamp
                             and message.sequence > missing.sequence
                             and message.detail.startswith("tf_unavailable:")),
            later_started, 0.40,
            "worker stopped publishing after frozen-clock TF timeout")
        self.assertLessEqual(later_received - later_started, 0.25)
        self.assertEqual(later.manager_epoch, missing.manager_epoch)


if __name__ == "__main__":
    rospy.init_node("tracking_goal_manager_frozen_clock_test")
    rostest.rosrun(
        "hand_up_follow", "tracking_goal_manager_frozen_clock",
        FrozenClockGoalTest)
