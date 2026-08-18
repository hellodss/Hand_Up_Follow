#!/usr/bin/env python3
"""Black-box time, authority and fail-closed tests for moving planner goals."""

import copy
import math
import threading
import time
import unittest

import rospy
import rostest
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry

from hand_up_follow.msg import PlannerGoal, SelectedTarget, TrackedTarget


EPSILON = 1.0e-4


class TrackingGoalManagerTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.goals = []
        self.selected_publisher = rospy.Publisher(
            "/tracking_goal_manager_test/selected_target",
            SelectedTarget, queue_size=10)
        self.odom_publisher = rospy.Publisher(
            "/tracking_goal_manager_test/odom", Odometry, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(
            "/tracking_goal_manager_test/goal", PlannerGoal,
            self.on_goal, queue_size=200)

    def on_goal(self, message):
        with self.lock:
            self.goals.append((time.monotonic(), copy.deepcopy(message)))
            if len(self.goals) > 4000:
                del self.goals[:2000]

    @staticmethod
    def wait_until(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.005)
        if not predicate():
            raise AssertionError(label)

    def events_since(self, started):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.goals
                    if received >= started]

    def latest_goal(self):
        with self.lock:
            return copy.deepcopy(self.goals[-1][1]) if self.goals else None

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

    def wait_first_goal(self, predicate, started, timeout, label):
        """Return the first matching heartbeat for wall-latency assertions."""
        matched = None

        def find_match():
            nonlocal matched
            for received, message in self.events_since(started):
                if predicate(message):
                    matched = (received, message)
                    return True
            return False

        self.wait_until(find_match, timeout, label)
        return matched

    @staticmethod
    def quaternion(yaw):
        return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))

    @classmethod
    def make_transform(cls, stamp, x=0.0, y=0.0, yaw=0.0):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.x, transform.transform.rotation.y, \
            transform.transform.rotation.z, transform.transform.rotation.w = \
            cls.quaternion(yaw)
        return transform

    @classmethod
    def make_odom(cls, stamp, x=0.0, y=0.0, yaw=0.0):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, \
            odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = \
            cls.quaternion(yaw)
        return odom

    @staticmethod
    def make_selected(selection_stamp, target_stamp=None, x=3.0, y=0.0,
                      mode=SelectedTarget.MODE_FOLLOW,
                      state=TrackedTarget.STATE_TRACKED,
                      source=TrackedTarget.SOURCE_VISUAL_RANGE,
                      track_id=77, task_id=0, task_revision=0,
                      policy="tracking_goal_manager_test"):
        target_stamp = selection_stamp if target_stamp is None else target_stamp
        selected = SelectedTarget()
        selected.header.stamp = selection_stamp
        selected.header.frame_id = "base_link"
        selected.policy = policy
        selected.task_id = task_id
        selected.task_revision = task_revision
        selected.mode = mode
        selected.target.header.stamp = target_stamp
        selected.target.header.frame_id = "base_link"
        selected.target.track_id = track_id
        selected.target.pose.position.x = x
        selected.target.pose.position.y = y
        selected.target.pose.orientation.w = 1.0
        selected.target.state = state
        selected.target.source = source
        selected.target.valid = state != TrackedTarget.STATE_NONE
        selected.target.confidence = 0.95
        selected.target.position_variance = 0.04
        return selected

    def broadcast_for(self, transform, duration=0.08):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.tf_broadcaster.sendTransform(transform)
            rospy.sleep(0.008)

    def publish_bundle(self, selected, odom, transform=None, duration=0.10):
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if transform is not None:
                self.tf_broadcaster.sendTransform(transform)
            self.odom_publisher.publish(odom)
            self.selected_publisher.publish(selected)
            rospy.sleep(0.008)
        return started

    def publish_selected_only(self, selected, duration=0.08):
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.selected_publisher.publish(selected)
            rospy.sleep(0.008)
        return started

    def publish_odom_only(self, odom, duration=0.08):
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.odom_publisher.publish(odom)
            rospy.sleep(0.008)
        return started

    def publish_selected_tf_without_odom(self, duration, track_id, x=3.0):
        """Keep target authority and exact-time TF fresh while odom is cut."""
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            stamp = rospy.Time.now()
            selected = self.make_selected(stamp, x=x, track_id=track_id)
            self.tf_broadcaster.sendTransform(self.make_transform(stamp))
            self.selected_publisher.publish(selected)
            rospy.sleep(0.008)
        return started

    def fresh_bundle(self, x=3.0, y=0.0,
                     mode=SelectedTarget.MODE_FOLLOW,
                     state=TrackedTarget.STATE_TRACKED,
                     source=TrackedTarget.SOURCE_VISUAL_RANGE,
                     track_id=77, task_id=0, task_revision=0,
                     base_x=0.0, base_y=0.0, base_yaw=0.0):
        stamp = rospy.Time.now()
        selected = self.make_selected(
            stamp, x=x, y=y, mode=mode, state=state, source=source,
            track_id=track_id, task_id=task_id,
            task_revision=task_revision)
        odom = self.make_odom(stamp, base_x, base_y, base_yaw)
        transform = self.make_transform(stamp, base_x, base_y, base_yaw)
        started = self.publish_bundle(selected, odom, transform)
        return started, stamp, selected, odom, transform

    @staticmethod
    def active_for(message, stamp=None):
        return (message.valid
                and message.state == PlannerGoal.STATE_ACTIVE
                and (stamp is None or message.target_header.stamp == stamp))

    @staticmethod
    def invalid_for(message, detail=None, stamp=None):
        return (not message.valid
                and message.state == PlannerGoal.STATE_INVALID
                and (detail is None or message.detail == detail)
                and (stamp is None or message.target_header.stamp == stamp))

    def assert_goal_envelope(self, message):
        self.assertEqual(message.header.frame_id, "odom")
        self.assertNotEqual(message.manager_epoch, 0)
        self.assertNotEqual(message.goal_generation, 0)
        self.assertGreater(message.revision, 0)
        self.assertGreater(message.sequence, 0)

    def assert_measurement_header_equal(self, actual, expected):
        # rospy owns a publisher-local top-level Header.seq and rewrites it on
        # every serialization. Repeated test publications therefore share one
        # measurement identity while carrying different transport sequences.
        self.assertEqual(actual.stamp, expected.stamp)
        self.assertEqual(actual.frame_id, expected.frame_id)

    def test_tracking_goal_contract(self):
        self.wait_until(
            lambda: (self.selected_publisher.get_num_connections() > 0
                     and self.odom_publisher.get_num_connections() > 0),
            3.0, "tracking goal manager did not subscribe to isolated inputs")
        startup_at = time.monotonic()
        _, startup = self.wait_goal(
            lambda message: self.invalid_for(message, "no_selected_target"),
            startup_at, 2.0,
            "manager did not publish a fail-closed startup heartbeat")
        self.assert_goal_envelope(startup)
        self.assertEqual(startup.header.frame_id, "odom")

        # Prove the manager queries odom->base_link at the target measurement
        # stamp, not at receipt time or the newer odometry stamp.
        target_stamp = rospy.Time.now() - rospy.Duration(0.18)
        odom_stamp = rospy.Time.now() - rospy.Duration(0.02)
        old_transform = self.make_transform(
            target_stamp, 2.0, -1.0, math.pi / 2.0)
        current_transform = self.make_transform(odom_stamp, 20.0, 20.0, 0.0)
        self.broadcast_for(old_transform, 0.08)
        self.broadcast_for(current_transform, 0.05)
        selected = self.make_selected(
            odom_stamp, target_stamp=target_stamp, x=3.0, y=0.0,
            mode=SelectedTarget.MODE_APPROACH,
            task_id=42, task_revision=1)
        odom = self.make_odom(odom_stamp, 20.0, 20.0, 0.0)
        valid_at = self.publish_bundle(selected, odom, current_transform)
        _, first = self.wait_goal(
            lambda message: self.active_for(message, target_stamp),
            valid_at, 1.0,
            "exact-time target did not produce an active planner goal")
        self.assert_goal_envelope(first)
        self.assertEqual(first.header.stamp, target_stamp)
        self.assert_measurement_header_equal(
            first.selection_header, selected.header)
        self.assert_measurement_header_equal(
            first.target_header, selected.target.header)
        self.assertEqual(first.mode, PlannerGoal.MODE_APPROACH)
        self.assertEqual(first.task_id, 42)
        self.assertEqual(first.task_revision, 1)
        self.assertAlmostEqual(first.target_pose.position.x, 2.0, delta=EPSILON)
        self.assertAlmostEqual(first.target_pose.position.y, 2.0, delta=EPSILON)
        self.assertAlmostEqual(first.goal_pose.position.x, 2.0, delta=EPSILON)
        self.assertAlmostEqual(first.goal_pose.position.y, 1.0, delta=EPSILON)
        self.assertAlmostEqual(first.target_distance, 3.0, delta=EPSILON)
        self.assertAlmostEqual(first.standoff_distance, 1.0, delta=EPSILON)
        self.assertAlmostEqual(
            first.goal_pose.orientation.z, math.sin(math.pi / 4.0),
            delta=EPSILON)
        self.assertAlmostEqual(
            first.goal_pose.orientation.w, math.cos(math.pi / 4.0),
            delta=EPSILON)
        self.assertFalse(first.goal_reached)
        first_epoch = first.manager_epoch
        first_revision = first.revision
        first_generation = first.goal_generation
        first_sequence = first.sequence

        # Heartbeats for one authority keep revision/generation stable while
        # the explicit sequence strictly advances.
        repeated_at = self.publish_bundle(selected, odom, current_transform)
        _, repeated = self.wait_goal(
            lambda message: (self.active_for(message, target_stamp)
                             and message.sequence > first_sequence),
            repeated_at, 1.0, "valid authority heartbeat did not advance")
        self.assertEqual(repeated.manager_epoch, first_epoch)
        self.assertEqual(repeated.revision, first_revision)
        self.assertEqual(repeated.goal_generation, first_generation)

        # Changing only the task revision is an authority transition.
        revision_at, revision_stamp, revision_selected, _, _ = \
            self.fresh_bundle(
                mode=SelectedTarget.MODE_APPROACH, task_id=42,
                task_revision=2)
        _, revised = self.wait_goal(
            lambda message: (self.active_for(message, revision_stamp)
                             and message.task_revision == 2),
            revision_at, 1.0, "task revision did not create a new goal")
        self.assertEqual(revised.manager_epoch, first_epoch)
        self.assertGreater(revised.revision, first_revision)
        self.assertGreater(revised.sequence, repeated.sequence)
        self.assertNotEqual(revised.goal_generation, first_generation)

        # Same-stamp payload conflicts are rejected and cannot silently replace
        # the last accepted selection or target measurement.
        selection_conflict = copy.deepcopy(revision_selected)
        selection_conflict.task_revision = 3
        conflict_at = self.publish_selected_only(selection_conflict)
        _, conflict = self.wait_goal(
            lambda message: self.invalid_for(
                message, "selection_same_stamp_conflict", revision_stamp),
            conflict_at, 1.0, "same-stamp selection conflict was accepted")
        self.assertGreater(conflict.revision, revised.revision)
        self.assertGreater(conflict.sequence, revised.sequence)
        self.assertNotEqual(conflict.goal_generation, revised.goal_generation)

        recovery_at, recovery_stamp, recovery_selected, recovery_odom, \
            recovery_transform = self.fresh_bundle(
                mode=SelectedTarget.MODE_APPROACH, task_id=42,
                task_revision=2)
        _, recovered = self.wait_goal(
            lambda message: self.active_for(message, recovery_stamp),
            recovery_at, 1.0, "fresh selection did not recover after conflict")

        target_conflict = copy.deepcopy(recovery_selected)
        target_conflict.header.stamp = rospy.Time.now()
        target_conflict.target.pose.position.x += 0.2
        target_conflict_at = self.publish_selected_only(target_conflict)
        _, target_conflict_goal = self.wait_goal(
            lambda message: self.invalid_for(
                message, "target_same_stamp_conflict", recovery_stamp),
            target_conflict_at, 1.0,
            "same-stamp target conflict was accepted")
        self.assertGreater(target_conflict_goal.sequence, recovered.sequence)

        # The same ordering rule applies to odometry samples.
        odom_recovery_at, odom_recovery_stamp, _, odom_recovery, _ = \
            self.fresh_bundle(
                mode=SelectedTarget.MODE_APPROACH, task_id=42,
                task_revision=2)
        _, odom_baseline = self.wait_goal(
            lambda message: self.active_for(message, odom_recovery_stamp),
            odom_recovery_at, 1.0, "did not recover before odom conflict")
        conflicting_odom = copy.deepcopy(odom_recovery)
        conflicting_odom.pose.pose.position.x += 1.0
        odom_conflict_at = self.publish_odom_only(conflicting_odom)
        _, odom_conflict = self.wait_goal(
            lambda message: self.invalid_for(
                message, "odom_same_stamp_conflict", odom_recovery_stamp),
            odom_conflict_at, 1.0, "same-stamp odom conflict was accepted")
        self.assertGreater(odom_conflict.sequence, odom_baseline.sequence)

        # /odom and odom->base_link must describe the same body pose at the
        # odometry stamp.  Position and yaw disagreements independently revoke
        # the goal before it can reach a planner.
        position_stamp = rospy.Time.now()
        position_selected = self.make_selected(
            position_stamp, track_id=71)
        position_odom = self.make_odom(position_stamp, x=0.20)
        position_transform = self.make_transform(position_stamp)
        position_at = self.publish_bundle(
            position_selected, position_odom, position_transform)
        position_received, _ = self.wait_goal(
            lambda message: self.invalid_for(
                message, "odom_tf_position_mismatch", position_stamp),
            position_at, 1.0,
            "odom/TF position mismatch was not rejected")
        self.assertLessEqual(position_received - position_at, 0.25)

        yaw_stamp = rospy.Time.now()
        yaw_selected = self.make_selected(yaw_stamp, track_id=72)
        yaw_odom = self.make_odom(yaw_stamp, yaw=0.30)
        yaw_transform = self.make_transform(yaw_stamp)
        yaw_at = self.publish_bundle(yaw_selected, yaw_odom, yaw_transform)
        yaw_received, _ = self.wait_goal(
            lambda message: self.invalid_for(
                message, "odom_tf_yaw_mismatch", yaw_stamp),
            yaw_at, 1.0, "odom/TF yaw mismatch was not rejected")
        self.assertLessEqual(yaw_received - yaw_at, 0.25)

        # Cut only odometry while target samples and exact-time TF continue.
        # Revocation must occur no later than the configured odom timeout plus
        # the explicit wall-clock revocation budget.
        odom_cut_at, odom_cut_stamp, _, _, _ = self.fresh_bundle(
            track_id=73)
        self.wait_goal(
            lambda message: self.active_for(message, odom_cut_stamp),
            odom_cut_at, 1.0, "odom-cut baseline was not accepted")
        odom_stopped_at = time.monotonic()
        self.publish_selected_tf_without_odom(1.25, track_id=73)
        odom_revoked_at, odom_revoked = self.wait_first_goal(
            lambda message: (not message.valid
                             and message.detail.startswith("odom_")
                             and message.detail.endswith("stale")),
            odom_stopped_at, 0.5,
            "independent odom loss did not revoke planner goal")
        self.assertLessEqual(
            odom_revoked_at - odom_stopped_at, 0.90 + 0.25,
            "odom watchdog exceeded timeout plus max revoke latency")
        self.assertEqual(odom_revoked.state, PlannerGoal.STATE_INVALID)

        # Clear the odometry order/liveness fault before the mode matrix.
        restored_at, restored_stamp, _, _, _ = self.fresh_bundle(track_id=74)
        _, restored = self.wait_goal(
            lambda message: self.active_for(message, restored_stamp),
            restored_at, 1.0, "fresh odom did not recover after odom loss")

        # All non-motion behavior modes, default-disabled COASTING, and the
        # unsupported UWB+APPROACH profile revoke planner-goal authority.
        last_transition = restored
        for mode in (SelectedTarget.MODE_IDLE,
                     SelectedTarget.MODE_HOLD,
                     SelectedTarget.MODE_ACTION):
            mode_at, mode_stamp, _, _, _ = self.fresh_bundle(mode=mode)
            stopped_at, stopped = self.wait_goal(
                lambda message, expected=mode, stamp=mode_stamp: (
                    self.invalid_for(message, "mode_stop", stamp)
                    and message.mode == expected),
                mode_at, 1.0, "mode %u did not stop planner goal" % mode)
            self.assertLessEqual(
                stopped_at - mode_at, 0.25,
                "mode %u exceeded max wall-clock revoke latency" % mode)
            self.assertGreater(stopped.revision, last_transition.revision)
            self.assertGreater(stopped.sequence, last_transition.sequence)
            self.assertNotEqual(
                stopped.goal_generation, last_transition.goal_generation)
            last_transition = stopped

        coast_at, coast_stamp, _, _, _ = self.fresh_bundle(
            state=TrackedTarget.STATE_COASTING)
        _, coast = self.wait_goal(
            lambda message: self.invalid_for(
                message, "target_coasting", coast_stamp),
            coast_at, 1.0, "COASTING unexpectedly produced a valid goal")
        self.assertEqual(coast.target_state, PlannerGoal.TARGET_COASTING)

        uwb_at, uwb_stamp, _, _, _ = self.fresh_bundle(
            mode=SelectedTarget.MODE_APPROACH,
            source=TrackedTarget.SOURCE_UWB,
            task_id=51, task_revision=1)
        _, uwb = self.wait_goal(
            lambda message: self.invalid_for(
                message, "unsupported_target_profile", uwb_stamp),
            uwb_at, 1.0, "UWB APPROACH profile was not rejected")
        self.assertEqual(uwb.target_source, PlannerGoal.SOURCE_UWB)

        nan_stamp = rospy.Time.now()
        nan_selected = self.make_selected(nan_stamp, x=float("nan"))
        nan_odom = self.make_odom(nan_stamp)
        nan_transform = self.make_transform(nan_stamp)
        nan_at = self.publish_bundle(nan_selected, nan_odom, nan_transform)
        self.wait_goal(
            lambda message: self.invalid_for(
                message, "target_position_nonfinite", nan_stamp),
            nan_at, 1.0, "NaN target position was not rejected")

        # Publish fresh odometry without the matching transform.  A previous
        # dynamic transform must not satisfy an exact-time future query.
        missing_stamp = rospy.Time.now()
        missing_selected = self.make_selected(
            missing_stamp, track_id=91, x=3.0)
        missing_odom = self.make_odom(missing_stamp)
        missing_at = self.publish_bundle(
            missing_selected, missing_odom, transform=None)
        missing_received, missing = self.wait_goal(
            lambda message: (self.invalid_for(message, stamp=missing_stamp)
                             and message.detail.startswith("tf_unavailable:")),
            missing_at, 1.0, "missing exact-time TF did not fail closed")
        self.assertLessEqual(missing_received - missing_at, 0.25)
        self.assertNotEqual(missing.header.stamp, missing.target_header.stamp)

        # Establish a stable FOLLOW authority, then exercise the two-sample
        # jump confirmation and the confirmation-timeout rejection.
        baseline_at, baseline_stamp, _, _, _ = self.fresh_bundle(
            track_id=99, x=3.0)
        _, baseline = self.wait_goal(
            lambda message: self.active_for(message, baseline_stamp),
            baseline_at, 1.0, "jump baseline was not accepted")

        jump_at, jump_stamp, _, _, _ = self.fresh_bundle(
            track_id=99, x=5.0)
        _, first_jump = self.wait_goal(
            lambda message: self.invalid_for(
                message, "target_jump", jump_stamp),
            jump_at, 1.0, "first discontinuous target sample was accepted")
        self.assertNotEqual(first_jump.goal_generation, baseline.goal_generation)

        confirm_at, confirm_stamp, _, _, _ = self.fresh_bundle(
            track_id=99, x=5.1)
        _, confirmed = self.wait_goal(
            lambda message: self.active_for(message, confirm_stamp),
            confirm_at, 1.0, "consistent second jump sample was not accepted")
        self.assertNotEqual(
            confirmed.goal_generation, first_jump.goal_generation)

        late_jump_at, late_jump_stamp, _, _, _ = self.fresh_bundle(
            track_id=99, x=7.0)
        self.wait_goal(
            lambda message: self.invalid_for(
                message, "target_jump", late_jump_stamp),
            late_jump_at, 1.0, "late-jump anchor was not rejected")
        rospy.sleep(0.30)
        late_confirm_at, late_confirm_stamp, _, _, _ = self.fresh_bundle(
            track_id=99, x=7.1)
        _, late_confirm = self.wait_goal(
            lambda message: self.invalid_for(
                message, "target_jump", late_confirm_stamp),
            late_confirm_at, 1.0,
            "jump confirmation after its timeout was accepted")

        # A valid goal expires from the selected-target watchdog even while the
        # odometry timeout remains longer.  Invalid heartbeats use current time.
        stale_at, stale_stamp, _, _, _ = self.fresh_bundle(
            track_id=111, x=3.0)
        _, stale_baseline = self.wait_goal(
            lambda message: self.active_for(message, stale_stamp),
            stale_at, 1.0, "stale watchdog baseline was not accepted")
        stopped_publishing_at = time.monotonic()
        stale_received, stale = self.wait_goal(
            lambda message: (not message.valid
                             and message.state == PlannerGoal.STATE_INVALID
                             and message.detail.startswith("selection_")
                             and message.detail.endswith("stale")),
            stopped_publishing_at, 1.0,
            "stale selected target did not revoke planner goal")
        self.assertLessEqual(
            stale_received - stale_at, 0.65 + 0.25,
            "selected-target watchdog exceeded timeout plus revoke latency")
        self.assertGreater(stale.sequence, stale_baseline.sequence)
        self.assertNotEqual(stale.goal_generation,
                            stale_baseline.goal_generation)
        self.assertGreater(stale.header.stamp, stale.target_header.stamp)

        # Every observed heartbeat in one process has a stable epoch and a
        # strictly increasing planner sequence; Header.seq is intentionally not
        # used as an authority counter.
        with self.lock:
            snapshots = [copy.deepcopy(message) for _, message in self.goals]
        self.assertTrue(snapshots)
        self.assertTrue(all(message.manager_epoch == first_epoch
                            for message in snapshots))
        sequences = [message.sequence for message in snapshots]
        self.assertTrue(all(left < right
                            for left, right in zip(sequences, sequences[1:])),
                        "PlannerGoal.sequence did not strictly increase")
        self.assertEqual(late_confirm.manager_epoch, first_epoch)


if __name__ == "__main__":
    rospy.init_node("tracking_goal_manager_test")
    rostest.rosrun(
        "hand_up_follow", "tracking_goal_manager",
        TrackingGoalManagerTest)
