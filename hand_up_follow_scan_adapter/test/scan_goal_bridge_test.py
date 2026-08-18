#!/usr/bin/env python3
"""Black-box authority, ordering and hysteresis contract for SCAN goals."""

import copy
import math
import threading
import time
import unittest

import rospy
import rostest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

from hand_up_follow.msg import PlannerGoal


EPSILON = 1.0e-5


class ScanGoalBridgeTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.sequence = 0
        self.epoch = 31001
        self.generation = 41001
        self.revision = 1
        self.native_goals = []
        self.active_events = []
        self.diagnostics = []
        self.publisher = rospy.Publisher(
            "/scan_goal_bridge_test/planner_goal", PlannerGoal,
            queue_size=10)
        self.native_subscriber = rospy.Subscriber(
            "/scan_goal_bridge_test/native_goal", PoseStamped,
            self.on_native_goal, queue_size=100)
        self.active_subscriber = rospy.Subscriber(
            "/scan_goal_bridge_test/active", Bool,
            self.on_active, queue_size=100)
        self.diagnostics_subscriber = rospy.Subscriber(
            "/scan_goal_bridge_test/diagnostics", DiagnosticArray,
            self.on_diagnostics, queue_size=100)

    def on_native_goal(self, message):
        with self.lock:
            self.native_goals.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_active(self, message):
        with self.lock:
            self.active_events.append(
                (time.monotonic(), bool(message.data)))

    def on_diagnostics(self, message):
        with self.lock:
            self.diagnostics.append(
                (time.monotonic(), copy.deepcopy(message)))

    @staticmethod
    def wait_until(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.005)
        if not predicate():
            raise AssertionError(label)

    def native_since(self, started):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.native_goals
                    if received >= started]

    def active_since(self, started, value=None):
        with self.lock:
            events = [(received, active)
                      for received, active in self.active_events
                      if received >= started]
        if value is not None:
            events = [event for event in events if event[1] == value]
        return events

    def diagnostic_since(self, started, detail):
        with self.lock:
            messages = [(received, copy.deepcopy(message))
                        for received, message in self.diagnostics
                        if received >= started]
        matches = []
        for received, message in messages:
            if message.status and message.status[0].message == detail:
                matches.append((received, message))
        return matches

    @staticmethod
    def quaternion(yaw):
        return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))

    def make_goal(self, stamp=None, epoch=None, generation=None,
                  sequence=None, goal_x=2.0, goal_y=0.0, goal_yaw=0.0):
        stamp = rospy.Time.now() if stamp is None else stamp
        if sequence is None:
            self.sequence += 1
            sequence = self.sequence
        goal = PlannerGoal()
        goal.header.stamp = stamp
        goal.header.frame_id = "odom"
        goal.selection_header.stamp = stamp
        goal.selection_header.frame_id = "base_link"
        goal.target_header.stamp = stamp
        goal.target_header.frame_id = "base_link"
        goal.manager_epoch = self.epoch if epoch is None else epoch
        goal.revision = self.revision
        goal.sequence = sequence
        goal.goal_generation = (
            self.generation if generation is None else generation)
        goal.state = PlannerGoal.STATE_ACTIVE
        goal.valid = True
        goal.policy = "scan_goal_bridge_test"
        goal.mode = PlannerGoal.MODE_FOLLOW
        goal.target_state = PlannerGoal.TARGET_TRACKED
        goal.target_source = PlannerGoal.SOURCE_VISUAL_RANGE
        goal.target_track_id = 81
        goal.target_pose.position.x = 3.0
        goal.target_pose.orientation.w = 1.0
        goal.goal_pose.position.x = goal_x
        goal.goal_pose.position.y = goal_y
        goal.goal_pose.orientation.x, goal.goal_pose.orientation.y, \
            goal.goal_pose.orientation.z, goal.goal_pose.orientation.w = \
            self.quaternion(goal_yaw)
        goal.standoff_distance = 1.0
        goal.target_distance = 3.0
        goal.position_variance = 0.04
        goal.target_confidence = 0.95
        goal.detail = "active_test_goal"
        return goal

    def publish(self, goal, count=4, period=0.008):
        started = time.monotonic()
        for _ in range(count):
            self.publisher.publish(goal)
            time.sleep(period)
        return started

    def wait_active(self, started, value, label, timeout=1.0):
        self.wait_until(
            lambda: bool(self.active_since(started, value)), timeout, label)
        return self.active_since(started, value)[0][0]

    def wait_diagnostic(self, started, detail, label, timeout=1.0):
        self.wait_until(
            lambda: bool(self.diagnostic_since(started, detail)),
            timeout, label)
        return self.diagnostic_since(started, detail)[0]

    def recover(self, generation=None, epoch=None, sequence=None,
                goal_x=2.0):
        epoch_changed = epoch is not None and epoch != self.epoch
        if epoch_changed:
            self.epoch = epoch
            self.sequence = 0
            self.revision = 1
        if generation is not None and generation != self.generation:
            self.generation = generation
            if not epoch_changed:
                self.revision += 1
        goal = self.make_goal(
            epoch=epoch, generation=generation, sequence=sequence,
            goal_x=goal_x)
        started = self.publish(goal)
        self.wait_active(started, True, "valid goal did not recover bridge")
        self.wait_until(
            lambda: any(message.header.stamp == goal.header.stamp
                        for _, message in self.native_since(started)),
            1.0, "valid recovery did not publish native goal")
        return goal

    def advance_generation(self):
        self.generation += 1
        self.revision += 1

    def reject_without_native(self, goal, detail, label):
        before = len(self.native_since(0.0))
        started = self.publish(goal)
        revoked_at = self.wait_active(started, False, label)
        if detail is not None:
            self.wait_diagnostic(started, detail, label + " diagnostics")
        time.sleep(0.05)
        after = len(self.native_since(0.0))
        self.assertEqual(after, before, label + " published a native goal")
        self.assertLessEqual(
            revoked_at - started, 0.25,
            label + " exceeded max revoke latency")

    def test_goal_bridge_contract(self):
        self.wait_until(
            lambda: self.publisher.get_num_connections() > 0,
            3.0, "goal bridge did not subscribe")
        self.wait_until(
            lambda: all(subscriber.get_num_connections() > 0 for subscriber in (
                self.native_subscriber,
                self.active_subscriber,
                self.diagnostics_subscriber)),
            3.0, "goal bridge output publishers did not connect")

        # Exact PlannerGoal header/pose mapping and quaternion preservation.
        initial = self.make_goal(goal_x=2.0, goal_y=-0.4, goal_yaw=0.20)
        initial_at = self.publish(initial)
        self.wait_active(initial_at, True, "initial goal did not activate")
        self.wait_until(
            lambda: bool(self.native_since(initial_at)),
            1.0, "initial goal did not reach native SCAN topic")
        native = self.native_since(initial_at)[0][1]
        self.assertEqual(native.header.stamp, initial.header.stamp)
        self.assertEqual(native.header.frame_id, "odom")
        self.assertAlmostEqual(native.pose.position.x, 2.0, delta=EPSILON)
        self.assertAlmostEqual(native.pose.position.y, -0.4, delta=EPSILON)
        self.assertAlmostEqual(
            native.pose.orientation.z, initial.goal_pose.orientation.z,
            delta=EPSILON)
        self.assertAlmostEqual(
            native.pose.orientation.w, initial.goal_pose.orientation.w,
            delta=EPSILON)

        # Sub-threshold motion is absorbed.  A later position change above the
        # threshold is emitted only after the minimum publish interval.
        small = self.make_goal(goal_x=2.10, goal_y=-0.4, goal_yaw=0.20)
        small_at = self.publish(small)
        time.sleep(0.08)
        self.assertEqual(self.native_since(small_at), [])
        time.sleep(0.06)
        moved = self.make_goal(goal_x=2.40, goal_y=-0.4, goal_yaw=0.20)
        moved_at = self.publish(moved)
        self.wait_until(
            lambda: any(abs(message.pose.position.x - 2.40) <= EPSILON
                        for _, message in self.native_since(moved_at)),
            1.0, "threshold-crossing goal was not published")

        # Authority generation changes bypass hysteresis and publish at once.
        self.advance_generation()
        generation_goal = self.make_goal(goal_x=2.41)
        generation_at = self.publish(generation_goal)
        self.wait_until(
            lambda: any(message.header.stamp == generation_goal.header.stamp
                        for _, message in self.native_since(generation_at)),
            1.0, "new generation did not immediately publish native goal")

        self.advance_generation()
        invalid = self.make_goal()
        invalid.state = PlannerGoal.STATE_INVALID
        invalid.valid = False
        invalid.detail = "upstream_revoked"
        self.reject_without_native(
            invalid, "goal_invalid:upstream_revoked",
            "invalid goal")

        # Identical duplicate sequences are idempotent and do not refresh the
        # wall receipt TTL.
        ttl_goal = self.recover(generation=self.generation + 1)
        ttl_native_count = len(self.native_since(0.0))
        ttl_started = time.monotonic()
        duplicate_deadline = ttl_started + 0.20
        while time.monotonic() < duplicate_deadline:
            self.publisher.publish(ttl_goal)
            time.sleep(0.01)
        ttl_revoked = self.wait_active(
            ttl_started, False,
            "duplicate sequence refreshed goal TTL", timeout=0.50)
        self.wait_until(
            lambda: (bool(self.diagnostic_since(
                         ttl_started, "goal_receipt_stale"))
                     or bool(self.diagnostic_since(
                         ttl_started, "goal_stale"))),
            0.5, "TTL revoke diagnostics were missing")
        self.assertLessEqual(ttl_revoked - ttl_started, 0.30 + 0.25)
        time.sleep(0.05)
        self.assertEqual(
            len(self.native_since(0.0)), ttl_native_count,
            "expired goal published a new native goal")

        # Envelope and numeric faults never create a new native goal.
        for fault_name, detail, label in (
                ("zero", "goal_zero_stamp", "zero stamp"),
                ("stale", "goal_stale", "stale stamp"),
                ("future", "goal_future_stamp", "future stamp"),
                ("frame", "goal_frame_mismatch", "wrong frame"),
                ("nonfinite", "pose_position_nonfinite", "nonfinite pose")):
            self.recover(generation=self.generation + 1)
            if fault_name == "zero":
                bad_goal = self.make_goal()
                bad_goal.header.stamp = rospy.Time(0)
                bad_goal.target_header.stamp = rospy.Time(0)
            elif fault_name == "stale":
                bad_goal = self.make_goal(
                    stamp=rospy.Time.now() - rospy.Duration(0.60))
            elif fault_name == "future":
                bad_goal = self.make_goal(
                    stamp=rospy.Time.now() + rospy.Duration(0.20))
            elif fault_name == "frame":
                bad_goal = self.make_goal()
                bad_goal.header.frame_id = "map"
            else:
                bad_goal = self.make_goal()
                bad_goal.goal_pose.position.x = float("nan")
            self.reject_without_native(bad_goal, detail, label)

        # COASTING and UWB APPROACH are intentionally outside the SCAN active
        # profile, even when a sender advances generation and task authority.
        self.recover(generation=self.generation + 1)
        self.advance_generation()
        coasting = self.make_goal()
        coasting.target_state = PlannerGoal.TARGET_COASTING
        self.reject_without_native(
            coasting, "target_state_invalid", "coasting goal")

        self.recover(generation=self.generation + 1)
        self.advance_generation()
        uwb_approach = self.make_goal()
        uwb_approach.mode = PlannerGoal.MODE_APPROACH
        uwb_approach.target_source = PlannerGoal.SOURCE_UWB
        uwb_approach.task_id = 61
        uwb_approach.task_revision = 1
        self.reject_without_native(
            uwb_approach, "goal_control_profile_invalid",
            "UWB APPROACH profile")

        # Generation owns both revision and target semantics.  Neither may
        # change in-place under the same generation.
        baseline = self.recover(generation=self.generation + 1)
        revision_conflict = self.make_goal()
        revision_conflict.revision = int(baseline.revision) + 1
        self.reject_without_native(
            revision_conflict, "revision_changed_without_generation",
            "same-generation revision change")

        baseline = self.recover(generation=self.generation + 1)
        semantic_conflict = self.make_goal()
        semantic_conflict.target_track_id = baseline.target_track_id + 1
        self.reject_without_native(
            semantic_conflict, "authority_changed_without_generation",
            "same-generation target change")

        prior_revision = self.revision
        recovered = self.recover(generation=self.generation + 1)
        self.assertGreater(recovered.revision, prior_revision)

        # Even a basically malformed message consumes its sequence slot.  A
        # sender cannot probe with bad authority and then replace the same
        # sequence with a different, valid capability.
        baseline = self.recover(generation=self.generation + 1)
        malformed = self.make_goal(goal_x=3.10)
        malformed.revision = 0
        self.reject_without_native(
            malformed, "revision_zero", "zero-revision sequence")
        replacement = self.make_goal(
            sequence=int(malformed.sequence), goal_x=3.80)
        self.reject_without_native(
            replacement, "sequence_equal_conflict",
            "legal replacement of consumed malformed sequence")
        time.sleep(0.13)
        next_sequence = self.recover(goal_x=4.20)
        self.assertEqual(next_sequence.sequence, baseline.sequence + 2)

        # A high sequence with a basic state/valid mismatch is immutable, but
        # it must not install its foreign generation as current authority.
        baseline = self.recover(generation=self.generation + 1)
        accepted_generation = int(baseline.goal_generation)
        poison_sequence = self.sequence + 100
        poison = self.make_goal(
            generation=accepted_generation + 9000,
            sequence=poison_sequence, goal_x=5.10)
        poison.state = PlannerGoal.STATE_INVALID
        poison.valid = True
        self.sequence = poison_sequence
        self.reject_without_native(
            poison, "state_valid_mismatch",
            "high-sequence basic mismatch")
        time.sleep(0.13)
        recovered = self.recover(goal_x=5.60)
        self.assertEqual(recovered.sequence, poison_sequence + 1)
        self.assertEqual(recovered.goal_generation, accepted_generation)

        # Same-sequence conflict and rollback are latched failures.
        baseline = self.recover(generation=self.generation + 1)
        equal_conflict = copy.deepcopy(baseline)
        equal_conflict.goal_pose.position.y += 0.5
        self.reject_without_native(
            equal_conflict, "sequence_equal_conflict",
            "equal-sequence conflict")

        baseline = self.recover(generation=self.generation + 1)
        rollback = self.make_goal(sequence=int(baseline.sequence) - 1)
        self.reject_without_native(
            rollback, "sequence_rollback", "sequence rollback")

        # Switching manager epoch retires the old epoch permanently.  A replay
        # with an arbitrarily high sequence still cannot publish a native goal.
        old_epoch = self.epoch
        self.epoch += 1
        self.sequence = 0
        self.generation = 51001
        self.revision = 1
        self.recover(epoch=self.epoch, generation=self.generation)
        replay = self.make_goal(
            epoch=old_epoch, generation=99991, sequence=99999)
        self.reject_without_native(
            replay, "retired_manager_epoch", "retired epoch replay")


if __name__ == "__main__":
    rospy.init_node("scan_goal_bridge_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_goal_bridge",
        ScanGoalBridgeTest)
