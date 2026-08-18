#!/usr/bin/env python3
"""Synthetic cancel/apply/bound-trajectory contract for Phase 3C."""

import copy
import math
import threading
import time
import unittest

import rospy
import rostest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from hand_up_follow.msg import PlannerCommand, PlannerGoal
from hand_up_follow_scan_adapter.msg import (
    ScanGoal, ScanPlannerStatus, ScanTrajectory)


EPSILON = 1.0e-5


class ScanCandidateProtocolTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.goal_sequence = 0
        self.goal_revision = 1
        self.goal_generation = 41001
        self.manager_epoch = 31001
        self.status_sequence = 0
        self.planner_epoch = 51001
        # Start visibly above one so the restart regression proves that a
        # native high->1 reset is scoped by planner_epoch.
        self.next_trajectory_sequence = 101
        self.trajectories = {}
        self.response_orders = []
        self.published_trajectories = []
        self.last_published_odom = None
        self.last_published_odom_mono = None
        self.odom_yaw = 0.0
        self.goal_pose_x = 1.0
        self.planning_only = True
        self.respond_enabled = True
        self.hold_cancel_ack = False
        self.publish_goal_enabled = True
        self.publish_odom_enabled = True
        self.authority_goals = []
        self.commands = []
        self.frozen = []
        self.diagnostics = []
        self.prefix = str(rospy.get_param(
            "~prefix", "/scan_candidate_protocol")).rstrip("/")

        def topic(suffix):
            return self.prefix + "/" + suffix

        self.goal_publisher = rospy.Publisher(
            topic("goal"), PlannerGoal, queue_size=20)
        self.odom_publisher = rospy.Publisher(
            topic("odom"), Odometry, queue_size=20)
        self.status_publisher = rospy.Publisher(
            topic("authority_status"),
            ScanPlannerStatus, queue_size=50)
        self.trajectory_publisher = rospy.Publisher(
            topic("bound_trajectory"),
            ScanTrajectory, queue_size=10)
        rospy.Subscriber(
            topic("authority_goal"), ScanGoal,
            self.on_authority_goal, queue_size=50)
        rospy.Subscriber(
            topic("command"), PlannerCommand,
            self.on_command, queue_size=200)
        rospy.Subscriber(
            topic("execution_frozen"), Bool,
            self.on_frozen, queue_size=200)
        rospy.Subscriber(
            topic("candidate_diagnostics"), DiagnosticArray,
            self.on_diagnostics, queue_size=200)

        self.input_thread = threading.Thread(
            target=self.publish_inputs, name="candidate_protocol_inputs",
            daemon=True)
        self.input_thread.start()

    def tearDown(self):
        self.stop_event.set()
        if self.input_thread.is_alive():
            self.input_thread.join(timeout=1.0)

    @staticmethod
    def wait_until(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.01)
        if not predicate():
            raise AssertionError(label)

    def on_command(self, message):
        with self.lock:
            self.commands.append((time.monotonic(), copy.deepcopy(message)))
            if len(self.commands) > 2000:
                del self.commands[:1000]

    def on_frozen(self, message):
        with self.lock:
            self.frozen.append((time.monotonic(), bool(message.data)))
            if len(self.frozen) > 2000:
                del self.frozen[:1000]

    def on_diagnostics(self, message):
        if not message.status:
            return
        values = {
            item.key: item.value for item in message.status[0].values}
        with self.lock:
            self.diagnostics.append((time.monotonic(), values))
            if len(self.diagnostics) > 2000:
                del self.diagnostics[:1000]

    def on_authority_goal(self, message):
        envelope = copy.deepcopy(message)
        with self.lock:
            self.authority_goals.append((time.monotonic(), envelope))
            respond = self.respond_enabled
            hold_cancel = self.hold_cancel_ack and envelope.operation in (
                ScanGoal.OP_CANCEL, ScanGoal.OP_CANCEL_ALL)
        if respond and not hold_cancel:
            self.publish_planner_response(envelope)

    def latest_command(self):
        with self.lock:
            return copy.deepcopy(self.commands[-1][1]) if self.commands else None

    def first_stopped_after(self, started):
        with self.lock:
            for received, message in self.commands:
                if received >= started and self.command_is_stopped(message):
                    return received
        return None

    def authority_snapshot(self, started=0.0):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.authority_goals
                    if received >= started]

    @staticmethod
    def command_is_stopped(message):
        return (message is not None and not message.valid
                and not message.has_target
                and abs(float(message.vx)) <= EPSILON
                and abs(float(message.vy)) <= EPSILON
                and abs(float(message.wz)) <= EPSILON)

    def command_is_active(self, generation):
        message = self.latest_command()
        return bool(
            message is not None and message.valid and message.has_target
            and message.backend == "scan_planner"
            and message.authority_mode == PlannerCommand.AUTHORITY_GOAL_BOUND
            and message.manager_epoch == self.manager_epoch
            and message.goal_revision == self.goal_revision
            and message.goal_generation == generation
            and message.bound_goal_sequence > 0
            and message.backend_epoch > 0
            and message.command_sequence > 0
            and message.trajectory_sequence > 0
            and all(math.isfinite(float(value)) for value in (
                message.vx, message.vy, message.wz))
            and abs(float(message.vx)) <= 0.25 + EPSILON
            and abs(float(message.vy)) <= 0.15 + EPSILON
            and abs(float(message.wz)) <= 0.60 + EPSILON
            and math.hypot(float(message.vx), float(message.vy))
            <= 0.30 + EPSILON)

    def make_goal(self, stamp):
        with self.lock:
            self.goal_sequence += 1
            sequence = self.goal_sequence
            revision = self.goal_revision
            generation = self.goal_generation
            goal_pose_x = self.goal_pose_x
        message = PlannerGoal()
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.selection_header.seq = sequence
        message.selection_header.stamp = stamp
        message.selection_header.frame_id = "base_link"
        message.target_header.seq = sequence
        message.target_header.stamp = stamp
        message.target_header.frame_id = "base_link"
        message.manager_epoch = self.manager_epoch
        message.revision = revision
        message.sequence = sequence
        message.goal_generation = generation
        message.state = PlannerGoal.STATE_ACTIVE
        message.valid = True
        message.policy = "scan_candidate_protocol"
        message.mode = PlannerGoal.MODE_FOLLOW
        message.target_state = PlannerGoal.TARGET_TRACKED
        message.target_source = PlannerGoal.SOURCE_VISUAL_RANGE
        message.target_track_id = 7
        message.target_pose.position.x = 2.0
        message.target_pose.position.z = 0.4
        message.target_pose.orientation.w = 1.0
        message.goal_pose.position.x = goal_pose_x
        message.goal_pose.position.z = 0.4
        message.goal_pose.orientation.w = 1.0
        message.standoff_distance = 1.0
        message.target_distance = 2.0
        message.position_variance = 0.01
        message.target_confidence = 0.95
        message.detail = "synthetic_candidate_goal"
        return message

    @staticmethod
    def make_odom(stamp, yaw=0.0):
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.child_frame_id = "base_link"
        message.pose.pose.position.z = 0.4
        message.pose.pose.orientation.z = math.sin(0.5 * yaw)
        message.pose.pose.orientation.w = math.cos(0.5 * yaw)
        return message

    def publish_inputs(self):
        while not self.stop_event.wait(0.025) and not rospy.is_shutdown():
            stamp = rospy.Time.now()
            with self.lock:
                publish_goal = self.publish_goal_enabled
                publish_odom = self.publish_odom_enabled
                odom_yaw = self.odom_yaw
            if publish_goal:
                self.goal_publisher.publish(self.make_goal(stamp))
            if publish_odom:
                odom = self.make_odom(stamp, odom_yaw)
                self.odom_publisher.publish(odom)
                with self.lock:
                    self.last_published_odom = copy.deepcopy(odom)
                    self.last_published_odom_mono = time.monotonic()

    def make_status(self, envelope, trajectory_sequence, planning_only=False):
        with self.lock:
            self.status_sequence += 1
            sequence = self.status_sequence
        message = ScanPlannerStatus()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "odom"
        message.planner_epoch = self.planner_epoch
        message.sequence = sequence
        message.adapter_epoch = envelope.adapter_epoch
        message.scan_goal_sequence = envelope.sequence
        if envelope.operation == ScanGoal.OP_APPLY:
            goal = envelope.goal
            message.manager_epoch = goal.manager_epoch
            message.goal_revision = goal.revision
            message.bound_goal_sequence = goal.sequence
            message.goal_generation = goal.goal_generation
            message.valid = True
            message.goal_active = True
            message.odom_fresh = True
            message.sensor_fresh = True
            if planning_only:
                message.native_trajectory_id = -1
                message.state = ScanPlannerStatus.STATE_PLANNING
                message.trajectory_active = False
                message.detail = "synthetic_planning"
            else:
                message.trajectory_sequence = trajectory_sequence
                message.native_trajectory_id = trajectory_sequence
                message.state = ScanPlannerStatus.STATE_ACTIVE
                message.trajectory_active = True
                message.detail = "synthetic_active"
        else:
            message.native_trajectory_id = -1
            message.state = ScanPlannerStatus.STATE_STOPPED
            message.valid = True
            message.goal_active = False
            message.trajectory_active = False
            message.odom_fresh = True
            message.sensor_fresh = True
            message.detail = "synthetic_cancelled"
        return message

    def make_trajectory(self, envelope, trajectory_sequence):
        message = ScanTrajectory()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = "odom"
        message.planner_epoch = self.planner_epoch
        message.trajectory_sequence = trajectory_sequence
        message.native_trajectory_id = trajectory_sequence
        message.adapter_epoch = envelope.adapter_epoch
        message.scan_goal_sequence = envelope.sequence
        message.manager_epoch = envelope.goal.manager_epoch
        message.goal_revision = envelope.goal.revision
        message.bound_goal_sequence = envelope.goal.sequence
        message.goal_generation = envelope.goal.goal_generation
        message.valid = True
        message.order = 3
        message.duration = rospy.Duration.from_sec(2.0)
        # SCAN's UniformBspline extends the active [0, 2] domain with
        # strictly increasing knots on both sides; do not use a clamped
        # representation that the patched tracker correctly rejects.
        message.knots = [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0,
                         1.5, 2.0, 2.5, 3.0, 3.5]
        message.control_points = [
            Point(x=0.10 * index, y=0.0, z=0.4)
            for index in range(7)]
        message.yaw_points = []
        message.yaw_dt = 0.0
        message.detail = "synthetic_bound_trajectory"
        return message

    def publish_planner_response(self, envelope):
        trajectory = None
        trajectory_sequence = 0
        with self.lock:
            planning_only = self.planning_only
        if envelope.operation == ScanGoal.OP_APPLY and not planning_only:
            key = (int(envelope.adapter_epoch), int(envelope.sequence))
            with self.lock:
                if key not in self.trajectories:
                    sequence = self.next_trajectory_sequence
                    self.next_trajectory_sequence += 1
                    self.trajectories[key] = self.make_trajectory(
                        envelope, sequence)
                trajectory = copy.deepcopy(self.trajectories[key])
                trajectory_sequence = int(trajectory.trajectory_sequence)
        status = self.make_status(
            envelope, trajectory_sequence, planning_only=planning_only)
        if trajectory is not None and trajectory_sequence % 2:
            # The pinned C++ publishes trajectory before ACTIVE status. Hold
            # that mismatch open across several tracker cycles to prove the
            # pending-pair barrier is non-destructive.
            self.trajectory_publisher.publish(trajectory)
            time.sleep(0.05)
            self.status_publisher.publish(status)
            order = "trajectory_first"
        else:
            # The next generation deliberately reverses the cross-topic
            # order; neither ordering is guaranteed by TCPROS.
            self.status_publisher.publish(status)
            if trajectory is not None:
                time.sleep(0.05)
                # Exact replay is legal; equal-sequence mutation is not.
                self.trajectory_publisher.publish(trajectory)
            order = "status_first"
        with self.lock:
            self.response_orders.append((
                (int(trajectory.planner_epoch)
                 if trajectory is not None else int(status.planner_epoch)),
                int(trajectory_sequence), order))
            if trajectory is not None:
                self.published_trajectories.append(copy.deepcopy(trajectory))

    def restart_planner_epoch(self):
        # Simulate a clean SCAN process restart without changing the accepted
        # ScanGoal. Native trajectory ordering restarts inside the new epoch;
        # tracker/router ordering must not.
        with self.lock:
            self.respond_enabled = False
        time.sleep(0.10)
        with self.lock:
            self.planner_epoch += 1
            new_epoch = self.planner_epoch
            self.status_sequence = 1
            self.next_trajectory_sequence = 1
            self.trajectories.clear()
        # A newly started process first announces its epoch while stopped.
        # This lets the bridge complete its mandatory CANCEL_ALL handshake;
        # the first bound trajectory in the new epoch can then really be 1.
        announcement = ScanPlannerStatus()
        announcement.header.stamp = rospy.Time.now()
        announcement.header.frame_id = "odom"
        announcement.planner_epoch = new_epoch
        announcement.sequence = 1
        announcement.native_trajectory_id = -1
        announcement.state = ScanPlannerStatus.STATE_STOPPED
        announcement.valid = True
        announcement.odom_fresh = True
        announcement.sensor_fresh = True
        announcement.detail = "synthetic_planner_restarted"
        announced_at = time.monotonic()
        self.status_publisher.publish(announcement)
        self.wait_until(
            lambda: any(
                message.operation == ScanGoal.OP_CANCEL_ALL
                for _, message in self.authority_snapshot(announced_at)),
            1.0, "bridge did not establish restart cancel barrier")
        with self.lock:
            self.respond_enabled = True
        return new_epoch, announced_at

    def first_frozen_diagnostic_after(self, started, after_sequence):
        with self.lock:
            for received, values in self.diagnostics:
                if (received >= started
                        and values.get("execution_frozen") == "true"
                        and int(values.get("command_sequence", "0"))
                        > after_sequence):
                    return dict(values)
        return None

    def command_with_sequence(self, sequence):
        with self.lock:
            for _received, message in self.commands:
                if int(message.command_sequence) == sequence:
                    return copy.deepcopy(message)
        return None

    def assert_heading_freeze_first_frame_zero(self):
        moving = self.latest_command()
        self.assertTrue(self.command_is_active(self.goal_generation))
        self.assertGreater(math.hypot(float(moving.vx), float(moving.vy)),
                           EPSILON)
        before_sequence = int(moving.command_sequence)
        started = time.monotonic()
        with self.lock:
            self.odom_yaw = math.pi
        self.wait_until(
            lambda: self.first_frozen_diagnostic_after(
                started, before_sequence) is not None,
            0.7, "tracker did not enter heading freeze")
        diagnostic = self.first_frozen_diagnostic_after(
            started, before_sequence)
        frozen_sequence = int(diagnostic["command_sequence"])
        self.wait_until(
            lambda: self.command_with_sequence(frozen_sequence) is not None,
            0.3, "frozen diagnostic had no matching command")
        first_frozen_command = self.command_with_sequence(frozen_sequence)
        self.assertTrue(first_frozen_command.valid)
        self.assertLessEqual(abs(float(first_frozen_command.vx)), EPSILON)
        self.assertLessEqual(abs(float(first_frozen_command.vy)), EPSILON)
        self.assertGreater(abs(float(first_frozen_command.wz)), EPSILON)
        with self.lock:
            self.odom_yaw = 0.0
        self.wait_until(
            lambda: (self.command_is_active(self.goal_generation)
                     and math.hypot(
                         float(self.latest_command().vx),
                         float(self.latest_command().vy)) > EPSILON),
            0.7, "tracker did not leave heading freeze")

    def assert_equal_stamp_odom_replay_does_not_renew(self):
        with self.lock:
            self.publish_odom_enabled = False
        # Let any already-created fresh odometry reach the subscriber, then
        # snapshot the final sample and replay that exact transport payload.
        time.sleep(0.08)
        with self.lock:
            replay = copy.deepcopy(self.last_published_odom)
            dropout_at = self.last_published_odom_mono
        self.assertIsNotNone(replay)
        self.assertIsNotNone(dropout_at)
        replay_until = dropout_at + 0.30
        while time.monotonic() < replay_until and not rospy.is_shutdown():
            self.odom_publisher.publish(replay)
            time.sleep(0.02)
        stopped_at = self.first_stopped_after(dropout_at)
        self.assertIsNotNone(
            stopped_at, "equal-stamp odom replay did not revoke motion")
        self.assertLessEqual(
            stopped_at - dropout_at, 0.25,
            "equal-stamp odom replay exceeded the revoke budget")
        self.assertTrue(
            self.command_is_stopped(self.latest_command()),
            "equal-stamp odom replay renewed the tracker lease")
        with self.lock:
            self.publish_odom_enabled = True

    def assert_planner_restart_sequence_is_monotonic(self):
        before = self.latest_command()
        self.assertTrue(self.command_is_active(self.goal_generation))
        before_local_sequence = int(before.trajectory_sequence)
        with self.lock:
            old_epoch = self.planner_epoch
            old_native_sequences = [
                int(message.trajectory_sequence)
                for message in self.published_trajectories
                if int(message.planner_epoch) == old_epoch]
        self.assertTrue(old_native_sequences)
        self.assertGreater(max(old_native_sequences), 1)
        new_epoch, restart_at = self.restart_planner_epoch()
        self.wait_until(
            lambda: self.first_stopped_after(restart_at) is not None,
            0.30, "planner restart did not revoke the old trajectory")
        self.assertLessEqual(
            self.first_stopped_after(restart_at) - restart_at, 0.25,
            "planner restart exceeded the revoke budget")
        self.wait_until(
            lambda: (self.command_is_active(self.goal_generation)
                     and int(self.latest_command().trajectory_sequence)
                     > before_local_sequence),
            3.0, "tracker did not recover across planner epoch restart")
        after = self.latest_command()
        self.assertGreater(
            int(after.trajectory_sequence), before_local_sequence)
        with self.lock:
            restarted = [
                copy.deepcopy(message)
                for message in self.published_trajectories
                if int(message.planner_epoch) == new_epoch]
        self.assertTrue(restarted)
        self.assertEqual(int(restarted[0].trajectory_sequence), 1)
        return (before_local_sequence, int(after.trajectory_sequence),
                restart_at)

    def assert_extreme_quaternion_is_recoverable(self):
        generation = self.goal_generation
        with self.lock:
            self.publish_goal_enabled = False
        # Drain a goal already snapshotted by the publisher thread before the
        # explicit malformed, strictly newer envelope below.
        time.sleep(0.08)
        malformed = self.make_goal(rospy.Time.now())
        malformed.goal_pose.orientation.x = 1.0e308
        malformed.goal_pose.orientation.w = 0.0
        rejected_at = time.monotonic()
        self.goal_publisher.publish(malformed)
        self.wait_until(
            lambda: self.first_stopped_after(rejected_at) is not None,
            0.30, "extreme quaternion did not revoke the candidate")
        with self.lock:
            self.publish_goal_enabled = True
        self.wait_until(
            lambda: self.command_is_active(generation), 4.0,
            "bridge worker did not recover after extreme quaternion")

    def advance_authority(self):
        with self.lock:
            self.goal_revision += 1
            self.goal_generation += 1
            return self.goal_generation

    def test_cancel_apply_binding_and_fail_closed_dropouts(self):
        self.wait_until(
            lambda: (self.goal_publisher.get_num_connections() >= 2
                     and self.odom_publisher.get_num_connections() >= 1
                     and self.status_publisher.get_num_connections() >= 2
                     and self.trajectory_publisher.get_num_connections() >= 1),
            5.0, "candidate nodes did not subscribe to synthetic inputs")
        first_generation = self.goal_generation
        self.wait_until(
            lambda: any(
                message.operation == ScanGoal.OP_APPLY
                for _, message in self.authority_snapshot()),
            5.0, "cancel/apply handshake did not reach PLANNING")
        first_apply_at, planning_apply = next(
            (received, message)
            for received, message in self.authority_snapshot()
            if message.operation == ScanGoal.OP_APPLY)

        # PLANNING acknowledges the APPLY authority, but it does not prove
        # that a trajectory exists. Keep exact PLANNING heartbeats alive for
        # longer than max_dispatch_interval and require the bridge to retain
        # that APPLY instead of cycling through a time-based cancel barrier.
        time.sleep(1.35)
        planning_window = self.authority_snapshot(first_apply_at)
        planning_replays = [
            message for _, message in planning_window
            if message.operation == ScanGoal.OP_APPLY]
        self.assertGreaterEqual(len(planning_replays), 2)
        self.assertTrue(all(
            message.adapter_epoch == planning_apply.adapter_epoch
            and message.sequence == planning_apply.sequence
            for message in planning_replays))
        self.assertFalse(any(
            message.operation in (ScanGoal.OP_CANCEL, ScanGoal.OP_CANCEL_ALL)
            for _, message in planning_window),
            "max_dispatch_interval cancelled a still-PLANNING APPLY")

        # Position/yaw thresholds remain valid reasons to refresh a planning
        # goal. Prove the time guard did not accidentally suppress them.
        with self.lock:
            pose_change_at = time.monotonic()
            self.goal_pose_x = 1.25
        self.wait_until(
            lambda: any(
                message.operation in (ScanGoal.OP_CANCEL, ScanGoal.OP_CANCEL_ALL)
                for _, message in self.authority_snapshot(pose_change_at)),
            0.5, "pose update did not cancel the PLANNING APPLY")
        with self.lock:
            self.planning_only = False
        self.wait_until(
            lambda: self.command_is_active(first_generation), 5.0,
            "cancel/apply handshake did not produce an active candidate")

        active = self.latest_command()
        self.assertGreater(abs(float(active.vx)), EPSILON)
        self.assertEqual(active.header.frame_id, "base_link")
        self.assertEqual(active.target_state, PlannerCommand.TARGET_TRACKED)
        self.assertTrue(self.frozen)
        self.assertFalse(self.frozen[-1][1])

        self.assert_heading_freeze_first_frame_zero()
        self.assert_extreme_quaternion_is_recoverable()

        # Once APPLY is acknowledged, lease refreshes must replay the exact
        # ScanGoal sequence rather than silently minting new authority.
        apply = next(
            message for _, message in reversed(self.authority_snapshot())
            if message.operation == ScanGoal.OP_APPLY)
        self.wait_until(
            lambda: sum(
                1 for _, message in self.authority_snapshot()
                if (message.operation == ScanGoal.OP_APPLY
                    and message.adapter_epoch == apply.adapter_epoch
                    and message.sequence == apply.sequence)) >= 2,
            0.8, "bridge did not exact-replay the accepted APPLY lease")

        # A new PlannerGoal generation first requires cancellation. Holding
        # the cancel ACK proves that no new APPLY or command can cross it.
        with self.lock:
            self.hold_cancel_ack = True
        barrier_at = time.monotonic()
        second_generation = self.advance_authority()
        self.wait_until(
            lambda: self.first_stopped_after(barrier_at) is not None, 0.30,
            "generation transition did not revoke candidate motion")
        self.assertLessEqual(
            self.first_stopped_after(barrier_at) - barrier_at, 0.25,
            "generation transition exceeded the revoke budget")
        time.sleep(0.20)
        blocked = self.authority_snapshot(barrier_at)
        self.assertTrue(any(message.operation in (
            ScanGoal.OP_CANCEL, ScanGoal.OP_CANCEL_ALL)
                            for _, message in blocked))
        self.assertFalse(any(
            message.operation == ScanGoal.OP_APPLY
            and message.goal.goal_generation == second_generation
            for _, message in blocked),
            "new generation crossed an unacknowledged cancel barrier")

        with self.lock:
            self.hold_cancel_ack = False
        self.wait_until(
            lambda: self.command_is_active(second_generation), 4.0,
            "candidate did not recover through cancel ACK + new APPLY")

        with self.lock:
            observed_orders = {
                order for _epoch, sequence, order in self.response_orders
                if sequence > 0}
        self.assertIn("trajectory_first", observed_orders)
        self.assertIn("status_first", observed_orders)

        self.assert_planner_restart_sequence_is_monotonic()

        # Equal-stamp odometry replay is transport duplication, not a new
        # physical sample, and must not keep motion alive. A new generation is
        # required afterward because the stale-input fault revoked trajectory.
        self.assert_equal_stamp_odom_replay_does_not_renew()
        third_generation = self.advance_authority()
        self.wait_until(
            lambda: self.command_is_active(third_generation), 4.0,
            "candidate did not recover after stale odom revocation")

        # A planner-status heartbeat cannot be inferred from the trajectory.
        # Stop only fake planner responses while goal and odom remain fresh.
        with self.lock:
            self.respond_enabled = False
        dropout_at = time.monotonic()
        self.wait_until(
            lambda: self.first_stopped_after(dropout_at) is not None, 0.35,
            "planner-status dropout did not revoke the candidate")
        self.assertLessEqual(
            self.first_stopped_after(dropout_at) - dropout_at, 0.25,
            "planner-status revocation exceeded the isolated budget")


if __name__ == "__main__":
    rospy.init_node("scan_candidate_protocol_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_candidate_protocol",
        ScanCandidateProtocolTest)
