#!/usr/bin/env python3
"""Black-box authority, replay, revoke, and vy contract for the router."""

import copy
import threading
import time
import unittest

import roslaunch
import rospy
import rostest

from hand_up_follow.msg import (
    FollowCommand, PlannerCommand, PlannerGoal, PlannerStatus)


EPSILON = 1.0e-6


class PlannerRouterGoalBoundTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.outputs = []
        self.statuses = []
        self.goal_publisher = rospy.Publisher(
            "/planner_router_goal_bound/goal", PlannerGoal, queue_size=20)
        self.command_publisher = rospy.Publisher(
            "/planner_router_goal_bound/command",
            PlannerCommand, queue_size=20)
        rospy.Subscriber(
            "/planner_router_goal_bound/output", FollowCommand,
            self.on_output, queue_size=200)
        rospy.Subscriber(
            "/planner_router_goal_bound/status", PlannerStatus,
            self.on_status, queue_size=200)

    def on_output(self, message):
        with self.lock:
            self.outputs.append((time.monotonic(), message))
            if len(self.outputs) > 4000:
                del self.outputs[:2000]

    def on_status(self, message):
        with self.lock:
            self.statuses.append((time.monotonic(), message))
            if len(self.statuses) > 4000:
                del self.statuses[:2000]

    @staticmethod
    def wait_until(predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.005)
        if not predicate():
            raise AssertionError(message)

    def latest_output(self):
        with self.lock:
            return self.outputs[-1][1] if self.outputs else None

    def latest_status(self):
        with self.lock:
            return self.statuses[-1][1] if self.statuses else None

    def output_events_since(self, started):
        with self.lock:
            return [event for event in self.outputs if event[0] >= started]

    @staticmethod
    def is_zero(message):
        return (message is not None and not message.has_target
                and abs(float(message.vx)) <= EPSILON
                and abs(float(message.vy)) <= EPSILON
                and abs(float(message.wz)) <= EPSILON)

    @staticmethod
    def make_goal(epoch, revision, sequence, generation,
                  valid=True, detail="goal_active"):
        now = rospy.Time.now()
        goal = PlannerGoal()
        goal.header.stamp = now
        goal.header.frame_id = "odom"
        goal.selection_header.stamp = now
        goal.selection_header.frame_id = "camera_link"
        goal.target_header.stamp = now
        goal.target_header.frame_id = "camera_link"
        goal.manager_epoch = epoch
        goal.revision = revision
        goal.sequence = sequence
        goal.goal_generation = generation
        goal.state = (PlannerGoal.STATE_ACTIVE if valid
                      else PlannerGoal.STATE_INVALID)
        goal.valid = valid
        goal.policy = "visual_range"
        goal.mode = PlannerGoal.MODE_FOLLOW
        goal.target_state = PlannerGoal.TARGET_TRACKED
        goal.target_source = PlannerGoal.SOURCE_VISUAL_RANGE
        goal.target_track_id = 17
        goal.target_pose.position.x = 2.2
        goal.target_pose.orientation.w = 1.0
        goal.goal_pose.position.x = 1.0
        goal.goal_pose.orientation.w = 1.0
        goal.standoff_distance = 1.2
        goal.target_distance = 2.2
        goal.position_variance = 0.02
        goal.target_confidence = 0.95
        goal.detail = detail
        return goal

    @staticmethod
    def make_command(goal, backend_epoch, command_sequence,
                     trajectory_sequence, bound_goal_sequence=None,
                     vx=0.22, vy=0.12, wz=-0.31):
        command = PlannerCommand()
        command.header.stamp = rospy.Time.now()
        command.header.frame_id = "base_link"
        command.backend = "scan_planner"
        command.goal_generation = goal.goal_generation
        command.authority_mode = PlannerCommand.AUTHORITY_GOAL_BOUND
        command.manager_epoch = goal.manager_epoch
        command.goal_revision = goal.revision
        command.bound_goal_sequence = (
            goal.sequence if bound_goal_sequence is None
            else bound_goal_sequence)
        command.backend_epoch = backend_epoch
        command.command_sequence = command_sequence
        command.trajectory_sequence = trajectory_sequence
        command.valid = True
        command.mode = PlannerCommand.MODE_FOLLOW
        command.has_target = True
        command.target_state = PlannerCommand.TARGET_TRACKED
        command.vx = vx
        command.vy = vy
        command.wz = wz
        command.detail = "goal_bound_test"
        return command

    def publish_goal(self, goal):
        self.goal_publisher.publish(goal)

    def publish_command(self, command):
        command.header.stamp = rospy.Time.now()
        self.command_publisher.publish(command)

    def wait_for_motion(self, vx=0.22, vy=0.12, wz=-0.31,
                        label="command"):
        self.wait_until(
            lambda: (self.latest_output() is not None
                     and self.latest_output().has_target
                     and abs(self.latest_output().vx - vx) <= EPSILON
                     and abs(self.latest_output().vy - vy) <= EPSILON
                     and abs(self.latest_output().wz - wz) <= EPSILON),
            1.0, "%s was not routed" % label)

    def wait_for_goal_authority(self, goal, label):
        self.wait_until(
            lambda: (self.latest_status() is not None
                     and self.latest_status().authority_ready
                     and self.latest_status().expected_manager_epoch
                     == goal.manager_epoch
                     and self.latest_status().expected_goal_revision
                     == goal.revision
                     and self.latest_status().expected_goal_generation
                     == goal.goal_generation
                     and self.latest_status().expected_goal_sequence
                     == goal.sequence),
            1.0, "%s authority was not established" % label)

    def require_zero_after(self, started, label):
        self.wait_until(
            lambda: any(self.is_zero(message)
                        for _, message in self.output_events_since(started)),
            0.5, "%s did not revoke motion" % label)
        barrier = time.monotonic()
        rospy.sleep(0.06)
        events = self.output_events_since(barrier)
        self.assertGreaterEqual(len(events), 3, label + " lost router heartbeat")
        self.assertFalse(
            [message for _, message in events if not self.is_zero(message)],
            label + " republished motion after its stop barrier")

    def wait_status(self, state, tokens, label):
        def matches():
            status = self.latest_status()
            return (status is not None and status.state == state
                    and any(token in status.detail for token in tokens))

        self.wait_until(matches, 1.0, "%s status missing: %r" % (
            label, self.latest_status()))
        return self.latest_status()

    def assert_startup_budget_rejections(self):
        namespace = "/planner_router_goal_bound_invalid"
        process_startup_timeout = 6.0
        base = {
            "planner_backend": "scan_planner",
            "planner_shadow_backend": "none",
            "planner_authority_mode": "goal_bound",
            "planner_expected_goal_generation": 0,
            "planner_command_timeout": 0.20,
            "planner_goal_timeout": 0.20,
            "planner_future_stamp_tolerance": 0.05,
            "planner_goal_future_stamp_tolerance": 0.05,
            "planner_goal_frame": "odom",
            "planner_command_frame": "base_link",
            "planner_rate": 100.0,
            "planner_status_rate": 100.0,
            "planner_max_revoke_latency": 0.25,
        }
        launcher = roslaunch.scriptapi.ROSLaunch()
        launcher.start()

        def launch_case(name, overrides):
            private_namespace = namespace + "/" + name
            parameters = dict(base)
            parameters.update(overrides)
            rospy.set_param(private_namespace, parameters)
            node = roslaunch.core.Node(
                "hand_up_follow", "planner_router_node.py",
                name=name, namespace=namespace, output="log")
            return launcher.launch(node)

        processes = []
        try:
            # Calibrate the in-test launcher with a 0.20 s lease plus a
            # 100 Hz worker period (0.21 s total). Wait for its latched status,
            # rather than merely observing a live OS process: on slower
            # targets the Python process can spend more than 0.15 s importing
            # rospy/numpy before it reaches configuration validation.
            accepted = launch_case("accepted_budget_profile", {})
            processes.append(accepted)
            accepted_status = rospy.wait_for_message(
                namespace + "/follow/planner/status", PlannerStatus,
                timeout=process_startup_timeout)
            self.assertTrue(
                accepted.is_alive(),
                "goal-bound router rejected a 0.21 s total budget")
            self.assertEqual(
                accepted_status.authority_mode,
                PlannerStatus.AUTHORITY_GOAL_BOUND)
            accepted.stop()
            self.wait_until(
                lambda: not accepted.is_alive(), 1.0,
                "valid calibration router did not stop")

            cases = (
                ("command_lease_plus_period_over_budget",
                 {"planner_command_timeout": 0.25}),
                ("goal_lease_plus_period_over_budget",
                 {"planner_goal_timeout": 0.25}),
                ("slow_worker_plus_lease_over_budget",
                 {"planner_rate": 10.0}),
            )
            for name, overrides in cases:
                process = launch_case(name, overrides)
                processes.append(process)
                self.wait_until(
                    lambda process=process: not process.is_alive(),
                    process_startup_timeout,
                    "%s did not reject startup" % name)
                self.assertIsNotNone(
                    getattr(process, "exit_code", None),
                    "%s exited without a recorded process status" % name)
                self.assertNotEqual(
                    process.exit_code, 0,
                    "%s accepted an invalid startup budget" % name)
        finally:
            for process in processes:
                if process.is_alive():
                    process.stop()
            launcher.stop()
            if rospy.has_param(namespace):
                rospy.delete_param(namespace)

    def test_goal_bound_contract(self):
        self.wait_until(
            lambda: (self.goal_publisher.get_num_connections() > 0
                     and self.command_publisher.get_num_connections() > 0),
            3.0, "router subscriptions did not connect")
        self.wait_until(
            lambda: self.latest_output() is not None,
            2.0, "router did not publish its startup stop")
        self.wait_until(
            lambda: self.latest_status() is not None,
            2.0, "router did not publish startup status")
        self.assertTrue(self.is_zero(self.latest_output()))
        status = self.latest_status()
        self.assertEqual(
            status.authority_mode, PlannerStatus.AUTHORITY_GOAL_BOUND)
        self.assertFalse(status.authority_ready)
        self.assertEqual(status.state, PlannerStatus.STATE_WAITING)

        self.assert_startup_budget_rejections()

        epoch_one = 10101
        goal_one = self.make_goal(epoch_one, 1, 1, 1001)
        self.publish_goal(goal_one)
        self.wait_for_goal_authority(goal_one, "first goal")
        command_one = self.make_command(goal_one, 7001, 1, 1)
        self.publish_command(command_one)
        self.wait_for_motion(label="first bound command")
        self.wait_until(
            lambda: (self.latest_status() is not None
                     and self.latest_status().state
                     == PlannerStatus.STATE_ACTIVE),
            1.0, "first command status was not active")
        status = self.latest_status()
        self.assertEqual(status.accepted_manager_epoch, epoch_one)
        self.assertEqual(status.accepted_goal_revision, 1)
        self.assertEqual(status.accepted_goal_generation, 1001)
        self.assertEqual(status.accepted_goal_sequence, 1)
        self.assertEqual(status.accepted_backend_epoch, 7001)
        self.assertEqual(status.accepted_command_sequence, 1)
        self.assertEqual(status.accepted_trajectory_sequence, 1)

        # A command rejected before the ordering gate must never be cached and
        # become active later when external state changes. First send a
        # binding to a not-yet-seen goal heartbeat, then advance that heartbeat
        # without republishing the command.
        premature = self.make_command(
            goal_one, 7001, 2, 1, bound_goal_sequence=2)
        premature_at = time.monotonic()
        self.publish_command(premature)
        self.require_zero_after(premature_at, "future bound goal sequence")
        goal_one_sequence_two = self.make_goal(epoch_one, 1, 2, 1001)
        heartbeat_at = time.monotonic()
        self.publish_goal(goal_one_sequence_two)
        self.wait_for_goal_authority(
            goal_one_sequence_two, "future binding heartbeat")
        rospy.sleep(0.12)
        self.assertFalse(
            [message for _, message in self.output_events_since(heartbeat_at)
             if not self.is_zero(message)],
            "rejected future binding activated without a new command")

        # The same rule applies to a future-dated source stamp: merely waiting
        # for ROS time to catch up cannot authorize the rejected payload.
        future = self.make_command(
            goal_one_sequence_two, 7001, 2, 1,
            bound_goal_sequence=2)
        future.header.stamp = rospy.Time.now() + rospy.Duration(0.20)
        future_at = time.monotonic()
        self.command_publisher.publish(future)
        self.require_zero_after(future_at, "future command stamp")
        rospy.sleep(0.22)
        self.assertFalse(
            [message for _, message in self.output_events_since(future_at)
             if not self.is_zero(message)],
            "rejected future command activated as time advanced")
        goal_one_sequence_three = self.make_goal(epoch_one, 1, 3, 1001)
        self.publish_goal(goal_one_sequence_three)
        self.wait_for_goal_authority(
            goal_one_sequence_three, "post-rejection heartbeat")

        # The configured engineering limits are inclusive. Each axis just
        # beyond its limit must revoke the previous command immediately; a
        # later, correctly ordered in-range command may recover.
        at_limits = self.make_command(
            goal_one_sequence_three, 7001, 2, 1,
            vx=0.40, vy=-0.20, wz=0.96)
        self.publish_command(at_limits)
        self.wait_for_motion(
            vx=0.40, vy=-0.20, wz=0.96, label="inclusive velocity limits")
        velocity_cases = (
            (3, {"vx": 0.401}, "velocity_limit_vx"),
            (5, {"vy": -0.201}, "velocity_limit_vy"),
            (7, {"wz": 0.961}, "velocity_limit_wz"),
        )
        for index, (sequence, override, reason) in enumerate(
                velocity_cases, start=4):
            # The production goal manager heartbeats at 50 Hz. Refresh this
            # synthetic authority between fault-injection cases so the test
            # exercises velocity rejection rather than accidentally crossing
            # the independent 0.20 s goal lease.
            current_goal = self.make_goal(
                epoch_one, 1, index, 1001)
            self.publish_goal(current_goal)
            self.wait_for_goal_authority(
                current_goal, reason + " authority heartbeat")
            values = {"vx": 0.22, "vy": 0.12, "wz": -0.31}
            values.update(override)
            over_limit = self.make_command(
                current_goal, 7001, sequence, 1, **values)
            rejected_at = time.monotonic()
            self.publish_command(over_limit)
            self.require_zero_after(rejected_at, reason)
            self.wait_status(
                PlannerStatus.STATE_REJECTED, (reason,), reason)
            recovered = self.make_command(
                current_goal, 7001, sequence + 1, 1)
            self.publish_command(recovered)
            self.wait_for_motion(label=reason + " recovery")

        # A malformed higher sequence consumes the ordering watermark. This
        # prevents a delayed pre-fault goal/trajectory from becoming current,
        # while a still-higher heartbeat in the same authority can recover.
        malformed = self.make_goal(epoch_one, 1, 50, 0)
        malformed_at = time.monotonic()
        self.publish_goal(malformed)
        self.require_zero_after(malformed_at, "malformed high goal sequence")
        self.wait_status(
            PlannerStatus.STATE_REJECTED, ("goal_generation_zero",),
            "malformed high goal sequence")
        recovered_goal_one = self.make_goal(epoch_one, 1, 51, 1001)
        self.publish_goal(recovered_goal_one)
        self.wait_for_goal_authority(
            recovered_goal_one, "malformed goal recovery")
        pre_fault_binding = self.make_command(
            recovered_goal_one, 7001, 9, 1, bound_goal_sequence=1)
        pre_fault_at = time.monotonic()
        self.publish_command(pre_fault_binding)
        self.require_zero_after(pre_fault_at, "pre-malformed goal binding")
        fresh_after_fault = self.make_command(
            recovered_goal_one, 7001, 10, 1, bound_goal_sequence=51)
        self.publish_command(fresh_after_fault)
        self.wait_for_motion(label="malformed watermark recovery")

        # A newer heartbeat in the same authority does not invalidate an
        # already bound trajectory; its sequence must only be <= latest.
        goal_one_heartbeat = self.make_goal(epoch_one, 1, 52, 1001)
        self.publish_goal(goal_one_heartbeat)
        self.wait_for_goal_authority(goal_one_heartbeat, "goal heartbeat")
        command_two = self.make_command(
            goal_one_heartbeat, 7001, 11, 1, bound_goal_sequence=51)
        self.publish_command(command_two)
        self.wait_for_motion(label="older-bound current trajectory")

        # Generation change is an immediate stop barrier. A delayed command
        # from the retired generation cannot reactivate motion.
        goal_two = self.make_goal(epoch_one, 2, 53, 1002)
        changed_at = time.monotonic()
        self.publish_goal(goal_two)
        self.require_zero_after(changed_at, "generation switch")
        self.wait_for_goal_authority(goal_two, "second generation")
        delayed = self.make_command(goal_one_heartbeat, 7001, 12, 2)
        delayed_at = time.monotonic()
        self.publish_command(delayed)
        self.require_zero_after(delayed_at, "retired generation command")
        command_three = self.make_command(goal_two, 7001, 3, 2)
        self.publish_command(command_three)
        self.wait_for_motion(label="new generation command")

        # Command rollback is a generation-scoped latched fault.
        goal_two_heartbeat = self.make_goal(epoch_one, 2, 54, 1002)
        self.publish_goal(goal_two_heartbeat)
        self.wait_for_goal_authority(
            goal_two_heartbeat, "command rollback authority heartbeat")
        rollback = self.make_command(goal_two_heartbeat, 7001, 2, 2)
        rollback_at = time.monotonic()
        self.publish_command(rollback)
        self.require_zero_after(rollback_at, "command sequence rollback")
        self.wait_status(
            PlannerStatus.STATE_REJECTED, ("command_sequence_rollback",),
            "command rollback")
        later = self.make_command(goal_two_heartbeat, 7001, 4, 3)
        later_at = time.monotonic()
        self.publish_command(later)
        self.require_zero_after(later_at, "latched command fault")

        # A new goal generation clears the command-order latch and permits a
        # restarted backend epoch. A later epoch switch inside that generation
        # is rejected.
        goal_three = self.make_goal(epoch_one, 3, 60, 1003)
        self.publish_goal(goal_three)
        self.wait_for_goal_authority(goal_three, "third generation")
        restarted = self.make_command(goal_three, 8001, 1, 1)
        self.publish_command(restarted)
        self.wait_for_motion(label="backend restart after generation switch")
        switched_epoch = self.make_command(goal_three, 8002, 2, 2)
        switched_at = time.monotonic()
        self.publish_command(switched_epoch)
        self.require_zero_after(switched_at, "backend epoch switch")
        self.wait_status(
            PlannerStatus.STATE_REJECTED,
            ("backend_epoch_changed_within_goal",),
            "backend epoch switch")

        # Recover again, then exercise trajectory ordering independently from
        # command ordering.
        goal_four = self.make_goal(epoch_one, 4, 61, 1004)
        self.publish_goal(goal_four)
        self.wait_for_goal_authority(goal_four, "fourth generation")
        trajectory_three = self.make_command(goal_four, 8002, 1, 3)
        self.publish_command(trajectory_three)
        self.wait_for_motion(label="trajectory ordering setup")
        trajectory_rollback = self.make_command(goal_four, 8002, 2, 2)
        trajectory_rollback_at = time.monotonic()
        self.publish_command(trajectory_rollback)
        self.require_zero_after(
            trajectory_rollback_at, "trajectory sequence rollback")
        self.wait_status(
            PlannerStatus.STATE_REJECTED,
            ("trajectory_sequence_rollback",),
            "trajectory rollback")

        # A wall-time goal lease expires even while command stamps/receipts
        # continue to refresh and an identical goal sequence is replayed.
        # Recovery requires a newly bound goal sequence, so the pre-gap
        # trajectory remains rejected.
        goal_five = self.make_goal(epoch_one, 5, 62, 1005)
        self.publish_goal(goal_five)
        self.wait_for_goal_authority(goal_five, "fifth generation")
        command_sequence = 1
        active = self.make_command(goal_five, 8002, command_sequence, 1)
        self.publish_command(active)
        self.wait_for_motion(label="goal timeout setup")
        timeout_started = time.monotonic()
        while time.monotonic() - timeout_started < 0.75:
            command_sequence += 1
            active = self.make_command(
                goal_five, 8002, command_sequence, 1)
            self.publish_command(active)
            self.publish_goal(goal_five)
            rospy.sleep(0.04)
        self.require_zero_after(timeout_started, "goal wall timeout")
        self.wait_status(
            PlannerStatus.STATE_STALE,
            ("goal_receipt_stale", "goal_source_stamp_stale"),
            "goal timeout")

        recovered_goal = self.make_goal(epoch_one, 5, 63, 1005)
        self.publish_goal(recovered_goal)
        self.wait_for_goal_authority(recovered_goal, "goal lease recovery")
        old_binding = self.make_command(
            recovered_goal, 8002, command_sequence + 1, 2,
            bound_goal_sequence=62)
        old_binding_at = time.monotonic()
        self.publish_command(old_binding)
        self.require_zero_after(old_binding_at, "pre-gap trajectory binding")
        fresh_binding = self.make_command(
            recovered_goal, 8002, command_sequence + 2, 2,
            bound_goal_sequence=63)
        self.publish_command(fresh_binding)
        self.wait_for_motion(label="post-gap trajectory binding")

        invalid_goal = self.make_goal(
            epoch_one, 6, 64, 1006, valid=False, detail="target_lost")
        invalid_at = time.monotonic()
        self.publish_goal(invalid_goal)
        self.require_zero_after(invalid_at, "explicit goal revoke")
        status = self.wait_status(
            PlannerStatus.STATE_STOPPED, ("goal_invalid", "target_lost"),
            "explicit goal revoke")
        self.assertTrue(status.goal_fresh)
        self.assertFalse(status.authority_ready)

        # A manager restart resets revision/sequence ordering. Any later replay
        # from the retired epoch latches until another new manager epoch.
        epoch_two = 20202
        goal_epoch_two = self.make_goal(epoch_two, 1, 1, 2001)
        self.publish_goal(goal_epoch_two)
        self.wait_for_goal_authority(goal_epoch_two, "second manager epoch")
        epoch_two_command = self.make_command(goal_epoch_two, 9001, 1, 1)
        self.publish_command(epoch_two_command)
        self.wait_for_motion(label="new manager epoch")
        retired_replay = self.make_goal(epoch_one, 7, 65, 1007)
        replay_at = time.monotonic()
        self.publish_goal(retired_replay)
        self.require_zero_after(replay_at, "retired manager epoch replay")
        self.wait_status(
            PlannerStatus.STATE_REJECTED,
            ("retired_manager_epoch_replay",),
            "retired manager epoch replay")

        # A new epoch clears that latch; a same-sequence payload conflict is
        # independently latched until another epoch transition.
        epoch_three = 30303
        goal_epoch_three = self.make_goal(epoch_three, 1, 1, 3001)
        self.publish_goal(goal_epoch_three)
        self.wait_for_goal_authority(goal_epoch_three, "third manager epoch")
        epoch_three_command = self.make_command(goal_epoch_three, 9002, 1, 1)
        self.publish_command(epoch_three_command)
        self.wait_for_motion(label="retired epoch recovery")
        conflict = copy.deepcopy(goal_epoch_three)
        conflict.detail = "same_sequence_conflict"
        conflict_at = time.monotonic()
        self.publish_goal(conflict)
        self.require_zero_after(conflict_at, "goal sequence conflict")
        self.wait_status(
            PlannerStatus.STATE_REJECTED, ("goal_sequence_conflict",),
            "goal sequence conflict")
        higher_same_epoch = self.make_goal(epoch_three, 1, 2, 3001)
        self.publish_goal(higher_same_epoch)
        blocked = self.make_command(higher_same_epoch, 9002, 2, 1)
        blocked_at = time.monotonic()
        self.publish_command(blocked)
        self.require_zero_after(blocked_at, "latched goal order fault")

        epoch_four = 40404
        goal_epoch_four = self.make_goal(epoch_four, 1, 1, 4001)
        self.publish_goal(goal_epoch_four)
        self.wait_for_goal_authority(goal_epoch_four, "fourth manager epoch")
        final_command = self.make_command(goal_epoch_four, 9003, 1, 1)
        self.publish_command(final_command)
        self.wait_for_motion(label="goal fault recovery by new epoch")


if __name__ == "__main__":
    rospy.init_node("planner_router_goal_bound_test")
    rostest.rosrun(
        "hand_up_follow", "planner_router_goal_bound",
        PlannerRouterGoalBoundTest)
