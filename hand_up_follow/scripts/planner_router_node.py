#!/usr/bin/env python3
"""Fail-closed arbitration boundary between planner backends and control."""

import copy
import math
import threading
import time

import rospy

from hand_up_follow.msg import (
    FollowCommand, PlannerCommand, PlannerGoal, PlannerStatus)


UINT32_MAX = 0xFFFFFFFF
UINT64_MAX = 0xFFFFFFFFFFFFFFFF
MAX_RETIRED_AUTHORITIES = 1024
MAX_REVOKE_LATENCY = 0.25
MAX_INPUT_TIMEOUT = 1.0
MAX_FUTURE_TOLERANCE = 0.5
MAX_RATE_HZ = 200.0
MAX_ENGINEERING_LINEAR_SPEED = 2.0
MAX_ENGINEERING_ANGULAR_SPEED = 4.0
VELOCITY_LIMIT_EPSILON = 1.0e-6


def finite(*values):
    return all(math.isfinite(float(value)) for value in values)


def number_fingerprint(value):
    number = float(value)
    if math.isnan(number):
        return ("nan",)
    if math.isinf(number):
        return ("inf", 1 if number > 0.0 else -1)
    return ("finite", number)


def header_fingerprint(header, include_sequence=False):
    value = (int(header.stamp.secs), int(header.stamp.nsecs),
             str(header.frame_id))
    return (int(header.seq),) + value if include_sequence else value


def pose_fingerprint(pose):
    return tuple(number_fingerprint(value) for value in (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y,
        pose.orientation.z, pose.orientation.w))


def goal_fingerprint(message):
    return (
        # rospy owns the serialized sequence of the top-level Header. The
        # explicit PlannerGoal.sequence is the authority ordering field.
        header_fingerprint(message.header),
        header_fingerprint(message.selection_header, include_sequence=True),
        header_fingerprint(message.target_header, include_sequence=True),
        int(message.manager_epoch), int(message.revision),
        int(message.sequence), int(message.goal_generation),
        int(message.state), bool(message.valid), str(message.policy),
        int(message.mode), int(message.target_state),
        int(message.target_source), int(message.target_track_id),
        int(message.task_id), int(message.task_revision),
        pose_fingerprint(message.target_pose),
        pose_fingerprint(message.goal_pose),
        number_fingerprint(message.standoff_distance),
        number_fingerprint(message.target_distance),
        number_fingerprint(message.position_variance),
        number_fingerprint(message.target_confidence),
        bool(message.goal_reached), str(message.detail))


def goal_semantic_key(message):
    return (
        bool(message.valid), int(message.state), str(message.policy),
        int(message.mode), int(message.target_state),
        int(message.target_source), int(message.target_track_id),
        int(message.task_id), int(message.task_revision),
        str(message.target_header.frame_id))


def command_fingerprint(message):
    return (
        header_fingerprint(message.header), str(message.backend),
        int(message.goal_generation), int(message.authority_mode),
        int(message.manager_epoch), int(message.goal_revision),
        int(message.bound_goal_sequence), int(message.backend_epoch),
        int(message.command_sequence), int(message.trajectory_sequence),
        bool(message.valid), int(message.mode), bool(message.has_target),
        int(message.target_state), number_fingerprint(message.vx),
        number_fingerprint(message.vy), number_fingerprint(message.wz),
        number_fingerprint(message.target_cx),
        number_fingerprint(message.target_h), str(message.detail))


class PlannerRouterNode:
    MOTION_MODES = (PlannerCommand.MODE_FOLLOW, PlannerCommand.MODE_APPROACH)
    TARGET_STATES = (
        PlannerCommand.TARGET_NONE,
        PlannerCommand.TARGET_TRACKED,
        PlannerCommand.TARGET_COASTING,
    )
    MODES = (
        PlannerCommand.MODE_IDLE,
        PlannerCommand.MODE_FOLLOW,
        PlannerCommand.MODE_APPROACH,
        PlannerCommand.MODE_HOLD,
        PlannerCommand.MODE_ACTION,
    )

    def __init__(self):
        self.active_backend = str(
            rospy.get_param("~planner_backend", "direct_p")).strip()
        self.shadow_backend = str(
            rospy.get_param("~planner_shadow_backend", "none")).strip()
        self.authority_mode_name = str(rospy.get_param(
            "~planner_authority_mode", "bootstrap")).strip().lower()
        self.authority_mode = (
            PlannerCommand.AUTHORITY_BOOTSTRAP
            if self.authority_mode_name == "bootstrap"
            else PlannerCommand.AUTHORITY_GOAL_BOUND)
        self.expected_generation_bootstrap = int(
            rospy.get_param("~planner_expected_goal_generation", 0))
        self.command_timeout = float(
            rospy.get_param("~planner_command_timeout", 0.5))
        self.goal_timeout = float(
            rospy.get_param("~planner_goal_timeout", 0.5))
        self.future_tolerance = float(
            rospy.get_param("~planner_future_stamp_tolerance", 0.1))
        self.goal_future_tolerance = float(rospy.get_param(
            "~planner_goal_future_stamp_tolerance", 0.1))
        self.command_frame = str(
            rospy.get_param("~planner_command_frame", "base_link")).strip()
        self.goal_frame = str(
            rospy.get_param("~planner_goal_frame", "odom")).strip()
        self.rate_hz = float(rospy.get_param("~planner_rate", 25.0))
        self.status_rate_hz = float(
            rospy.get_param("~planner_status_rate", 10.0))
        self.vy_epsilon = float(
            rospy.get_param("~planner_vy_epsilon", 1e-4))
        self.allow_vy = bool(rospy.get_param("~planner_allow_vy", False))
        self.max_vx = float(rospy.get_param("~planner_max_vx", 0.40))
        self.max_vy = float(rospy.get_param("~planner_max_vy", 0.20))
        self.max_wz = float(rospy.get_param("~planner_max_wz", 0.96))
        self.max_revoke_latency = float(rospy.get_param(
            "~planner_max_revoke_latency", 0.25))
        self._validate_configuration()
        if (rospy.resolve_name("follow/planner/active_command")
                == rospy.resolve_name("follow/command")):
            raise rospy.ROSInitException(
                "planner input and routed command output must be different topics")

        self.command = None
        self.command_received_mono = None
        self.terminal_command_status = None
        self.terminal_command_output = None
        self.last_status_publish_mono = 0.0
        self.shutdown_requested = False
        self.stop_event = threading.Event()
        self.lock = threading.RLock()

        # Dynamic PlannerGoal authority state. Epochs and generations are
        # opaque capabilities; only revision and sequence are ordered.
        self.goal = None
        self.goal_received_mono = None
        self.current_manager_epoch = 0
        self.current_goal_revision = 0
        self.current_goal_generation = 0
        self.current_goal_semantic_key = None
        self.retired_manager_epochs = set()
        self.retired_goal_generations = set()
        self.last_goal_sequence = 0
        self.last_goal_fingerprint = None
        self.goal_order_fault = ""
        self.goal_message_fault = ""
        self.goal_message_fault_state = PlannerStatus.STATE_REJECTED
        self.goal_gap_active = False
        self.goal_authority_ready = False
        self.minimum_bound_goal_sequence = 0
        self.authority_barrier_mono = time.monotonic()

        # Goal-bound command ordering state. A backend process epoch may not
        # change inside one goal generation. A new generation deliberately
        # resets the latch so a restarted backend can recover only after a new
        # authority transition.
        self.current_backend_epoch = 0
        self.last_command_sequence = 0
        self.last_command_fingerprint = None
        self.last_trajectory_sequence = 0
        self.command_order_fault = ""

        self.command_publisher = rospy.Publisher(
            "follow/command", FollowCommand, queue_size=1)
        self.status_publisher = rospy.Publisher(
            "follow/planner/status", PlannerStatus, queue_size=1, latch=True)
        self.command_subscriber = rospy.Subscriber(
            "follow/planner/active_command", PlannerCommand,
            self.on_command, queue_size=1)
        self.goal_subscriber = None
        if self.authority_mode == PlannerCommand.AUTHORITY_GOAL_BOUND:
            self.goal_subscriber = rospy.Subscriber(
                "follow/planner/goal", PlannerGoal,
                self.on_goal, queue_size=1)
        self.worker = threading.Thread(
            target=self.run_wall_timer, name="planner_router_wall_timer",
            daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.worker.start()
        rospy.loginfo(
            "Planner router active_backend=%s authority=%s shadow_backend=%s "
            "command_timeout=%.3fs goal_timeout=%.3fs allow_vy=%s",
            self.active_backend, self.authority_mode_name,
            self.shadow_backend, self.command_timeout,
            self.goal_timeout, self.allow_vy)

    def _validate_configuration(self):
        if not self.active_backend or self.active_backend == "none":
            raise rospy.ROSInitException(
                "planner_backend must name one active backend")
        if self.shadow_backend != "none":
            raise rospy.ROSInitException(
                "planner_shadow_backend must remain none until shadow "
                "arbitration has a separate contract")
        if self.authority_mode_name not in ("bootstrap", "goal_bound"):
            raise rospy.ROSInitException(
                "planner_authority_mode must be bootstrap or goal_bound")
        if (self.active_backend == "direct_p"
                and self.authority_mode_name != "bootstrap"):
            raise rospy.ROSInitException(
                "direct_p requires planner_authority_mode=bootstrap")
        if (self.active_backend != "direct_p"
                and self.authority_mode_name != "goal_bound"):
            raise rospy.ROSInitException(
                "non-direct planner backends require goal_bound authority")
        if self.expected_generation_bootstrap != 0:
            raise rospy.ROSInitException(
                "planner_expected_goal_generation must remain zero; "
                "goal_bound authority is learned from PlannerGoal")
        if not self.command_frame or not self.goal_frame:
            raise rospy.ROSInitException("planner frames must not be empty")
        if self.command_frame == self.goal_frame:
            raise rospy.ROSInitException(
                "planner command frame must differ from fixed goal frame")
        numeric = (
            ("planner_command_timeout", self.command_timeout, False),
            ("planner_goal_timeout", self.goal_timeout, False),
            ("planner_future_stamp_tolerance", self.future_tolerance, True),
            ("planner_goal_future_stamp_tolerance",
             self.goal_future_tolerance, True),
            ("planner_rate", self.rate_hz, False),
            ("planner_status_rate", self.status_rate_hz, False),
            ("planner_vy_epsilon", self.vy_epsilon, True),
            ("planner_max_vx", self.max_vx, False),
            ("planner_max_vy", self.max_vy, False),
            ("planner_max_wz", self.max_wz, False),
            ("planner_max_revoke_latency", self.max_revoke_latency, False),
        )
        for name, value, allow_zero in numeric:
            if (not math.isfinite(value)
                    or value < 0.0
                    or (not allow_zero and value == 0.0)):
                raise rospy.ROSInitException("%s has an invalid value" % name)
        if self.command_timeout > MAX_INPUT_TIMEOUT:
            raise rospy.ROSInitException(
                "planner_command_timeout exceeds safety limit")
        if self.goal_timeout > MAX_INPUT_TIMEOUT:
            raise rospy.ROSInitException(
                "planner_goal_timeout exceeds safety limit")
        if (self.future_tolerance > MAX_FUTURE_TOLERANCE
                or self.goal_future_tolerance > MAX_FUTURE_TOLERANCE):
            raise rospy.ROSInitException(
                "planner future stamp tolerance exceeds safety limit")
        if self.rate_hz > MAX_RATE_HZ or self.status_rate_hz > MAX_RATE_HZ:
            raise rospy.ROSInitException("planner rate exceeds engineering limit")
        if (self.max_vx > MAX_ENGINEERING_LINEAR_SPEED
                or self.max_vy > MAX_ENGINEERING_LINEAR_SPEED
                or self.max_wz > MAX_ENGINEERING_ANGULAR_SPEED):
            raise rospy.ROSInitException(
                "planner velocity limit exceeds engineering limit")
        if self.vy_epsilon > self.max_vy:
            raise rospy.ROSInitException(
                "planner_vy_epsilon exceeds planner_max_vy")
        if (self.max_revoke_latency > MAX_REVOKE_LATENCY
                or 1.0 / self.rate_hz > self.max_revoke_latency):
            raise rospy.ROSInitException(
                "planner rate cannot satisfy revoke latency budget")
        if (self.authority_mode == PlannerCommand.AUTHORITY_GOAL_BOUND
                and (self.command_timeout + 1.0 / self.rate_hz
                     > MAX_REVOKE_LATENCY
                     or self.goal_timeout + 1.0 / self.rate_hz
                     > MAX_REVOKE_LATENCY)):
            raise rospy.ROSInitException(
                "goal-bound input lease plus worker period exceeds "
                "revoke latency budget")

    @staticmethod
    def stopped_command(message=None):
        output = FollowCommand()
        if message is not None:
            output.mode = message.mode
            output.target_state = message.target_state
            output.target_cx = message.target_cx
            output.target_h = message.target_h
        output.has_target = False
        output.vx = 0.0
        output.vy = 0.0
        output.wz = 0.0
        return output

    def _publish_immediate_stop_locked(self, message=None):
        self.command_publisher.publish(self.stopped_command(message))

    def _clear_command_locked(self):
        self.command = None
        self.command_received_mono = None

    def _remember_terminal_stop_locked(self, status, output):
        self.terminal_command_status = copy.deepcopy(status)
        # Retain only the already-sanitized stop envelope.  The original
        # PlannerCommand must never remain cached after it is stopped or
        # rejected because its authorization predicates can change later.
        self.terminal_command_output = self.stopped_command(output)

    def _reset_command_order_locked(self):
        self.current_backend_epoch = 0
        self.last_command_sequence = 0
        self.last_command_fingerprint = None
        self.last_trajectory_sequence = 0
        self.command_order_fault = ""

    def _authority_barrier_locked(self, minimum_sequence,
                                  reset_command_order):
        self._clear_command_locked()
        self.terminal_command_status = None
        self.terminal_command_output = None
        self.authority_barrier_mono = time.monotonic()
        self.minimum_bound_goal_sequence = int(minimum_sequence)
        if reset_command_order:
            self._reset_command_order_locked()
        self._publish_immediate_stop_locked()

    def _enter_goal_gap_locked(self, reason):
        if not self.goal_gap_active:
            self.goal_gap_active = True
            self.minimum_bound_goal_sequence = min(
                UINT64_MAX, self.last_goal_sequence + 1)
            self._authority_barrier_locked(
                self.minimum_bound_goal_sequence,
                reset_command_order=False)
        self.goal_authority_ready = False
        rospy.logwarn_throttle(
            2.0, "Planner goal authority revoked: %s", reason)

    def _recover_goal_gap_locked(self, sequence):
        self.goal_gap_active = False
        self._authority_barrier_locked(
            sequence, reset_command_order=False)

    def _retire_manager_epoch_locked(self, epoch):
        if not epoch:
            return True
        if len(self.retired_manager_epochs) >= MAX_RETIRED_AUTHORITIES:
            self.goal_order_fault = "retired_manager_epoch_capacity"
            return False
        self.retired_manager_epochs.add(epoch)
        return True

    def _retire_goal_generation_locked(self, generation):
        if not generation:
            return True
        if len(self.retired_goal_generations) >= MAX_RETIRED_AUTHORITIES:
            self.goal_order_fault = "retired_goal_generation_capacity"
            return False
        self.retired_goal_generations.add(generation)
        return True

    def _switch_manager_epoch_locked(self, epoch):
        if not self._retire_manager_epoch_locked(self.current_manager_epoch):
            return False
        self.current_manager_epoch = epoch
        self.current_goal_revision = 0
        self.current_goal_generation = 0
        self.current_goal_semantic_key = None
        self.retired_goal_generations.clear()
        self.last_goal_sequence = 0
        self.last_goal_fingerprint = None
        self.goal = None
        self.goal_received_mono = None
        self.goal_order_fault = ""
        self.goal_message_fault = ""
        self.goal_gap_active = False
        self.goal_authority_ready = False
        self._authority_barrier_locked(1, reset_command_order=True)
        return True

    def _latch_goal_order_fault_locked(self, reason):
        self.goal_order_fault = reason
        self._enter_goal_gap_locked(reason)
        self._publish_immediate_stop_locked()

    @staticmethod
    def _goal_basic_reason(message):
        if not 0 < int(message.revision) <= UINT32_MAX:
            return "goal_revision_zero"
        if not 0 < int(message.goal_generation) <= UINT64_MAX:
            return "goal_generation_zero"
        if message.state not in (
                PlannerGoal.STATE_INVALID, PlannerGoal.STATE_ACTIVE):
            return "goal_state_invalid"
        if bool(message.valid) != (message.state == PlannerGoal.STATE_ACTIVE):
            return "goal_state_valid_mismatch"
        return ""

    def _stamp_reason(self, now_ros, header, expected_frame,
                      timeout, future_tolerance, prefix):
        if header.frame_id != expected_frame:
            return prefix + "_frame_mismatch", PlannerStatus.STATE_REJECTED
        if header.stamp == rospy.Time(0):
            return prefix + "_zero_stamp", PlannerStatus.STATE_REJECTED
        age = (now_ros - header.stamp).to_sec()
        if not math.isfinite(age):
            return prefix + "_stamp_nonfinite", PlannerStatus.STATE_REJECTED
        if age < -future_tolerance:
            return prefix + "_future_stamp", PlannerStatus.STATE_REJECTED
        if age > timeout:
            return prefix + "_source_stamp_stale", PlannerStatus.STATE_STALE
        return "", PlannerStatus.STATE_ACTIVE

    @staticmethod
    def _quaternion_valid(quaternion):
        values = (
            quaternion.x, quaternion.y, quaternion.z, quaternion.w)
        if not finite(*values):
            return False
        # hypot stays finite/diagnostic for very large float64 payloads where
        # squaring first could raise OverflowError in the callback thread.
        norm = math.hypot(*(float(value) for value in values))
        return 0.99 <= norm <= 1.01

    def _goal_content_reason(self, now_ros, now_mono):
        if self.goal_order_fault:
            return self.goal_order_fault, PlannerStatus.STATE_REJECTED, False
        if self.goal_message_fault:
            return (self.goal_message_fault,
                    self.goal_message_fault_state, False)
        if self.goal is None or self.goal_received_mono is None:
            return "no_goal", PlannerStatus.STATE_WAITING, False
        receipt_age = now_mono - self.goal_received_mono
        if not math.isfinite(receipt_age) or receipt_age < 0.0:
            return "goal_receipt_invalid", PlannerStatus.STATE_REJECTED, False
        if receipt_age > self.goal_timeout:
            return "goal_receipt_stale", PlannerStatus.STATE_STALE, False

        message = self.goal
        reason, state = self._stamp_reason(
            now_ros, message.header, self.goal_frame,
            self.goal_timeout, self.goal_future_tolerance, "goal")
        if reason:
            return reason, state, False
        # From here the current envelope is fresh even when it deliberately
        # carries an inactive/revoked authority state.
        if not message.valid:
            return ("goal_invalid:%s" % (message.detail or "upstream_invalid"),
                    PlannerStatus.STATE_STOPPED, True)
        if message.mode not in self.MODES:
            return "goal_mode_unknown", PlannerStatus.STATE_REJECTED, True
        if message.mode not in self.MOTION_MODES:
            return "goal_mode_inactive", PlannerStatus.STATE_STOPPED, True
        if message.target_state not in self.TARGET_STATES:
            return "goal_target_state_unknown", PlannerStatus.STATE_REJECTED, True
        if message.target_state != PlannerGoal.TARGET_TRACKED:
            return "goal_target_inactive", PlannerStatus.STATE_STOPPED, True
        if message.target_source not in (
                PlannerGoal.SOURCE_VISUAL_RANGE, PlannerGoal.SOURCE_UWB):
            return "goal_target_source_invalid", PlannerStatus.STATE_REJECTED, True
        if (message.mode, message.target_source) not in (
                (PlannerGoal.MODE_FOLLOW, PlannerGoal.SOURCE_VISUAL_RANGE),
                (PlannerGoal.MODE_FOLLOW, PlannerGoal.SOURCE_UWB),
                (PlannerGoal.MODE_APPROACH,
                 PlannerGoal.SOURCE_VISUAL_RANGE)):
            return "goal_mode_source_invalid", PlannerStatus.STATE_REJECTED, True
        if message.goal_reached:
            return "goal_reached", PlannerStatus.STATE_STOPPED, True
        if not message.policy or int(message.target_track_id) == 0:
            return "goal_target_authority_invalid", PlannerStatus.STATE_REJECTED, True
        if (message.header.stamp != message.target_header.stamp
                or not message.selection_header.frame_id
                or (message.selection_header.frame_id
                    != message.target_header.frame_id)):
            return "goal_source_header_mismatch", PlannerStatus.STATE_REJECTED, True
        reason, state = self._stamp_reason(
            now_ros, message.selection_header,
            message.selection_header.frame_id,
            self.goal_timeout, self.goal_future_tolerance, "goal_selection")
        if reason:
            return reason, state, False
        reason, state = self._stamp_reason(
            now_ros, message.target_header, message.target_header.frame_id,
            self.goal_timeout, self.goal_future_tolerance, "goal_target")
        if reason:
            return reason, state, False
        values = (
            message.target_pose.position.x,
            message.target_pose.position.y,
            message.target_pose.position.z,
            message.goal_pose.position.x,
            message.goal_pose.position.y,
            message.goal_pose.position.z,
            message.standoff_distance,
            message.target_distance,
            message.position_variance,
            message.target_confidence)
        if not finite(*values):
            return "goal_nonfinite", PlannerStatus.STATE_REJECTED, True
        if (not self._quaternion_valid(message.target_pose.orientation)
                or not self._quaternion_valid(message.goal_pose.orientation)):
            return "goal_quaternion_invalid", PlannerStatus.STATE_REJECTED, True
        if (float(message.standoff_distance) < 0.0
                or float(message.target_distance) < 0.0
                or float(message.position_variance) < 0.0
                or not 0.0 <= float(message.target_confidence) <= 1.0):
            return "goal_scalar_invalid", PlannerStatus.STATE_REJECTED, True
        return "", PlannerStatus.STATE_ACTIVE, True

    def _update_goal_liveness_locked(self, now_ros, now_mono):
        reason, state, fresh = self._goal_content_reason(now_ros, now_mono)
        ready = not reason
        if self.goal_authority_ready and not ready:
            self._enter_goal_gap_locked(reason)
        elif (ready and self.goal_gap_active
              and self.goal is not None):
            self._recover_goal_gap_locked(int(self.goal.sequence))
        self.goal_authority_ready = ready
        return reason, state, fresh

    def on_goal(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        epoch = int(message.manager_epoch)
        sequence = int(message.sequence)
        fingerprint = goal_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            if epoch == 0:
                self._latch_goal_order_fault_locked("goal_manager_epoch_zero")
                return
            if sequence == 0:
                self._latch_goal_order_fault_locked("goal_sequence_zero")
                return
            if epoch in self.retired_manager_epochs:
                self._latch_goal_order_fault_locked(
                    "retired_manager_epoch_replay")
                return
            if epoch != self.current_manager_epoch:
                if not self._switch_manager_epoch_locked(epoch):
                    self._publish_immediate_stop_locked()
                    return
            elif self.goal_order_fault:
                self._publish_immediate_stop_locked()
                return

            if sequence < self.last_goal_sequence:
                self._latch_goal_order_fault_locked("goal_sequence_rollback")
                return
            if sequence == self.last_goal_sequence:
                if fingerprint != self.last_goal_fingerprint:
                    self._latch_goal_order_fault_locked(
                        "goal_sequence_conflict")
                # Identical duplicates do not refresh a wall-time lease.
                return
            self.last_goal_sequence = sequence
            self.last_goal_fingerprint = fingerprint

            basic_reason = self._goal_basic_reason(message)
            if basic_reason:
                self.goal_message_fault = basic_reason
                self.goal_message_fault_state = PlannerStatus.STATE_REJECTED
                self._enter_goal_gap_locked(basic_reason)
                self._publish_immediate_stop_locked()
                return

            generation = int(message.goal_generation)
            revision = int(message.revision)
            semantic_key = goal_semantic_key(message)
            if (generation in self.retired_goal_generations
                    and generation != self.current_goal_generation):
                self._latch_goal_order_fault_locked(
                    "retired_goal_generation_replay")
                return
            generation_changed = generation != self.current_goal_generation
            if generation_changed:
                if (self.current_goal_revision
                        and revision <= self.current_goal_revision):
                    self._latch_goal_order_fault_locked(
                        "goal_revision_not_increasing")
                    return
                if not self._retire_goal_generation_locked(
                        self.current_goal_generation):
                    self._enter_goal_gap_locked(self.goal_order_fault)
                    return
                self.current_goal_generation = generation
                self.current_goal_revision = revision
                self.current_goal_semantic_key = semantic_key
                self.goal_gap_active = False
                self.goal_authority_ready = False
                self._authority_barrier_locked(
                    sequence, reset_command_order=True)
            else:
                if revision != self.current_goal_revision:
                    self._latch_goal_order_fault_locked(
                        "goal_revision_changed_without_generation")
                    return
                if semantic_key != self.current_goal_semantic_key:
                    self._latch_goal_order_fault_locked(
                        "goal_semantic_changed_without_generation")
                    return

            self.goal = message
            self.goal_received_mono = now_mono
            self.goal_message_fault = ""
            # A newly accepted, strictly newer authority envelope supersedes
            # any transient command rejection snapshot (for example a command
            # bound to a goal sequence that had not arrived yet).  Keep the
            # active command cache empty, but let status report the new
            # expected sequence and a generic zero/no-command state until the
            # backend publishes a fresh fully authorized command.
            self.terminal_command_status = None
            self.terminal_command_output = None
            reason, _, _ = self._update_goal_liveness_locked(
                now_ros, now_mono)
            if reason:
                self._publish_immediate_stop_locked()

    def _bootstrap_authority_reason(self, message):
        if message.authority_mode != PlannerCommand.AUTHORITY_BOOTSTRAP:
            return "authority_mode_mismatch"
        if int(message.goal_generation) != 0:
            return "goal_generation_mismatch"
        if any(int(value) != 0 for value in (
                message.manager_epoch, message.goal_revision,
                message.bound_goal_sequence,
                message.backend_epoch, message.command_sequence,
                message.trajectory_sequence)):
            return "bootstrap_authority_nonzero"
        return ""

    def _goal_bound_preorder_reason_locked(self, message, now_ros, now_mono):
        if not self.goal_authority_ready or self.goal is None:
            return "goal_authority_not_ready"
        if message.authority_mode != PlannerCommand.AUTHORITY_GOAL_BOUND:
            return "authority_mode_mismatch"
        if message.backend != self.active_backend:
            return "backend_mismatch"
        if message.header.frame_id != self.command_frame:
            return "command_frame_mismatch"
        if message.header.stamp == rospy.Time(0):
            return "zero_source_stamp"
        source_age = (now_ros - message.header.stamp).to_sec()
        if not math.isfinite(source_age):
            return "source_stamp_nonfinite"
        if source_age < -self.future_tolerance:
            return "future_source_stamp"
        if source_age > self.command_timeout:
            return "source_stamp_stale"
        if int(message.manager_epoch) != self.current_manager_epoch:
            return "manager_epoch_mismatch"
        if int(message.goal_revision) != self.current_goal_revision:
            return "goal_revision_mismatch"
        if int(message.goal_generation) != self.current_goal_generation:
            return "goal_generation_mismatch"
        bound_sequence = int(message.bound_goal_sequence)
        if bound_sequence == 0:
            return "bound_goal_sequence_zero"
        if bound_sequence < self.minimum_bound_goal_sequence:
            return "bound_goal_sequence_before_barrier"
        if bound_sequence > self.last_goal_sequence:
            return "bound_goal_sequence_future"
        if int(message.backend_epoch) == 0:
            return "backend_epoch_zero"
        if int(message.command_sequence) == 0:
            return "command_sequence_zero"
        if int(message.trajectory_sequence) == 0:
            return "trajectory_sequence_zero"
        return ""

    def _accept_goal_bound_command_order_locked(self, message):
        if self.command_order_fault:
            return self.command_order_fault, False
        backend_epoch = int(message.backend_epoch)
        sequence = int(message.command_sequence)
        trajectory_sequence = int(message.trajectory_sequence)
        fingerprint = command_fingerprint(message)
        if not self.current_backend_epoch:
            self.current_backend_epoch = backend_epoch
        elif backend_epoch != self.current_backend_epoch:
            self.command_order_fault = "backend_epoch_changed_within_goal"
            return self.command_order_fault, False
        if sequence < self.last_command_sequence:
            self.command_order_fault = "command_sequence_rollback"
            return self.command_order_fault, False
        if sequence == self.last_command_sequence:
            if fingerprint != self.last_command_fingerprint:
                self.command_order_fault = "command_sequence_conflict"
                return self.command_order_fault, False
            return "command_duplicate", True
        if trajectory_sequence < self.last_trajectory_sequence:
            self.command_order_fault = "trajectory_sequence_rollback"
            return self.command_order_fault, False
        self.last_command_sequence = sequence
        self.last_command_fingerprint = fingerprint
        self.last_trajectory_sequence = trajectory_sequence
        return "", False

    def on_command(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            if self.authority_mode == PlannerCommand.AUTHORITY_GOAL_BOUND:
                self._update_goal_liveness_locked(now_ros, now_mono)
                reason = self._goal_bound_preorder_reason_locked(
                    message, now_ros, now_mono)
                if not reason:
                    reason, duplicate = (
                        self._accept_goal_bound_command_order_locked(message))
                    if duplicate:
                        return
                if reason:
                    # A rejected sample revokes a previously accepted command
                    # immediately. It must not remain cached: a future stamp or
                    # bound goal sequence could otherwise become acceptable on
                    # a later timer tick without a new planner publication.
                    # Transient authority mismatch does not poison the current
                    # generation; genuine order faults are latched separately.
                    self._clear_command_locked()
                    output, status = self.evaluate(
                        now_ros, now_mono, message, now_mono)
                    self._remember_terminal_stop_locked(status, output)
                    self.command_publisher.publish(output)
                    self.status_publisher.publish(status)
                    self.last_status_publish_mono = now_mono
                    return
            output, status = self.evaluate(
                now_ros, now_mono, message, now_mono)
            if status.active:
                # Only a payload that is fully authorized at receipt time may
                # enter the timer cache. Rejected future stamps, bindings, and
                # bootstrap envelopes must require a fresh publication rather
                # than becoming valid as external time/state changes.
                self.command = message
                self.command_received_mono = now_mono
                self.terminal_command_status = None
                self.terminal_command_output = None
                return
            self._clear_command_locked()
            self._remember_terminal_stop_locked(status, output)
            self.command_publisher.publish(output)
            self.status_publisher.publish(status)
            self.last_status_publish_mono = now_mono

    def _base_status_locked(self, now_ros, now_mono):
        status = PlannerStatus()
        status.header.stamp = now_ros
        status.header.frame_id = self.command_frame
        status.active_backend = self.active_backend
        status.shadow_backend = self.shadow_backend
        status.authority_mode = self.authority_mode
        status.state = PlannerStatus.STATE_WAITING
        status.command_age = -1.0
        status.source_age = -1.0
        status.goal_age = -1.0
        if self.authority_mode == PlannerCommand.AUTHORITY_BOOTSTRAP:
            status.expected_goal_generation = 0
            status.authority_ready = True
            return status
        status.expected_manager_epoch = self.current_manager_epoch
        status.expected_goal_revision = self.current_goal_revision
        status.expected_goal_sequence = self.last_goal_sequence
        status.expected_goal_generation = self.current_goal_generation
        if self.goal is not None:
            status.goal_age = (now_ros - self.goal.header.stamp).to_sec()
        reason, _, fresh = self._goal_content_reason(now_ros, now_mono)
        status.goal_fresh = fresh
        status.authority_ready = not reason
        return status

    @staticmethod
    def _set_accepted_status(status, message):
        status.accepted_goal_generation = int(message.goal_generation)
        status.accepted_manager_epoch = int(message.manager_epoch)
        status.accepted_goal_revision = int(message.goal_revision)
        status.accepted_goal_sequence = int(message.bound_goal_sequence)
        status.accepted_backend_epoch = int(message.backend_epoch)
        status.accepted_command_sequence = int(message.command_sequence)
        status.accepted_trajectory_sequence = int(
            message.trajectory_sequence)

    def evaluate(self, now_ros, now_mono, message, received_mono):
        status = self._base_status_locked(now_ros, now_mono)

        if self.authority_mode == PlannerCommand.AUTHORITY_GOAL_BOUND:
            goal_reason, goal_state, goal_fresh = (
                self._update_goal_liveness_locked(now_ros, now_mono))
            status.goal_fresh = goal_fresh
            status.authority_ready = not goal_reason
            if goal_reason:
                status.state = goal_state
                status.detail = goal_reason
                return self.stopped_command(message), status
            if self.command_order_fault:
                status.state = PlannerStatus.STATE_REJECTED
                status.detail = self.command_order_fault
                return self.stopped_command(message), status

        if message is None or received_mono is None:
            status.detail = "no_command"
            return self.stopped_command(), status

        status.selected_backend = message.backend
        status.command_age = max(0.0, now_mono - received_mono)
        if status.command_age > self.command_timeout:
            status.state = PlannerStatus.STATE_STALE
            status.detail = "command_stale"
            return self.stopped_command(message), status

        if message.header.stamp == rospy.Time(0):
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "zero_source_stamp"
            return self.stopped_command(message), status
        status.source_age = (now_ros - message.header.stamp).to_sec()
        if not math.isfinite(status.source_age):
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "source_stamp_nonfinite"
            return self.stopped_command(message), status
        if status.source_age < -self.future_tolerance:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "future_source_stamp"
            return self.stopped_command(message), status
        if status.source_age > self.command_timeout:
            status.state = PlannerStatus.STATE_STALE
            status.detail = "source_stamp_stale"
            return self.stopped_command(message), status
        status.command_fresh = True

        if message.header.frame_id != self.command_frame:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "command_frame_mismatch"
            return self.stopped_command(message), status
        if message.backend != self.active_backend:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "backend_mismatch"
            return self.stopped_command(message), status
        if self.authority_mode == PlannerCommand.AUTHORITY_BOOTSTRAP:
            reason = self._bootstrap_authority_reason(message)
            if reason:
                status.state = PlannerStatus.STATE_REJECTED
                status.detail = reason
                return self.stopped_command(message), status
            # Preserve the original status contract for direct_p.
            status.accepted_goal_generation = 0
        else:
            reason = self._goal_bound_preorder_reason_locked(
                message, now_ros, now_mono)
            if reason:
                status.state = PlannerStatus.STATE_REJECTED
                status.detail = reason
                return self.stopped_command(message), status
            self._set_accepted_status(status, message)
        if message.mode not in self.MODES:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "invalid_mode"
            return self.stopped_command(message), status
        if message.target_state not in self.TARGET_STATES:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "invalid_target_state"
            return self.stopped_command(message), status
        velocities = (float(message.vx), float(message.vy), float(message.wz))
        if not finite(*velocities):
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "nonfinite_velocity"
            return self.stopped_command(message), status
        if self.authority_mode == PlannerCommand.AUTHORITY_GOAL_BOUND:
            velocity_limits = (
                ("vx", abs(float(message.vx)), self.max_vx),
                ("vy", abs(float(message.vy)), self.max_vy),
                ("wz", abs(float(message.wz)), self.max_wz),
            )
            for axis, magnitude, limit in velocity_limits:
                # PlannerCommand velocities are float32 while ROS parameters
                # are doubles; retain an inclusive boundary across that
                # representation change without weakening the limit materially.
                if magnitude > limit + VELOCITY_LIMIT_EPSILON:
                    status.state = PlannerStatus.STATE_REJECTED
                    status.detail = "velocity_limit_%s" % axis
                    return self.stopped_command(message), status
        if not self.allow_vy and abs(float(message.vy)) > self.vy_epsilon:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "unsupported_vy"
            return self.stopped_command(message), status
        if not message.valid:
            status.state = PlannerStatus.STATE_STOPPED
            status.detail = message.detail or "planner_invalid"
            return self.stopped_command(message), status
        if message.mode not in self.MOTION_MODES:
            status.state = PlannerStatus.STATE_STOPPED
            status.detail = message.detail or "mode_stop"
            return self.stopped_command(message), status
        if not message.has_target or message.target_state == PlannerCommand.TARGET_NONE:
            status.state = PlannerStatus.STATE_STOPPED
            status.detail = "no_target"
            return self.stopped_command(message), status

        status.command_valid = True
        output = FollowCommand()
        output.mode = message.mode
        output.has_target = True
        output.target_state = message.target_state
        output.vx = message.vx
        output.vy = message.vy
        output.wz = message.wz
        output.target_cx = message.target_cx
        output.target_h = message.target_h
        status.state = PlannerStatus.STATE_ACTIVE
        status.active = True
        status.detail = message.detail or "active"
        return output, status

    def on_timer(self, _event):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            message = self.command
            received_mono = self.command_received_mono
            output, status = self.evaluate(
                now_ros, now_mono, message, received_mono)
            rejected_cached_command = message is not None and not status.active
            if rejected_cached_command:
                # Cache authorization is a lease, not a reversible predicate.
                # Once a cached command becomes stale/future/otherwise invalid,
                # it cannot reactivate when ROS time or goal state changes; the
                # backend must publish a new fully accepted sample.
                self._clear_command_locked()
                self._remember_terminal_stop_locked(status, output)
            elif (message is None and self.terminal_command_status is not None
                  and self.terminal_command_output is not None
                  and status.detail == "no_command"):
                # Preserve the last rejected/stale input diagnosis while the
                # active cache remains empty, and heartbeat its sanitized stop
                # envelope so behavior metadata is not replaced by a generic
                # IDLE frame. A fresh fully accepted callback or a new
                # authority barrier clears both terminal latches.
                output = copy.deepcopy(self.terminal_command_output)
                status = copy.deepcopy(self.terminal_command_status)
                status.header.stamp = now_ros
            self.command_publisher.publish(output)
            if (rejected_cached_command
                    or now_mono - self.last_status_publish_mono
                    >= 1.0 / self.status_rate_hz):
                self.status_publisher.publish(status)
                self.last_status_publish_mono = now_mono

    def run_wall_timer(self):
        period = 1.0 / self.rate_hz
        next_tick = time.monotonic()
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            self.on_timer(None)
            next_tick += period
            wait_time = max(0.0, next_tick - time.monotonic())
            if self.stop_event.wait(wait_time):
                break
            if wait_time == 0.0:
                next_tick = time.monotonic()

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
        if (self.worker.is_alive()
                and threading.current_thread() is not self.worker):
            self.worker.join(timeout=1.0)
        with self.lock:
            try:
                self.command_publisher.publish(FollowCommand())
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise


def main():
    rospy.init_node("planner_router_node")
    PlannerRouterNode()
    rospy.spin()


if __name__ == "__main__":
    main()
