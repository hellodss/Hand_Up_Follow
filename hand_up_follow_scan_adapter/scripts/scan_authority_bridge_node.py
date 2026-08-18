#!/usr/bin/env python3
"""Ordered PlannerGoal -> patched SCAN authority bridge.

This node never publishes velocity.  It establishes an explicit cancel/apply
handshake with the audited SCAN patch and keeps the accepted envelope alive by
replaying the exact same sequence.  A changed goal is never attached to an old
trajectory: the bridge waits for a cancel acknowledgement before dispatching
the replacement authority.
"""

import copy
import math
import secrets
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from hand_up_follow.msg import PlannerGoal
from hand_up_follow_scan_adapter.msg import ScanGoal, ScanPlannerStatus


MAX_RATE_HZ = 100.0
MAX_TIMEOUT = 1.0
MAX_FUTURE_TOLERANCE = 0.5
MAX_REVOKE_LATENCY = 0.25
MAX_RETIRED_EPOCHS = 64


def finite(values):
    return all(math.isfinite(float(value)) for value in values)


def number_key(value):
    value = float(value)
    if math.isnan(value):
        return ("nan",)
    if math.isinf(value):
        return ("inf", 1 if value > 0.0 else -1)
    return ("finite", value)


def header_key(header, include_seq=True):
    base = (int(header.stamp.secs), int(header.stamp.nsecs), header.frame_id)
    return ((int(header.seq),) + base) if include_seq else base


def pose_key(pose):
    return tuple(number_key(value) for value in (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y,
        pose.orientation.z, pose.orientation.w))


def goal_fingerprint(message):
    return (
        header_key(message.header, include_seq=False),
        header_key(message.selection_header), header_key(message.target_header),
        int(message.manager_epoch), int(message.revision), int(message.sequence),
        int(message.goal_generation), int(message.state), bool(message.valid),
        message.policy, int(message.mode), int(message.target_state),
        int(message.target_source), int(message.target_track_id),
        int(message.task_id), int(message.task_revision),
        pose_key(message.target_pose), pose_key(message.goal_pose),
        number_key(message.standoff_distance), number_key(message.target_distance),
        number_key(message.target_confidence), number_key(message.position_variance),
        bool(message.goal_reached), message.detail)


def semantic_key(message):
    return (
        bool(message.valid), int(message.state), message.policy,
        int(message.mode), int(message.target_state), int(message.target_source),
        int(message.target_track_id), int(message.task_id),
        int(message.task_revision))


def quaternion_valid(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not finite(values):
        return False
    # ``value ** 2`` raises OverflowError for a finite float64 near DBL_MAX.
    # hypot is scaled internally and lets the validator reject the resulting
    # infinite norm without killing the bridge worker thread.
    norm = math.hypot(*(float(value) for value in values))
    return 0.99 <= norm <= 1.01


def yaw_from_pose(pose):
    q = pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_distance(left, right):
    return abs(math.atan2(math.sin(left - right), math.cos(left - right)))


class ScanAuthorityBridge:
    def __init__(self):
        self.planning_frame = str(rospy.get_param(
            "~planning_frame", "odom")).strip()
        self.goal_timeout = float(rospy.get_param("~goal_timeout", 0.5))
        self.status_timeout = float(rospy.get_param("~status_timeout", 0.3))
        self.future_tolerance = float(rospy.get_param(
            "~future_stamp_tolerance", 0.1))
        self.publish_rate = float(rospy.get_param("~publish_rate", 20.0))
        self.retry_interval = float(rospy.get_param("~retry_interval", 0.15))
        self.position_threshold = float(rospy.get_param(
            "~goal_position_threshold", 0.20))
        self.yaw_threshold = float(rospy.get_param(
            "~goal_yaw_threshold", 0.30))
        self.max_dispatch_interval = float(rospy.get_param(
            "~max_dispatch_interval", 1.0))
        self.max_goal_distance = float(rospy.get_param(
            "~max_goal_distance", 20.0))
        self.max_coordinate_abs = float(rospy.get_param(
            "~max_coordinate_abs", 1.0e6))
        self.max_revoke_latency = float(rospy.get_param(
            "~max_revoke_latency", 0.25))
        self._validate_configuration()

        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.shutdown_requested = False
        self.adapter_epoch = secrets.randbits(64) or 1
        self.output_sequence = 0

        self.manager_epoch = None
        self.retired_manager_epochs = []
        self.last_goal_sequence = 0
        self.last_goal_fingerprint = None
        self.current_goal_revision = None
        self.current_goal_generation = None
        self.current_semantic_key = None
        self.goal_fault = ""
        self.desired_goal = None
        self.desired_received_mono = None

        self.planner_epoch = None
        self.retired_planner_epochs = []
        self.last_status_sequence = 0
        self.last_status_fingerprint = None
        self.status = None
        self.status_received_mono = None

        self.pending = None
        self.pending_kind = ""
        self.pending_last_publish_mono = None
        self.current_apply = None
        self.current_applied_goal = None
        self.current_applied_mono = None
        self.detail = "startup_cancel_all"

        self.command_publisher = rospy.Publisher(
            "follow/scan/authority_goal", ScanGoal, queue_size=1)
        self.diagnostics_publisher = rospy.Publisher(
            "follow/scan/authority_bridge/diagnostics", DiagnosticArray,
            queue_size=1, latch=True)
        self.goal_subscriber = rospy.Subscriber(
            "follow/planner/goal", PlannerGoal, self.on_goal, queue_size=1)
        self.status_subscriber = rospy.Subscriber(
            "follow/scan/planning/authority_status", ScanPlannerStatus,
            self.on_status, queue_size=1)

        rospy.on_shutdown(self.shutdown)
        with self.lock:
            self._start_cancel_all_locked("startup_cancel_all")
        self.worker = threading.Thread(
            target=self.run_worker, name="scan_authority_bridge_wall_worker",
            daemon=True)
        self.worker.start()

    def _validate_configuration(self):
        if self.planning_frame != "odom":
            raise rospy.ROSInitException("planning_frame must be odom")
        positive = {
            "goal_timeout": self.goal_timeout,
            "status_timeout": self.status_timeout,
            "publish_rate": self.publish_rate,
            "retry_interval": self.retry_interval,
            "max_dispatch_interval": self.max_dispatch_interval,
            "max_goal_distance": self.max_goal_distance,
            "max_coordinate_abs": self.max_coordinate_abs,
            "max_revoke_latency": self.max_revoke_latency,
        }
        nonnegative = {
            "future_stamp_tolerance": self.future_tolerance,
            "goal_position_threshold": self.position_threshold,
            "goal_yaw_threshold": self.yaw_threshold,
        }
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSInitException("%s must be finite and > 0" % name)
        for name, value in nonnegative.items():
            if not math.isfinite(value) or value < 0.0:
                raise rospy.ROSInitException("%s must be finite and >= 0" % name)
        if self.goal_timeout > MAX_TIMEOUT or self.status_timeout > MAX_TIMEOUT:
            raise rospy.ROSInitException("timeout exceeds safety limit")
        if self.future_tolerance > MAX_FUTURE_TOLERANCE:
            raise rospy.ROSInitException("future tolerance exceeds safety limit")
        if self.publish_rate > MAX_RATE_HZ:
            raise rospy.ROSInitException("publish_rate exceeds engineering limit")
        if self.yaw_threshold > math.pi:
            raise rospy.ROSInitException("goal_yaw_threshold exceeds pi")
        if (self.max_goal_distance > 100.0
                or self.max_coordinate_abs > 1.0e6
                or self.max_goal_distance > self.max_coordinate_abs):
            raise rospy.ROSInitException("goal numeric bound exceeds safety limit")
        if (self.max_revoke_latency > MAX_REVOKE_LATENCY
                or 1.0 / self.publish_rate > self.max_revoke_latency):
            raise rospy.ROSInitException("revoke latency budget is not met")
        worker_period = 1.0 / self.publish_rate
        if (self.goal_timeout + worker_period > self.max_revoke_latency
                or self.status_timeout + worker_period
                > self.max_revoke_latency):
            raise rospy.ROSInitException(
                "authority lease plus worker period exceeds revoke "
                "latency budget")

    @staticmethod
    def _basic_goal_reason(message):
        if int(message.manager_epoch) == 0:
            return "manager_epoch_zero"
        if int(message.revision) == 0:
            return "goal_revision_zero"
        if int(message.sequence) == 0:
            return "goal_sequence_zero"
        if int(message.goal_generation) == 0:
            return "goal_generation_zero"
        if message.state not in (PlannerGoal.STATE_INVALID, PlannerGoal.STATE_ACTIVE):
            return "goal_state_unknown"
        if bool(message.valid) != (message.state == PlannerGoal.STATE_ACTIVE):
            return "goal_state_valid_mismatch"
        return ""

    def _motion_goal_reason(self, message, now_ros, received_mono):
        if received_mono is None or time.monotonic() - received_mono > self.goal_timeout:
            return "goal_receipt_stale"
        if not message.valid:
            return "goal_invalid"
        if message.goal_reached:
            return "goal_reached"
        if message.mode not in (PlannerGoal.MODE_FOLLOW, PlannerGoal.MODE_APPROACH):
            return "goal_mode_inactive"
        if message.target_state != PlannerGoal.TARGET_TRACKED:
            return "goal_target_not_tracked"
        if message.header.frame_id != self.planning_frame:
            return "goal_frame_mismatch"
        if message.header.stamp == rospy.Time():
            return "goal_stamp_zero"
        age = (now_ros - message.header.stamp).to_sec()
        if age < -self.future_tolerance:
            return "goal_future_stamp"
        if age > self.goal_timeout:
            return "goal_stamp_stale"
        pose = message.goal_pose
        if not finite((pose.position.x, pose.position.y, pose.position.z)):
            return "goal_position_nonfinite"
        if any(abs(float(value)) > self.max_coordinate_abs for value in (
                pose.position.x, pose.position.y, pose.position.z)):
            return "goal_coordinate_limit"
        if (not math.isfinite(float(message.target_distance))
                or float(message.target_distance) > self.max_goal_distance):
            return "goal_distance_limit"
        if not quaternion_valid(pose.orientation):
            return "goal_orientation_invalid"
        return ""

    @staticmethod
    def _status_fingerprint(message):
        return (
            header_key(message.header, include_seq=False),
            int(message.planner_epoch), int(message.sequence),
            int(message.adapter_epoch), int(message.scan_goal_sequence),
            int(message.manager_epoch), int(message.goal_revision),
            int(message.bound_goal_sequence), int(message.goal_generation),
            int(message.trajectory_sequence), int(message.native_trajectory_id),
            int(message.state), bool(message.valid), bool(message.goal_active),
            bool(message.trajectory_active), bool(message.odom_fresh),
            bool(message.sensor_fresh), message.detail)

    def on_goal(self, message):
        now_mono = time.monotonic()
        fingerprint = goal_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            epoch = int(message.manager_epoch)
            sequence = int(message.sequence)
            if self.manager_epoch is None or epoch != self.manager_epoch:
                if epoch in self.retired_manager_epochs or epoch == 0:
                    self.goal_fault = "manager_epoch_replay"
                    self.desired_goal = None
                    return
                if self.manager_epoch:
                    if len(self.retired_manager_epochs) >= MAX_RETIRED_EPOCHS:
                        self.goal_fault = "manager_epoch_retirement_overflow"
                        self.desired_goal = None
                        self._ensure_cancel_locked(self.goal_fault)
                        return
                    self.retired_manager_epochs.append(self.manager_epoch)
                self.manager_epoch = epoch
                self.last_goal_sequence = 0
                self.last_goal_fingerprint = None
                self.current_goal_revision = None
                self.current_goal_generation = None
                self.current_semantic_key = None
                self.goal_fault = ""
                self.desired_goal = None
                self._ensure_cancel_locked("manager_epoch_changed")
            if sequence < self.last_goal_sequence:
                self.goal_fault = "goal_sequence_rollback"
                self.desired_goal = None
                self._ensure_cancel_locked(self.goal_fault)
                return
            if sequence == self.last_goal_sequence:
                if fingerprint != self.last_goal_fingerprint:
                    self.goal_fault = "goal_sequence_conflict"
                    self.desired_goal = None
                    self._ensure_cancel_locked(self.goal_fault)
                return

            self.last_goal_sequence = sequence
            self.last_goal_fingerprint = fingerprint
            basic_reason = self._basic_goal_reason(message)
            if basic_reason:
                self.goal_fault = basic_reason
                self.desired_goal = None
                self._ensure_cancel_locked(basic_reason)
                return

            new_semantic = semantic_key(message)
            if self.current_goal_generation is not None:
                if int(message.goal_generation) == self.current_goal_generation:
                    if (int(message.revision) != self.current_goal_revision
                            or new_semantic != self.current_semantic_key):
                        self.goal_fault = "authority_changed_without_generation"
                        self.desired_goal = None
                        self._ensure_cancel_locked(self.goal_fault)
                        return
                elif int(message.revision) <= self.current_goal_revision:
                    self.goal_fault = "goal_revision_not_increasing"
                    self.desired_goal = None
                    self._ensure_cancel_locked(self.goal_fault)
                    return
            self.current_goal_revision = int(message.revision)
            self.current_goal_generation = int(message.goal_generation)
            self.current_semantic_key = new_semantic
            self.goal_fault = ""
            self.desired_goal = copy.deepcopy(message)
            self.desired_received_mono = now_mono
            if not message.valid:
                self._ensure_cancel_locked("goal_invalid")
            elif (self.current_applied_goal is not None
                  and (int(message.manager_epoch), int(message.revision),
                       int(message.goal_generation)) != (
                          int(self.current_applied_goal.manager_epoch),
                          int(self.current_applied_goal.revision),
                          int(self.current_applied_goal.goal_generation))):
                self._ensure_cancel_locked("goal_authority_changed")

    def on_status(self, message):
        now_mono = time.monotonic()
        now_ros = rospy.Time.now()
        fingerprint = self._status_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            planner_epoch = int(message.planner_epoch)
            sequence = int(message.sequence)
            if planner_epoch == 0 or sequence == 0:
                self.status = None
                self.status_received_mono = None
                self.detail = "planner_status_authority_zero"
                self._ensure_cancel_locked(self.detail)
                return
            if self.planner_epoch is None or planner_epoch != self.planner_epoch:
                if planner_epoch in self.retired_planner_epochs:
                    return
                if self.planner_epoch:
                    if len(self.retired_planner_epochs) >= MAX_RETIRED_EPOCHS:
                        self.status = None
                        self.status_received_mono = None
                        self.detail = "planner_epoch_retirement_overflow"
                        self._ensure_cancel_locked(self.detail)
                        return
                    self.retired_planner_epochs.append(self.planner_epoch)
                self.planner_epoch = planner_epoch
                self.last_status_sequence = 0
                self.last_status_fingerprint = None
                self.status = None
                self._start_cancel_all_locked("planner_epoch_changed")
            if sequence < self.last_status_sequence:
                self.status = None
                self.detail = "planner_status_sequence_rollback"
                self._ensure_cancel_locked(self.detail)
                return
            if sequence == self.last_status_sequence:
                if fingerprint != self.last_status_fingerprint:
                    self.status = None
                    self.detail = "planner_status_sequence_conflict"
                    self._ensure_cancel_locked(self.detail)
                return
            self.last_status_sequence = sequence
            self.last_status_fingerprint = fingerprint
            age = (now_ros - message.header.stamp).to_sec()
            if (message.header.frame_id != self.planning_frame
                    or message.header.stamp == rospy.Time(0)
                    or not math.isfinite(age)
                    or age < -self.future_tolerance
                    or age > self.status_timeout):
                self.status = None
                self.status_received_mono = None
                self.detail = "planner_status_envelope_invalid"
                self._ensure_cancel_locked(self.detail)
                return
            self.status = copy.deepcopy(message)
            self.status_received_mono = now_mono

            if (self.pending is not None
                    and int(message.adapter_epoch) == self.adapter_epoch
                    and int(message.scan_goal_sequence) == int(self.pending.sequence)):
                if (self.pending_kind in ("cancel", "cancel_all")
                        and message.valid
                        and message.state == ScanPlannerStatus.STATE_STOPPED
                        and not message.goal_active
                        and not message.trajectory_active
                        and int(message.manager_epoch) == 0
                        and int(message.goal_revision) == 0
                        and int(message.bound_goal_sequence) == 0
                        and int(message.goal_generation) == 0
                        and int(message.trajectory_sequence) == 0
                        and int(message.native_trajectory_id) == -1):
                    self.pending = None
                    self.pending_kind = ""
                    self.current_apply = None
                    self.current_applied_goal = None
                    self.detail = "cancel_acknowledged"
                elif (self.pending_kind == "apply"
                      and message.valid and message.goal_active
                      and message.state in (
                          ScanPlannerStatus.STATE_PLANNING,
                          ScanPlannerStatus.STATE_ACTIVE)
                      and int(message.manager_epoch) == int(self.pending.goal.manager_epoch)
                      and int(message.goal_revision) == int(self.pending.goal.revision)
                      and int(message.goal_generation) == int(self.pending.goal.goal_generation)
                      and int(message.bound_goal_sequence) == int(self.pending.goal.sequence)):
                    self.current_apply = copy.deepcopy(self.pending)
                    self.current_applied_goal = copy.deepcopy(self.pending.goal)
                    self.current_applied_mono = now_mono
                    self.pending = None
                    self.pending_kind = ""
                    self.detail = "apply_acknowledged"
                elif (self.pending_kind == "apply"
                      and (not message.valid
                           or message.state in (
                               ScanPlannerStatus.STATE_STOPPED,
                               ScanPlannerStatus.STATE_ERROR))):
                    rejection = message.detail or "apply_rejected"
                    self.pending = None
                    self.pending_kind = ""
                    self._ensure_cancel_locked(
                        "apply_rejected:%s" % rejection)

            if self.pending is None and self.current_apply is not None:
                applied = self.current_apply
                token_matches = (
                    int(message.adapter_epoch) == int(applied.adapter_epoch)
                    and int(message.scan_goal_sequence)
                    == int(applied.sequence)
                    and int(message.manager_epoch)
                    == int(applied.goal.manager_epoch)
                    and int(message.goal_revision)
                    == int(applied.goal.revision)
                    and int(message.bound_goal_sequence)
                    == int(applied.goal.sequence)
                    and int(message.goal_generation)
                    == int(applied.goal.goal_generation))
                if not token_matches:
                    self._ensure_cancel_locked(
                        "planner_status_token_mismatch")
                elif (not message.valid or not message.goal_active
                      or message.state in (
                          ScanPlannerStatus.STATE_STOPPED,
                          ScanPlannerStatus.STATE_ERROR)):
                    self._ensure_cancel_locked(
                        "planner_revoked:%s" % (message.detail or "status"))

    def _new_envelope_locked(self, operation, goal, detail):
        self.output_sequence += 1
        message = ScanGoal()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.planning_frame
        message.adapter_epoch = self.adapter_epoch
        message.sequence = self.output_sequence
        message.operation = operation
        if goal is not None:
            message.goal = copy.deepcopy(goal)
        message.detail = detail
        return message

    def _start_cancel_all_locked(self, detail):
        self.pending = self._new_envelope_locked(
            ScanGoal.OP_CANCEL_ALL, self.desired_goal, detail)
        self.pending_kind = "cancel_all"
        self.pending_last_publish_mono = None
        self.current_apply = None
        self.current_applied_goal = None
        self.detail = detail

    def _ensure_cancel_locked(self, detail):
        if self.pending_kind in ("cancel", "cancel_all"):
            return
        goal = self.current_applied_goal or self.desired_goal
        operation = ScanGoal.OP_CANCEL if goal is not None else ScanGoal.OP_CANCEL_ALL
        self.pending = self._new_envelope_locked(operation, goal, detail)
        self.pending_kind = "cancel" if operation == ScanGoal.OP_CANCEL else "cancel_all"
        self.pending_last_publish_mono = None
        self.current_apply = None
        self.current_applied_goal = None
        self.detail = detail

    def _should_redispatch_locked(self, now_mono):
        if self.desired_goal is None or self.current_applied_goal is None:
            return False
        desired = self.desired_goal.goal_pose
        applied = self.current_applied_goal.goal_pose
        distance = math.hypot(
            desired.position.x - applied.position.x,
            desired.position.y - applied.position.y)
        yaw_delta = angle_distance(yaw_from_pose(desired), yaw_from_pose(applied))
        elapsed = (now_mono - self.current_applied_mono
                   if self.current_applied_mono is not None else float("inf"))
        status = self.status
        apply = self.current_apply
        active_trajectory = (
            apply is not None
            and self._status_fresh_locked(now_mono)
            and status.valid
            and status.goal_active
            and status.trajectory_active
            and status.state == ScanPlannerStatus.STATE_ACTIVE
            and int(status.trajectory_sequence) != 0
            and int(status.native_trajectory_id) >= 0
            and int(status.adapter_epoch) == int(apply.adapter_epoch)
            and int(status.scan_goal_sequence) == int(apply.sequence)
            and int(status.manager_epoch) == int(apply.goal.manager_epoch)
            and int(status.goal_revision) == int(apply.goal.revision)
            and int(status.bound_goal_sequence) == int(apply.goal.sequence)
            and int(status.goal_generation)
            == int(apply.goal.goal_generation))
        return (distance >= self.position_threshold
                or yaw_delta >= self.yaw_threshold
                or (elapsed >= self.max_dispatch_interval
                    and active_trajectory))

    def _status_fresh_locked(self, now_mono):
        return (self.status is not None and self.status_received_mono is not None
                and now_mono - self.status_received_mono <= self.status_timeout)

    def _publish_diagnostics_locked(self, now_ros, now_mono):
        status = DiagnosticStatus()
        status.name = "hand_up_follow_scan_adapter/authority_bridge"
        status.hardware_id = "scan_planner"
        status.level = DiagnosticStatus.OK
        if self.goal_fault or not self._status_fresh_locked(now_mono):
            status.level = DiagnosticStatus.ERROR
        elif self.pending is not None or self.current_apply is None:
            status.level = DiagnosticStatus.WARN
        status.message = self.goal_fault or self.detail
        status.values = [
            KeyValue("motion_authority", "false"),
            KeyValue("adapter_epoch", str(self.adapter_epoch)),
            KeyValue("output_sequence", str(self.output_sequence)),
            KeyValue("pending", self.pending_kind or "none"),
            KeyValue("planner_epoch", str(self.planner_epoch or 0)),
            KeyValue("planner_status_fresh", str(self._status_fresh_locked(now_mono)).lower()),
            KeyValue("goal_fault", self.goal_fault or "none"),
        ]
        array = DiagnosticArray()
        array.header.stamp = now_ros
        array.status = [status]
        self.diagnostics_publisher.publish(array)

    def run_worker(self):
        period = 1.0 / self.publish_rate
        while not self.stop_event.wait(period):
            now_mono = time.monotonic()
            now_ros = rospy.Time.now()
            outgoing = None
            with self.lock:
                if self.shutdown_requested:
                    return
                reason = ""
                if self.goal_fault:
                    reason = self.goal_fault
                elif self.desired_goal is not None:
                    reason = self._motion_goal_reason(
                        self.desired_goal, now_ros, self.desired_received_mono)
                else:
                    reason = "no_goal"
                if (not reason and self.current_apply is not None
                        and not self._status_fresh_locked(now_mono)):
                    reason = "planner_status_stale"

                if reason:
                    if reason in (
                            "goal_receipt_stale", "goal_frame_mismatch",
                            "goal_stamp_zero", "goal_future_stamp",
                            "goal_stamp_stale", "goal_position_nonfinite",
                            "goal_coordinate_limit", "goal_distance_limit",
                            "goal_orientation_invalid"):
                        # Envelope/time faults are consumed faults. They may
                        # not auto-recover merely because ROS time advances;
                        # a strictly newer PlannerGoal sequence is required.
                        self.goal_fault = reason
                    self._ensure_cancel_locked(reason)
                elif self.pending is None and self.current_apply is None:
                    self.pending = self._new_envelope_locked(
                        ScanGoal.OP_APPLY, self.desired_goal, "apply_goal")
                    self.pending_kind = "apply"
                    self.pending_last_publish_mono = None
                    self.detail = "awaiting_apply_ack"
                elif self.pending is None and self._should_redispatch_locked(now_mono):
                    self._ensure_cancel_locked("goal_update_barrier")

                if self.pending is not None:
                    if (self.pending_last_publish_mono is None
                            or now_mono - self.pending_last_publish_mono >= self.retry_interval):
                        outgoing = copy.deepcopy(self.pending)
                        self.pending_last_publish_mono = now_mono
                elif self.current_apply is not None:
                    # Exact same envelope/sequence: this is only a wall-time
                    # lease refresh and never asks SCAN to replan.
                    if (self.pending_last_publish_mono is None
                            or now_mono - self.pending_last_publish_mono >= self.retry_interval):
                        outgoing = copy.deepcopy(self.current_apply)
                        self.pending_last_publish_mono = now_mono
                self._publish_diagnostics_locked(now_ros, now_mono)
                # Keep state transitions and this single publisher ordered.
                # Otherwise a callback could replace APPLY with CANCEL after
                # the snapshot above but before the old APPLY is published.
                if outgoing is not None and not self.shutdown_requested:
                    try:
                        self.command_publisher.publish(outgoing)
                    except rospy.ROSException:
                        if not (self.shutdown_requested or rospy.is_shutdown()):
                            raise

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
            outgoing = self._new_envelope_locked(
                ScanGoal.OP_CANCEL_ALL, self.current_applied_goal,
                "bridge_shutdown")
        if hasattr(self, "worker") and self.worker.is_alive():
            self.worker.join(timeout=1.0)
        try:
            self.command_publisher.publish(outgoing)
        except rospy.ROSException:
            pass


def main():
    rospy.init_node("scan_authority_bridge")
    try:
        ScanAuthorityBridge()
    except rospy.ROSInitException as exc:
        rospy.logfatal("SCAN authority bridge configuration error: %s", exc)
        rospy.signal_shutdown(str(exc))
        return
    rospy.spin()


if __name__ == "__main__":
    main()
