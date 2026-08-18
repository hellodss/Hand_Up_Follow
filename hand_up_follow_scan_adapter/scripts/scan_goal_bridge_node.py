#!/usr/bin/env python3
"""Fail-closed authority bridge from PlannerGoal to SCAN's native goal."""

import copy
import math
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

from hand_up_follow.msg import PlannerGoal


MAX_COORDINATE_ABS = 1.0e9
MAX_DISTANCE = 1.0e6
MAX_RATE_HZ = 200.0
MAX_TIMEOUT = 1.0
MAX_FUTURE_TOLERANCE = 0.5
MAX_REVOKE_LATENCY = 0.25
MAX_RETIRED_GENERATIONS = 64


def finite(values):
    return all(math.isfinite(float(value)) for value in values)


def number_fingerprint(value):
    number = float(value)
    if math.isnan(number):
        return ("nan",)
    if math.isinf(number):
        return ("inf", 1 if number > 0.0 else -1)
    return ("finite", number)


def quaternion_norm_sq(quaternion):
    return sum(float(value) * float(value) for value in (
        quaternion.x, quaternion.y, quaternion.z, quaternion.w))


def quaternion_is_valid(quaternion):
    if not finite((quaternion.x, quaternion.y,
                   quaternion.z, quaternion.w)):
        return False
    norm = math.sqrt(quaternion_norm_sq(quaternion))
    return 0.99 <= norm <= 1.01


def normalized_pose(source):
    pose = copy.deepcopy(source)
    norm = math.sqrt(quaternion_norm_sq(pose.orientation))
    pose.orientation.x /= norm
    pose.orientation.y /= norm
    pose.orientation.z /= norm
    pose.orientation.w /= norm
    return pose


def pose_yaw(pose):
    quaternion = pose.orientation
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z
               + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y
                     + quaternion.z * quaternion.z))


def angle_distance(left, right):
    return abs(math.atan2(math.sin(left - right), math.cos(left - right)))


class ScanGoalBridge:
    MOTION_MODES = (PlannerGoal.MODE_FOLLOW, PlannerGoal.MODE_APPROACH)
    TARGET_STATES = (PlannerGoal.TARGET_TRACKED,)
    TARGET_SOURCES = (PlannerGoal.SOURCE_VISUAL_RANGE, PlannerGoal.SOURCE_UWB)

    def __init__(self):
        self.planning_frame = str(rospy.get_param(
            "~planning_frame", "odom")).strip()
        self.goal_timeout = float(rospy.get_param("~goal_timeout", 0.5))
        self.future_tolerance = float(rospy.get_param(
            "~future_stamp_tolerance", 0.1))
        self.publish_rate = float(rospy.get_param("~publish_rate", 10.0))
        self.min_publish_interval = float(rospy.get_param(
            "~min_publish_interval", 0.25))
        self.goal_position_threshold = float(rospy.get_param(
            "~goal_position_threshold", 0.25))
        self.goal_yaw_threshold = float(rospy.get_param(
            "~goal_yaw_threshold", 0.35))
        self.max_republish_interval = float(rospy.get_param(
            "~max_republish_interval", 1.0))
        self.max_revoke_latency = float(rospy.get_param(
            "~max_revoke_latency", 0.25))
        self._validate_configuration()

        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.shutdown_requested = False

        self.current_epoch = None
        self.retired_epochs = set()
        self.current_generation = None
        self.current_revision = None
        self.current_semantic_key = None
        self.retired_generations = set()
        self.last_sequence = 0
        self.last_fingerprint = None

        self.current_goal = None
        self.current_received_mono = None
        self.fault_latched = ""
        self.active = False
        self.last_detail = "no_goal"
        self.last_native_goal = None
        self.last_native_authority = None
        self.last_native_publish_mono = None

        self.native_goal_publisher = rospy.Publisher(
            "follow/scan/native/goal", PoseStamped, queue_size=1)
        self.active_publisher = rospy.Publisher(
            "follow/scan/goal_active", Bool, queue_size=1, latch=True)
        self.diagnostics_publisher = rospy.Publisher(
            "follow/scan/goal_bridge/diagnostics", DiagnosticArray,
            queue_size=1, latch=True)
        self.goal_subscriber = rospy.Subscriber(
            "follow/planner/goal", PlannerGoal, self.on_goal, queue_size=1)

        self.worker = threading.Thread(
            target=self.run_worker,
            name="scan_goal_bridge_wall_worker",
            daemon=True)
        rospy.on_shutdown(self.shutdown)
        with self.lock:
            self._publish_active_locked(False)
            self._publish_diagnostics_locked(
                DiagnosticStatus.WARN, self.last_detail,
                rospy.Time.now(), time.monotonic())
        self.worker.start()
        rospy.loginfo(
            "SCAN goal bridge frame=%s timeout=%.3fs rate=%.1fHz",
            self.planning_frame, self.goal_timeout, self.publish_rate)

    def _validate_configuration(self):
        if self.planning_frame != "odom":
            raise rospy.ROSInitException(
                "scan goal bridge planning_frame must be odom")
        positive = (
            ("goal_timeout", self.goal_timeout),
            ("publish_rate", self.publish_rate),
            ("max_republish_interval", self.max_republish_interval),
            ("max_revoke_latency", self.max_revoke_latency),
        )
        nonnegative = (
            ("future_stamp_tolerance", self.future_tolerance),
            ("min_publish_interval", self.min_publish_interval),
            ("goal_position_threshold", self.goal_position_threshold),
            ("goal_yaw_threshold", self.goal_yaw_threshold),
        )
        for name, value in positive:
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSInitException(
                    "%s must be finite and > 0" % name)
        for name, value in nonnegative:
            if not math.isfinite(value) or value < 0.0:
                raise rospy.ROSInitException(
                    "%s must be finite and >= 0" % name)
        if self.goal_timeout > MAX_TIMEOUT:
            raise rospy.ROSInitException("goal_timeout exceeds safety limit")
        if self.future_tolerance > MAX_FUTURE_TOLERANCE:
            raise rospy.ROSInitException(
                "future_stamp_tolerance exceeds safety limit")
        if self.publish_rate > MAX_RATE_HZ:
            raise rospy.ROSInitException("publish_rate exceeds engineering limit")
        if self.goal_yaw_threshold > math.pi:
            raise rospy.ROSInitException("goal_yaw_threshold exceeds pi radians")
        if self.max_republish_interval < self.min_publish_interval:
            raise rospy.ROSInitException(
                "max_republish_interval must not be below min_publish_interval")
        if (self.max_revoke_latency > MAX_REVOKE_LATENCY
                or 1.0 / self.publish_rate > self.max_revoke_latency):
            raise rospy.ROSInitException(
                "publish_rate exceeds the configured revoke latency budget")

    @staticmethod
    def _header_fingerprint(header, include_sequence=True):
        identity = (int(header.stamp.secs), int(header.stamp.nsecs),
                    header.frame_id)
        if include_sequence:
            return (int(header.seq),) + identity
        return identity

    @staticmethod
    def _pose_fingerprint(pose):
        return (
            number_fingerprint(pose.position.x),
            number_fingerprint(pose.position.y),
            number_fingerprint(pose.position.z),
            number_fingerprint(pose.orientation.x),
            number_fingerprint(pose.orientation.y),
            number_fingerprint(pose.orientation.z),
            number_fingerprint(pose.orientation.w),
        )

    @classmethod
    def _goal_fingerprint(cls, message):
        return (
            # rospy rewrites only the serialized message's top-level Header.seq.
            # The nested source headers are copied authority evidence, so their
            # sequence values remain part of equal-sequence conflict detection.
            cls._header_fingerprint(message.header, include_sequence=False),
            cls._header_fingerprint(message.selection_header),
            cls._header_fingerprint(message.target_header),
            int(message.manager_epoch), int(message.revision),
            int(message.sequence), int(message.goal_generation),
            int(message.state), bool(message.valid), message.policy,
            int(message.mode), int(message.target_state),
            int(message.target_source), int(message.target_track_id),
            int(message.task_id), int(message.task_revision),
            cls._pose_fingerprint(message.target_pose),
            cls._pose_fingerprint(message.goal_pose),
            number_fingerprint(message.standoff_distance),
            number_fingerprint(message.target_distance),
            number_fingerprint(message.position_variance),
            number_fingerprint(message.target_confidence),
            bool(message.goal_reached),
            message.detail,
        )

    @staticmethod
    def _authority_semantic_key(message):
        return (
            bool(message.valid), int(message.state), message.policy,
            int(message.mode), int(message.target_state),
            int(message.target_source), int(message.target_track_id),
            int(message.task_id), int(message.task_revision),
            message.target_header.frame_id,
        )

    @staticmethod
    def _ordering_reason(message):
        if message.manager_epoch == 0:
            return "manager_epoch_zero"
        if message.sequence == 0:
            return "sequence_zero"
        return ""

    @staticmethod
    def _basic_reason(message):
        if message.revision == 0:
            return "revision_zero"
        if message.goal_generation == 0:
            return "goal_generation_zero"
        if message.state not in (
                PlannerGoal.STATE_INVALID, PlannerGoal.STATE_ACTIVE):
            return "state_invalid"
        if bool(message.valid) != (message.state == PlannerGoal.STATE_ACTIVE):
            return "state_valid_mismatch"
        return ""

    def _stamp_reason(self, now_ros, stamp, prefix):
        if stamp == rospy.Time(0):
            return prefix + "_zero_stamp"
        age = (now_ros - stamp).to_sec()
        if not math.isfinite(age):
            return prefix + "_stamp_nonfinite"
        if age < -self.future_tolerance:
            return prefix + "_future_stamp"
        if age > self.goal_timeout:
            return prefix + "_stale"
        return ""

    def _message_reason(self, message, now_ros, now_mono, received_mono):
        if received_mono is None:
            return "goal_not_received"
        receipt_age = now_mono - received_mono
        if not math.isfinite(receipt_age) or receipt_age < 0.0:
            return "goal_receipt_invalid"
        if receipt_age > self.goal_timeout:
            return "goal_receipt_stale"
        if message.header.frame_id != self.planning_frame:
            return "goal_frame_mismatch"
        reason = self._stamp_reason(now_ros, message.header.stamp, "goal")
        if reason:
            return reason
        if not message.valid:
            return "goal_invalid:%s" % (message.detail or "upstream_invalid")

        if message.mode not in self.MOTION_MODES:
            return "goal_mode_invalid"
        if message.target_state not in self.TARGET_STATES:
            return "target_state_invalid"
        if message.target_source not in self.TARGET_SOURCES:
            return "target_source_invalid"
        if (message.mode == PlannerGoal.MODE_APPROACH
                and message.target_source != PlannerGoal.SOURCE_VISUAL_RANGE):
            return "goal_control_profile_invalid"
        if message.target_track_id == 0:
            return "target_track_id_zero"
        if not message.policy:
            return "goal_policy_empty"
        if (message.mode == PlannerGoal.MODE_APPROACH
                and (message.task_id == 0 or message.task_revision == 0)):
            return "approach_authority_missing"
        if (not message.selection_header.frame_id
                or message.target_header.frame_id
                != message.selection_header.frame_id):
            return "source_frame_mismatch"
        if message.header.stamp != message.target_header.stamp:
            return "target_stamp_mismatch"
        reason = self._stamp_reason(
            now_ros, message.selection_header.stamp, "selection")
        if reason:
            return reason
        reason = self._stamp_reason(
            now_ros, message.target_header.stamp, "target")
        if reason:
            return reason

        target_values = (
            message.target_pose.position.x,
            message.target_pose.position.y,
            message.target_pose.position.z,
        )
        goal_values = (
            message.goal_pose.position.x,
            message.goal_pose.position.y,
            message.goal_pose.position.z,
        )
        if not finite(target_values + goal_values):
            return "pose_position_nonfinite"
        if any(abs(float(value)) > MAX_COORDINATE_ABS
               for value in target_values + goal_values):
            return "pose_coordinate_exceeded"
        if not quaternion_is_valid(message.target_pose.orientation):
            return "target_orientation_invalid"
        if not quaternion_is_valid(message.goal_pose.orientation):
            return "goal_orientation_invalid"
        scalar_values = (
            message.standoff_distance, message.target_distance,
            message.position_variance, message.target_confidence,
        )
        if not finite(scalar_values):
            return "goal_scalar_nonfinite"
        if (message.standoff_distance < 0.0
                or message.standoff_distance > MAX_DISTANCE):
            return "standoff_distance_invalid"
        if (message.target_distance < 0.0
                or message.target_distance > MAX_DISTANCE):
            return "target_distance_invalid"
        if (message.position_variance < 0.0
                or message.position_variance > MAX_DISTANCE * MAX_DISTANCE):
            return "position_variance_invalid"
        if not 0.0 <= message.target_confidence <= 1.0:
            return "target_confidence_invalid"
        return ""

    def _publish_active_locked(self, active):
        self.active_publisher.publish(Bool(data=bool(active)))

    def _publish_diagnostics_locked(self, level, detail, now_ros, now_mono):
        message = DiagnosticArray()
        message.header.stamp = now_ros
        status = DiagnosticStatus()
        status.level = level
        status.name = "hand_up_follow_scan_adapter/scan_goal_bridge"
        status.hardware_id = "scan_planner"
        status.message = detail
        receipt_age = -1.0
        goal_age = -1.0
        if self.current_received_mono is not None:
            receipt_age = max(0.0, now_mono - self.current_received_mono)
        if self.current_goal is not None:
            goal_age = (now_ros - self.current_goal.header.stamp).to_sec()
        publish_age = -1.0
        if self.last_native_publish_mono is not None:
            publish_age = max(0.0, now_mono - self.last_native_publish_mono)
        status.values = [
            KeyValue("active", str(bool(self.active)).lower()),
            KeyValue("manager_epoch", str(self.current_epoch or 0)),
            KeyValue("goal_generation", str(self.current_generation or 0)),
            KeyValue("sequence", str(self.last_sequence)),
            KeyValue("receipt_age", "%.6f" % receipt_age),
            KeyValue("goal_age", "%.6f" % goal_age),
            KeyValue("native_publish_age", "%.6f" % publish_age),
            KeyValue("retired_epoch_count", str(len(self.retired_epochs))),
            KeyValue("fault_latched", self.fault_latched),
        ]
        message.status.append(status)
        self.diagnostics_publisher.publish(message)

    def _deactivate_locked(self, detail, level, now_ros, now_mono):
        self.active = False
        self.last_detail = detail
        self._publish_active_locked(False)
        self._publish_diagnostics_locked(level, detail, now_ros, now_mono)

    def _native_goal_message(self, message):
        output = PoseStamped()
        output.header = copy.deepcopy(message.header)
        output.pose = normalized_pose(message.goal_pose)
        return output

    @staticmethod
    def _pose_distance(left, right):
        return math.sqrt(sum((a - b) * (a - b) for a, b in zip(
            (left.position.x, left.position.y, left.position.z),
            (right.position.x, right.position.y, right.position.z))))

    def _should_publish_native_locked(self, message, now_mono,
                                      became_active, authority_changed):
        if became_active or authority_changed or self.last_native_goal is None:
            return True
        elapsed = now_mono - self.last_native_publish_mono
        if elapsed >= self.max_republish_interval:
            return True
        moved = (self._pose_distance(
            message.goal_pose, self.last_native_goal.pose)
                 >= self.goal_position_threshold)
        turned = (angle_distance(
            pose_yaw(message.goal_pose), pose_yaw(self.last_native_goal.pose))
                  >= self.goal_yaw_threshold)
        return (moved or turned) and elapsed >= self.min_publish_interval

    def _activate_locked(self, message, now_ros, now_mono,
                         authority_changed=False):
        became_active = not self.active
        self.active = True
        self.last_detail = "goal_active"
        self._publish_active_locked(True)
        if self._should_publish_native_locked(
                message, now_mono, became_active, authority_changed):
            native_goal = self._native_goal_message(message)
            self.native_goal_publisher.publish(native_goal)
            self.last_native_goal = copy.deepcopy(native_goal)
            self.last_native_authority = (
                int(message.manager_epoch), int(message.goal_generation))
            self.last_native_publish_mono = now_mono
        self._publish_diagnostics_locked(
            DiagnosticStatus.OK, self.last_detail, now_ros, now_mono)

    def _switch_epoch_locked(self, manager_epoch):
        if self.current_epoch is not None:
            self.retired_epochs.add(self.current_epoch)
        self.current_epoch = manager_epoch
        self.current_generation = None
        self.current_revision = None
        self.current_semantic_key = None
        self.retired_generations.clear()
        self.last_sequence = 0
        self.last_fingerprint = None
        self.current_goal = None
        self.current_received_mono = None
        self.fault_latched = ""

    def _switch_generation_locked(self, generation, revision, semantic_key):
        if self.current_generation is not None:
            if len(self.retired_generations) >= MAX_RETIRED_GENERATIONS:
                # Genuine old messages are still rejected by the strictly
                # increasing revision watermark; this set only detects random
                # capability reuse within the recent window.
                self.retired_generations.pop()
            self.retired_generations.add(self.current_generation)
        self.current_generation = generation
        self.current_revision = revision
        self.current_semantic_key = semantic_key

    def on_goal(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        fingerprint = self._goal_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            reason = self._ordering_reason(message)
            if reason:
                self.fault_latched = reason
                self._deactivate_locked(
                    reason, DiagnosticStatus.ERROR, now_ros, now_mono)
                return

            epoch = int(message.manager_epoch)
            generation = int(message.goal_generation)
            revision = int(message.revision)
            semantic_key = self._authority_semantic_key(message)
            sequence = int(message.sequence)
            epoch_changed = epoch != self.current_epoch
            if epoch in self.retired_epochs:
                self.fault_latched = "retired_manager_epoch"
                self._deactivate_locked(
                    self.fault_latched, DiagnosticStatus.ERROR,
                    now_ros, now_mono)
                return
            if epoch_changed:
                self._switch_epoch_locked(epoch)

            if sequence < self.last_sequence:
                self.fault_latched = "sequence_rollback"
                self._deactivate_locked(
                    self.fault_latched, DiagnosticStatus.ERROR,
                    now_ros, now_mono)
                return
            if sequence == self.last_sequence:
                if fingerprint != self.last_fingerprint:
                    self.fault_latched = "sequence_equal_conflict"
                    self._deactivate_locked(
                        self.fault_latched, DiagnosticStatus.ERROR,
                        now_ros, now_mono)
                return
            # Every observed sequence is immutable, including an envelope
            # that is later rejected by generation/revision checks.
            self.last_sequence = sequence
            self.last_fingerprint = fingerprint

            reason = self._basic_reason(message)
            if reason:
                self.fault_latched = reason
                self._deactivate_locked(
                    reason, DiagnosticStatus.ERROR, now_ros, now_mono)
                return
            if (generation in self.retired_generations
                    and generation != self.current_generation):
                self.fault_latched = "retired_goal_generation"
                self._deactivate_locked(
                    self.fault_latched, DiagnosticStatus.ERROR,
                    now_ros, now_mono)
                return

            generation_changed = generation != self.current_generation
            if generation_changed:
                if (self.current_revision is not None
                        and revision <= self.current_revision):
                    self.fault_latched = "revision_not_increasing"
                    self._deactivate_locked(
                        self.fault_latched, DiagnosticStatus.ERROR,
                        now_ros, now_mono)
                    return
                self._switch_generation_locked(
                    generation, revision, semantic_key)
            else:
                if revision != self.current_revision:
                    self.fault_latched = "revision_changed_without_generation"
                    self._deactivate_locked(
                        self.fault_latched, DiagnosticStatus.ERROR,
                        now_ros, now_mono)
                    return
                if semantic_key != self.current_semantic_key:
                    self.fault_latched = "authority_changed_without_generation"
                    self._deactivate_locked(
                        self.fault_latched, DiagnosticStatus.ERROR,
                        now_ros, now_mono)
                    return
            self.current_goal = copy.deepcopy(message)
            self.current_received_mono = now_mono

            reason = self._message_reason(
                message, now_ros, now_mono, self.current_received_mono)
            if reason:
                self.fault_latched = reason
                level = (DiagnosticStatus.WARN if not message.valid
                         else DiagnosticStatus.ERROR)
                self._deactivate_locked(reason, level, now_ros, now_mono)
                return
            self.fault_latched = ""
            if message.goal_reached:
                self._deactivate_locked(
                    "goal_reached", DiagnosticStatus.OK, now_ros, now_mono)
                return
            self._activate_locked(
                message, now_ros, now_mono,
                authority_changed=(epoch_changed or generation_changed))

    def process_once(self):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            if self.current_goal is None:
                self._deactivate_locked(
                    "no_goal", DiagnosticStatus.WARN, now_ros, now_mono)
                return
            if self.fault_latched:
                level = (DiagnosticStatus.WARN
                         if self.fault_latched.startswith("goal_invalid:")
                         else DiagnosticStatus.ERROR)
                self._deactivate_locked(
                    self.fault_latched, level,
                    now_ros, now_mono)
                return
            reason = self._message_reason(
                self.current_goal, now_ros, now_mono,
                self.current_received_mono)
            if reason:
                self.fault_latched = reason
                level = (DiagnosticStatus.WARN
                         if not self.current_goal.valid
                         else DiagnosticStatus.ERROR)
                self._deactivate_locked(reason, level, now_ros, now_mono)
                return
            if self.current_goal.goal_reached:
                self._deactivate_locked(
                    "goal_reached", DiagnosticStatus.OK, now_ros, now_mono)
                return
            self._activate_locked(
                self.current_goal, now_ros, now_mono)

    def run_worker(self):
        period = 1.0 / self.publish_rate
        next_tick = time.monotonic()
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            wait_time = max(0.0, next_tick - time.monotonic())
            if self.stop_event.wait(wait_time) or rospy.is_shutdown():
                break
            try:
                self.process_once()
            except Exception as error:
                rospy.logerr("SCAN goal bridge failed closed: %s", error)
                with self.lock:
                    if not self.shutdown_requested:
                        self.fault_latched = "internal_error"
                        try:
                            self._deactivate_locked(
                                self.fault_latched, DiagnosticStatus.ERROR,
                                rospy.Time.now(), time.monotonic())
                        except Exception as publish_error:
                            rospy.logfatal(
                                "SCAN goal bridge revoke publish failed: %s",
                                publish_error)
                            self.stop_event.set()
                            rospy.signal_shutdown(
                                "scan goal bridge failed closed")
                            break
            next_tick += period
            now = time.monotonic()
            if next_tick <= now:
                next_tick = now + period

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
            self.active = False
            self.last_detail = "shutdown"
            try:
                self._publish_active_locked(False)
                self._publish_diagnostics_locked(
                    DiagnosticStatus.STALE, self.last_detail,
                    rospy.Time.now(), time.monotonic())
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise


def main():
    rospy.init_node("scan_goal_bridge_node")
    ScanGoalBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
