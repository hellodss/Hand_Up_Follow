#!/usr/bin/env python3
"""Build a fail-closed moving follow goal in a continuous planning frame."""

import copy
import math
import secrets
import threading
import time

import rospy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

from hand_up_follow.msg import PlannerGoal, SelectedTarget, TrackedTarget


UINT32_MAX = 0xFFFFFFFF
UINT64_MAX = 0xFFFFFFFFFFFFFFFF
MAX_ENGINEERING_DISTANCE = 1000000.0
MAX_ENGINEERING_COORDINATE = 1000000000.0
MAX_ENGINEERING_VARIANCE = 1000000000000.0
MAX_ALLOWED_REVOKE_LATENCY = 0.5
MAX_ALLOWED_INPUT_TIMEOUT = 1.0
MAX_ALLOWED_FUTURE_TOLERANCE = 0.5
MAX_ALLOWED_RATE_HZ = 200.0


def finite(values):
    return all(math.isfinite(float(value)) for value in values)


def quaternion_is_valid(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not finite(values):
        return False
    norm_sq = sum(float(value) * float(value) for value in values)
    return 0.5 <= norm_sq <= 1.5


def normalize_quaternion(quaternion):
    norm = math.sqrt(
        quaternion.x * quaternion.x
        + quaternion.y * quaternion.y
        + quaternion.z * quaternion.z
        + quaternion.w * quaternion.w)
    if not math.isfinite(norm) or norm < 1e-9:
        return False
    quaternion.x /= norm
    quaternion.y /= norm
    quaternion.z /= norm
    quaternion.w /= norm
    return True


def random_nonzero_uint64(previous=0):
    value = previous
    while value == 0 or value == previous:
        value = secrets.randbits(64)
    return value


class TrackingGoalManager:
    MOTION_MODES = (SelectedTarget.MODE_FOLLOW, SelectedTarget.MODE_APPROACH)
    KNOWN_SOURCES = (
        TrackedTarget.SOURCE_VISUAL_RANGE,
        TrackedTarget.SOURCE_UWB,
    )

    def __init__(self):
        self.planning_frame = str(rospy.get_param(
            "~planner_goal_frame", "odom")).strip()
        self.base_frame = str(rospy.get_param(
            "~planner_goal_base_frame", "base_link")).strip()
        self.odom_child_frame = str(rospy.get_param(
            "~planner_goal_odom_child_frame", self.base_frame)).strip()
        self.rate_hz = float(rospy.get_param("~planner_goal_rate", 10.0))
        self.target_timeout = float(rospy.get_param(
            "~planner_goal_timeout", 0.5))
        self.odom_timeout = float(rospy.get_param(
            "~planner_goal_odom_timeout", 0.3))
        self.tf_timeout = float(rospy.get_param(
            "~planner_goal_tf_timeout", 0.05))
        self.future_tolerance = float(rospy.get_param(
            "~planner_goal_future_stamp_tolerance", 0.1))
        self.standoff_distance = float(rospy.get_param(
            "~planner_goal_standoff_distance", 1.2))
        self.distance_tolerance = float(rospy.get_param(
            "~planner_goal_distance_tolerance", 0.15))
        self.min_target_distance = float(rospy.get_param(
            "~planner_goal_min_target_distance", 0.10))
        self.max_position_variance = float(rospy.get_param(
            "~planner_goal_max_position_variance", 4.0))
        self.max_target_jump = float(rospy.get_param(
            "~planner_goal_max_target_jump", 1.0))
        self.jump_confirm_timeout = float(rospy.get_param(
            "~planner_goal_jump_confirm_timeout", 0.5))
        self.max_target_distance = float(rospy.get_param(
            "~planner_goal_max_target_distance", 20.0))
        self.max_coordinate_abs = float(rospy.get_param(
            "~planner_goal_max_coordinate_abs", 1000000.0))
        self.max_revoke_latency = float(rospy.get_param(
            "~planner_goal_max_revoke_latency", 0.25))
        self.odom_tf_position_tolerance = float(rospy.get_param(
            "~planner_goal_odom_tf_position_tolerance", 0.10))
        self.odom_tf_yaw_tolerance = float(rospy.get_param(
            "~planner_goal_odom_tf_yaw_tolerance", 0.15))
        self.allow_coasting = bool(rospy.get_param(
            "~planner_goal_allow_coasting", False))
        self.allow_retreat = bool(rospy.get_param(
            "~planner_goal_allow_retreat", False))
        self._validate_configuration()

        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.shutdown_requested = False

        self.selected = None
        self.selected_received_mono = None
        self.selected_serial = 0
        self.selected_order_fault = ""
        self.last_selection_stamp = rospy.Time(0)
        self.last_selection_fingerprint = None
        self.last_target_records = {}

        self.odom = None
        self.odom_received_mono = None
        self.odom_serial = 0
        self.odom_order_fault = ""
        self.last_odom_stamp = rospy.Time(0)
        self.last_odom_fingerprint = None

        self.manager_epoch = random_nonzero_uint64()
        self.revision = 0
        self.sequence = 0
        self.goal_generation = random_nonzero_uint64()
        self.authority_key = None

        self.last_valid_authority = None
        self.last_valid_target = None
        self.last_valid_target_stamp = rospy.Time(0)
        self.jump_anchor_authority = None
        self.jump_anchor_target = None
        self.jump_anchor_stamp = rospy.Time(0)

        cache_time = max(5.0, self.target_timeout + self.tf_timeout + 1.0)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(cache_time))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.publisher = rospy.Publisher(
            "follow/planner/goal", PlannerGoal, queue_size=1)
        self.selected_subscriber = rospy.Subscriber(
            "follow/selected_target", SelectedTarget,
            self.on_selected, queue_size=1)
        self.odom_subscriber = rospy.Subscriber(
            "odom", Odometry, self.on_odom, queue_size=1)

        self.worker = threading.Thread(
            target=self.run_worker,
            name="tracking_goal_manager_wall_worker",
            daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.worker.start()
        rospy.loginfo(
            "Tracking goal manager frame=%s base=%s odom_child=%s "
            "standoff=%.3fm coasting=%s retreat=%s",
            self.planning_frame, self.base_frame, self.odom_child_frame,
            self.standoff_distance, self.allow_coasting, self.allow_retreat)

    @staticmethod
    def _header_fingerprint(header):
        # Header.seq is publisher-local and is not a measurement identity.
        return (int(header.stamp.secs), int(header.stamp.nsecs),
                header.frame_id)

    @staticmethod
    def _number_fingerprint(value):
        """Make malformed floating-point payloads reflexive for replay checks."""
        number = float(value)
        if math.isnan(number):
            return ("nan",)
        if math.isinf(number):
            return ("inf", 1 if number > 0.0 else -1)
        return ("finite", number)

    @classmethod
    def _pose_fingerprint(cls, pose):
        return (
            cls._number_fingerprint(pose.position.x),
            cls._number_fingerprint(pose.position.y),
            cls._number_fingerprint(pose.position.z),
            cls._number_fingerprint(pose.orientation.x),
            cls._number_fingerprint(pose.orientation.y),
            cls._number_fingerprint(pose.orientation.z),
            cls._number_fingerprint(pose.orientation.w),
        )

    @classmethod
    def _target_fingerprint(cls, target):
        return (
            cls._header_fingerprint(target.header), int(target.track_id),
            cls._pose_fingerprint(target.pose), int(target.state),
            int(target.source), bool(target.valid),
            cls._number_fingerprint(target.confidence),
            cls._number_fingerprint(target.position_variance),
        )

    @classmethod
    def _selection_fingerprint(cls, selected):
        return (
            cls._header_fingerprint(selected.header), selected.policy,
            int(selected.task_id), int(selected.task_revision),
            int(selected.mode), cls._target_fingerprint(selected.target),
        )

    @classmethod
    def _odom_fingerprint(cls, odom):
        twist = odom.twist.twist
        return (
            cls._header_fingerprint(odom.header), odom.child_frame_id,
            cls._pose_fingerprint(odom.pose.pose),
            cls._number_fingerprint(twist.linear.x),
            cls._number_fingerprint(twist.linear.y),
            cls._number_fingerprint(twist.linear.z),
            cls._number_fingerprint(twist.angular.x),
            cls._number_fingerprint(twist.angular.y),
            cls._number_fingerprint(twist.angular.z),
            tuple(cls._number_fingerprint(value)
                  for value in odom.pose.covariance),
            tuple(cls._number_fingerprint(value)
                  for value in odom.twist.covariance),
        )

    def _validate_configuration(self):
        if not self.planning_frame or not self.base_frame or not self.odom_child_frame:
            raise rospy.ROSInitException("planner goal frames must not be empty")
        if self.planning_frame == self.base_frame:
            raise rospy.ROSInitException(
                "planner_goal_frame must be a fixed frame, not planner_goal_base_frame")
        if self.planning_frame == self.odom_child_frame:
            raise rospy.ROSInitException(
                "planner_goal_odom_child_frame must differ from planner_goal_frame")
        positive = (
            ("planner_goal_rate", self.rate_hz),
            ("planner_goal_timeout", self.target_timeout),
            ("planner_goal_odom_timeout", self.odom_timeout),
            ("planner_goal_tf_timeout", self.tf_timeout),
            ("planner_goal_standoff_distance", self.standoff_distance),
            ("planner_goal_min_target_distance", self.min_target_distance),
            ("planner_goal_max_position_variance", self.max_position_variance),
            ("planner_goal_max_target_jump", self.max_target_jump),
            ("planner_goal_jump_confirm_timeout", self.jump_confirm_timeout),
            ("planner_goal_max_target_distance", self.max_target_distance),
            ("planner_goal_max_coordinate_abs", self.max_coordinate_abs),
            ("planner_goal_max_revoke_latency", self.max_revoke_latency),
            ("planner_goal_odom_tf_position_tolerance",
             self.odom_tf_position_tolerance),
            ("planner_goal_odom_tf_yaw_tolerance",
             self.odom_tf_yaw_tolerance),
        )
        for name, value in positive:
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSInitException("%s must be finite and > 0" % name)
        nonnegative = (
            ("planner_goal_future_stamp_tolerance", self.future_tolerance),
            ("planner_goal_distance_tolerance", self.distance_tolerance),
        )
        for name, value in nonnegative:
            if not math.isfinite(value) or value < 0.0:
                raise rospy.ROSInitException("%s must be finite and >= 0" % name)
        if self.rate_hz > MAX_ALLOWED_RATE_HZ:
            raise rospy.ROSInitException(
                "planner_goal_rate exceeds engineering limit")
        if self.min_target_distance >= self.max_target_distance:
            raise rospy.ROSInitException(
                "planner_goal_min_target_distance must be below the maximum")
        if self.standoff_distance > self.max_target_distance:
            raise rospy.ROSInitException(
                "planner_goal_standoff_distance exceeds maximum target distance")
        if self.max_target_jump > self.max_target_distance:
            raise rospy.ROSInitException(
                "planner_goal_max_target_jump exceeds maximum target distance")
        if self.distance_tolerance > self.max_target_distance:
            raise rospy.ROSInitException(
                "planner_goal_distance_tolerance exceeds maximum target distance")
        if self.max_target_distance > MAX_ENGINEERING_DISTANCE:
            raise rospy.ROSInitException(
                "planner_goal_max_target_distance exceeds engineering limit")
        if self.max_coordinate_abs > MAX_ENGINEERING_COORDINATE:
            raise rospy.ROSInitException(
                "planner_goal_max_coordinate_abs exceeds engineering limit")
        if self.max_target_distance > self.max_coordinate_abs:
            raise rospy.ROSInitException(
                "maximum target distance exceeds coordinate bound")
        if self.odom_tf_position_tolerance > self.max_target_distance:
            raise rospy.ROSInitException(
                "planner_goal_odom_tf_position_tolerance exceeds maximum target distance")
        if self.odom_tf_yaw_tolerance > math.pi:
            raise rospy.ROSInitException(
                "planner_goal_odom_tf_yaw_tolerance exceeds pi radians")
        if self.max_position_variance > MAX_ENGINEERING_VARIANCE:
            raise rospy.ROSInitException(
                "planner_goal_max_position_variance exceeds engineering limit")
        if (self.max_revoke_latency > MAX_ALLOWED_REVOKE_LATENCY
                or (1.0 / self.rate_hz + 2.0 * self.tf_timeout)
                > self.max_revoke_latency):
            raise rospy.ROSInitException(
                "planner goal rate/TF timeout exceeds revoke latency budget")
        if (self.target_timeout > MAX_ALLOWED_INPUT_TIMEOUT
                or self.odom_timeout > MAX_ALLOWED_INPUT_TIMEOUT):
            raise rospy.ROSInitException(
                "planner goal input timeout exceeds safety limit")
        if self.future_tolerance > MAX_ALLOWED_FUTURE_TOLERANCE:
            raise rospy.ROSInitException(
                "planner goal future stamp tolerance exceeds safety limit")
        if self.jump_confirm_timeout > self.target_timeout:
            raise rospy.ROSInitException(
                "planner goal jump confirmation exceeds target timeout")

    def on_selected(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            fault = ""
            selection_stamp = message.header.stamp
            target_stamp = message.target.header.stamp
            target_key = (int(message.target.source), int(message.target.track_id))
            selection_fingerprint = self._selection_fingerprint(message)
            target_fingerprint = self._target_fingerprint(message.target)
            previous_target = self.last_target_records.get(target_key)
            previous_target_stamp = (
                previous_target[0] if previous_target is not None
                else rospy.Time(0))
            if (selection_stamp != rospy.Time(0)
                    and self.last_selection_stamp != rospy.Time(0)
                    and selection_stamp < self.last_selection_stamp):
                fault = "selection_stamp_rollback"
            elif (selection_stamp != rospy.Time(0)
                    and selection_stamp == self.last_selection_stamp
                    and self.last_selection_fingerprint is not None
                    and selection_fingerprint != self.last_selection_fingerprint):
                fault = "selection_same_stamp_conflict"
            elif (message.target.valid
                    and message.target.track_id != 0
                    and target_stamp != rospy.Time(0)
                    and previous_target_stamp != rospy.Time(0)
                    and target_stamp < previous_target_stamp):
                fault = "target_stamp_rollback"
            elif (message.target.valid
                    and message.target.track_id != 0
                    and target_stamp != rospy.Time(0)
                    and target_stamp == previous_target_stamp
                    and previous_target is not None
                    and target_fingerprint != previous_target[1]):
                fault = "target_same_stamp_conflict"
            if not fault:
                if selection_stamp > self.last_selection_stamp:
                    self.last_selection_stamp = selection_stamp
                    self.last_selection_fingerprint = selection_fingerprint
                elif (selection_stamp == self.last_selection_stamp
                        and self.last_selection_fingerprint is None):
                    self.last_selection_fingerprint = selection_fingerprint
                if (message.target.valid
                        and message.target.track_id != 0
                        and target_stamp >= previous_target_stamp):
                    if (target_key not in self.last_target_records
                            and len(self.last_target_records) >= 128):
                        del self.last_target_records[
                            next(iter(self.last_target_records))]
                    self.last_target_records[target_key] = (
                        target_stamp, target_fingerprint)
            self.selected = message
            self.selected_received_mono = time.monotonic()
            self.selected_serial += 1
            self.selected_order_fault = fault

    def on_odom(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            fault = ""
            if (message.header.stamp != rospy.Time(0)
                    and self.last_odom_stamp != rospy.Time(0)
                    and message.header.stamp < self.last_odom_stamp):
                fault = "odom_stamp_rollback"
            fingerprint = self._odom_fingerprint(message)
            if (not fault
                    and message.header.stamp != rospy.Time(0)
                    and message.header.stamp == self.last_odom_stamp
                    and self.last_odom_fingerprint is not None
                    and fingerprint != self.last_odom_fingerprint):
                fault = "odom_same_stamp_conflict"
            if not fault:
                if message.header.stamp > self.last_odom_stamp:
                    self.last_odom_stamp = message.header.stamp
                    self.last_odom_fingerprint = fingerprint
                elif (message.header.stamp == self.last_odom_stamp
                        and self.last_odom_fingerprint is None):
                    self.last_odom_fingerprint = fingerprint
            self.odom = message
            self.odom_received_mono = time.monotonic()
            self.odom_serial += 1
            self.odom_order_fault = fault

    @staticmethod
    def _ros_stamp_reason(now_ros, stamp, timeout, prefix, future_tolerance):
        if stamp == rospy.Time(0):
            return prefix + "_zero_stamp"
        age = (now_ros - stamp).to_sec()
        if not math.isfinite(age):
            return prefix + "_stamp_nonfinite"
        if age < -future_tolerance:
            return prefix + "_future_stamp"
        if age > timeout:
            return prefix + "_stale"
        return ""

    def _selected_reason(self, now_ros, now_mono, selected,
                         received_mono, order_fault):
        if selected is None or received_mono is None:
            return "no_selected_target"
        if order_fault:
            return order_fault
        receipt_age = now_mono - received_mono
        if not math.isfinite(receipt_age) or receipt_age < 0.0:
            return "selection_receipt_invalid"
        if receipt_age > self.target_timeout:
            return "selection_receipt_stale"
        reason = self._ros_stamp_reason(
            now_ros, selected.header.stamp, self.target_timeout,
            "selection", self.future_tolerance)
        if reason:
            return reason
        if selected.header.frame_id != self.base_frame:
            return "selection_frame_mismatch"
        if not selected.policy:
            return "selection_policy_empty"
        if selected.mode not in self.MOTION_MODES:
            return "mode_stop"
        if (selected.mode == SelectedTarget.MODE_APPROACH
                and (selected.task_id == 0 or selected.task_revision == 0)):
            return "approach_authority_missing"

        target = selected.target
        if not target.valid:
            return "target_invalid"
        if target.state == TrackedTarget.STATE_COASTING and not self.allow_coasting:
            return "target_coasting"
        if target.state not in (
                TrackedTarget.STATE_TRACKED, TrackedTarget.STATE_COASTING):
            return "target_state_invalid"
        if target.source not in self.KNOWN_SOURCES:
            return "target_source_unknown"
        if target.track_id == 0:
            return "target_track_id_zero"
        if target.header.frame_id != self.base_frame:
            return "target_frame_mismatch"
        control_profile = (selected.mode, target.source)
        if control_profile not in (
                (SelectedTarget.MODE_FOLLOW,
                 TrackedTarget.SOURCE_VISUAL_RANGE),
                (SelectedTarget.MODE_FOLLOW, TrackedTarget.SOURCE_UWB),
                (SelectedTarget.MODE_APPROACH,
                 TrackedTarget.SOURCE_VISUAL_RANGE)):
            return "unsupported_target_profile"
        reason = self._ros_stamp_reason(
            now_ros, target.header.stamp, self.target_timeout,
            "target", self.future_tolerance)
        if reason:
            return reason
        position = target.pose.position
        if not finite((position.x, position.y, position.z)):
            return "target_position_nonfinite"
        if (abs(position.x) > self.max_target_distance
                or abs(position.y) > self.max_target_distance
                or abs(position.z) > self.max_target_distance
                or math.hypot(position.x, position.y)
                > self.max_target_distance):
            return "target_distance_exceeded"
        if not quaternion_is_valid(target.pose.orientation):
            return "target_orientation_invalid"
        if (not math.isfinite(float(target.confidence))
                or not 0.0 <= target.confidence <= 1.0):
            return "target_confidence_invalid"
        if (not math.isfinite(float(target.position_variance))
                or target.position_variance < 0.0
                or target.position_variance > self.max_position_variance):
            return "target_variance_invalid"
        return ""

    def _odom_reason(self, now_ros, now_mono, odom,
                     received_mono, order_fault):
        if odom is None or received_mono is None:
            return "no_odom"
        if order_fault:
            return order_fault
        receipt_age = now_mono - received_mono
        if not math.isfinite(receipt_age) or receipt_age < 0.0:
            return "odom_receipt_invalid"
        if receipt_age > self.odom_timeout:
            return "odom_receipt_stale"
        reason = self._ros_stamp_reason(
            now_ros, odom.header.stamp, self.odom_timeout,
            "odom", self.future_tolerance)
        if reason:
            return reason
        if odom.header.frame_id != self.planning_frame:
            return "odom_frame_mismatch"
        if odom.child_frame_id != self.odom_child_frame:
            return "odom_child_frame_mismatch"
        pose = odom.pose.pose
        twist = odom.twist.twist
        if not finite((
                pose.position.x, pose.position.y, pose.position.z,
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z)):
            return "odom_nonfinite"
        if any(abs(value) > self.max_coordinate_abs for value in (
                pose.position.x, pose.position.y, pose.position.z)):
            return "odom_coordinate_exceeded"
        if not quaternion_is_valid(pose.orientation):
            return "odom_orientation_invalid"
        if not finite(tuple(odom.pose.covariance) + tuple(odom.twist.covariance)):
            return "odom_covariance_nonfinite"
        return ""

    @staticmethod
    def _authority_metadata(selected):
        if selected is None:
            return ("", SelectedTarget.MODE_IDLE, 0, 0,
                    TrackedTarget.SOURCE_UNKNOWN, 0, TrackedTarget.STATE_NONE,
                    "")
        target = selected.target
        return (selected.policy, selected.mode, selected.task_id,
                selected.task_revision, target.source, target.track_id,
                target.state, target.header.frame_id)

    def _valid_authority_key(self, selected):
        return ("valid",) + self._authority_metadata(selected)

    def _invalid_authority_key(self, selected):
        return ("invalid",) + self._authority_metadata(selected)

    def _next_transition_locked(self, authority_key):
        if authority_key == self.authority_key:
            return
        self.authority_key = authority_key
        if self.revision >= UINT32_MAX:
            self.manager_epoch = random_nonzero_uint64(self.manager_epoch)
            self.revision = 1
        else:
            self.revision += 1
        self.goal_generation = random_nonzero_uint64(self.goal_generation)

    def _next_sequence_locked(self):
        if self.sequence >= UINT64_MAX:
            self.manager_epoch = random_nonzero_uint64(self.manager_epoch)
            self.revision = 1
            self.goal_generation = random_nonzero_uint64(self.goal_generation)
            self.sequence = 1
        else:
            self.sequence += 1

    def _base_message_locked(self, now_ros, selected, valid):
        message = PlannerGoal()
        message.header.stamp = (
            selected.target.header.stamp if valid and selected is not None
            else now_ros)
        message.header.frame_id = self.planning_frame
        if selected is not None:
            message.selection_header = copy.deepcopy(selected.header)
            message.target_header = copy.deepcopy(selected.target.header)
            message.policy = selected.policy
            message.mode = selected.mode
            message.target_state = selected.target.state
            message.target_source = selected.target.source
            message.target_track_id = selected.target.track_id
            message.task_id = selected.task_id
            message.task_revision = selected.task_revision
            message.position_variance = selected.target.position_variance
            message.target_confidence = selected.target.confidence
        else:
            message.mode = PlannerGoal.MODE_IDLE
            message.target_state = PlannerGoal.TARGET_NONE
            message.target_source = PlannerGoal.SOURCE_UNKNOWN
        message.manager_epoch = self.manager_epoch
        message.revision = self.revision
        message.sequence = self.sequence
        message.goal_generation = self.goal_generation
        message.standoff_distance = self.standoff_distance
        message.target_pose.orientation.w = 1.0
        message.goal_pose.orientation.w = 1.0
        return message

    def _publish_invalid_locked(self, now_ros, selected, detail):
        if detail != "target_jump":
            self.jump_anchor_authority = None
            self.jump_anchor_target = None
            self.jump_anchor_stamp = rospy.Time(0)
        self._next_transition_locked(self._invalid_authority_key(selected))
        self._next_sequence_locked()
        message = self._base_message_locked(now_ros, selected, False)
        message.manager_epoch = self.manager_epoch
        message.revision = self.revision
        message.sequence = self.sequence
        message.goal_generation = self.goal_generation
        message.state = PlannerGoal.STATE_INVALID
        message.valid = False
        message.detail = detail
        self.publisher.publish(message)

    @staticmethod
    def _yaw_from_quaternion(quaternion):
        return math.atan2(
            2.0 * (quaternion.w * quaternion.z
                   + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y * quaternion.y
                         + quaternion.z * quaternion.z))

    @staticmethod
    def _angle_distance(left, right):
        return abs(math.atan2(math.sin(left - right), math.cos(left - right)))

    def _lookup_transform_exact(self, target_frame, source_frame, stamp):
        """Look up an exact-time transform with a shutdown-safe wall deadline."""
        deadline = time.monotonic() + self.tf_timeout
        last_error = None
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            try:
                # A non-zero tf2 timeout is measured with ROS time in Noetic.
                # Poll without a ROS timeout so a paused /clock cannot block the
                # wall-time revoke budget or prevent shutdown from interrupting.
                return self.tf_buffer.lookup_transform(
                    target_frame, source_frame, stamp, rospy.Duration(0.0))
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as error:
                last_error = error
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise last_error
            self.stop_event.wait(min(0.005, remaining))
        if last_error is not None:
            raise last_error
        raise tf2_ros.LookupException(
            "tracking goal transform lookup interrupted by shutdown")

    def _lookup_pose(self, source_pose, source_frame, stamp, transform=None):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = source_frame
        pose.pose = copy.deepcopy(source_pose)
        if source_frame == self.planning_frame:
            return pose
        if transform is None:
            transform = self._lookup_transform_exact(
                self.planning_frame, source_frame, stamp)
        transformed = tf2_geometry_msgs.do_transform_pose(pose, transform)
        transformed.header.stamp = stamp
        transformed.header.frame_id = self.planning_frame
        return transformed

    def _build_goal(self, selected, odom):
        stamp = selected.target.header.stamp
        target_transform = self._lookup_transform_exact(
            self.planning_frame, self.base_frame, stamp)
        target_pose = self._lookup_pose(
            selected.target.pose, selected.target.header.frame_id, stamp,
            target_transform)
        base_source = PoseStamped()
        base_source.header.stamp = stamp
        base_source.header.frame_id = self.base_frame
        base_source.pose.orientation.w = 1.0
        base_pose = self._lookup_pose(
            base_source.pose, self.base_frame, stamp, target_transform)

        if (odom.child_frame_id == self.base_frame
                and odom.header.stamp == stamp):
            odom_transform = target_transform
        else:
            odom_transform = self._lookup_transform_exact(
                self.planning_frame, odom.child_frame_id,
                odom.header.stamp)
        odom_child_source = PoseStamped()
        odom_child_source.header.stamp = odom.header.stamp
        odom_child_source.header.frame_id = odom.child_frame_id
        odom_child_source.pose.orientation.w = 1.0
        odom_tf_pose = self._lookup_pose(
            odom_child_source.pose, odom.child_frame_id,
            odom.header.stamp, odom_transform)
        odom_message_pose = copy.deepcopy(odom.pose.pose)
        odom_tf_position = self._position_tuple(odom_tf_pose.pose)
        if (not finite(odom_tf_position)
                or any(abs(value) > self.max_coordinate_abs
                       for value in odom_tf_position)):
            return None, "odom_tf_coordinate_invalid"
        if (not normalize_quaternion(odom_tf_pose.pose.orientation)
                or not normalize_quaternion(odom_message_pose.orientation)):
            return None, "odom_tf_orientation_invalid"
        odom_position_error = self._position_distance(
            odom_tf_position,
            self._position_tuple(odom_message_pose))
        odom_yaw_error = self._angle_distance(
            self._yaw_from_quaternion(odom_tf_pose.pose.orientation),
            self._yaw_from_quaternion(odom_message_pose.orientation))
        if odom_position_error > self.odom_tf_position_tolerance:
            return None, "odom_tf_position_mismatch"
        if odom_yaw_error > self.odom_tf_yaw_tolerance:
            return None, "odom_tf_yaw_mismatch"

        if not normalize_quaternion(target_pose.pose.orientation):
            return None, "transformed_target_orientation_invalid"
        if not normalize_quaternion(base_pose.pose.orientation):
            return None, "transformed_base_orientation_invalid"
        target = target_pose.pose.position
        base = base_pose.pose.position
        if not finite((target.x, target.y, target.z, base.x, base.y, base.z)):
            return None, "transformed_pose_nonfinite"
        if any(abs(value) > self.max_coordinate_abs for value in (
                target.x, target.y, target.z, base.x, base.y, base.z)):
            return None, "transformed_coordinate_exceeded"
        dx = target.x - base.x
        dy = target.y - base.y
        distance = math.hypot(dx, dy)
        if not math.isfinite(distance) or distance < self.min_target_distance:
            return None, "target_distance_too_small"
        if distance > self.max_target_distance:
            return None, "target_distance_exceeded"

        goal = copy.deepcopy(base_pose.pose)
        reached = False
        if (not self.allow_retreat
                and distance <= self.standoff_distance + self.distance_tolerance):
            reached = True
        else:
            goal.position.x = target.x - self.standoff_distance * dx / distance
            goal.position.y = target.y - self.standoff_distance * dy / distance
            goal.position.z = base.z
        yaw = math.atan2(target.y - goal.position.y, target.x - goal.position.x)
        goal.orientation.x = 0.0
        goal.orientation.y = 0.0
        goal.orientation.z = math.sin(0.5 * yaw)
        goal.orientation.w = math.cos(0.5 * yaw)
        if (not finite((
                goal.position.x, goal.position.y, goal.position.z,
                goal.orientation.z, goal.orientation.w))
                or any(abs(value) > self.max_coordinate_abs for value in (
                    goal.position.x, goal.position.y, goal.position.z))):
            return None, "goal_pose_out_of_range"
        return {
            "target_pose": target_pose.pose,
            "goal_pose": goal,
            "target_distance": distance,
            "goal_reached": reached,
        }, ""

    @staticmethod
    def _position_tuple(pose):
        return (float(pose.position.x), float(pose.position.y),
                float(pose.position.z))

    @staticmethod
    def _position_distance(left, right):
        return math.sqrt(sum((a - b) * (a - b) for a, b in zip(left, right)))

    def _continuity_reason_locked(self, selected, result):
        authority = self._authority_metadata(selected)
        position = self._position_tuple(result["target_pose"])
        stamp = selected.target.header.stamp
        if self.last_valid_authority != authority or self.last_valid_target is None:
            self.jump_anchor_authority = None
            self.jump_anchor_target = None
            self.jump_anchor_stamp = rospy.Time(0)
            return ""
        if stamp < self.last_valid_target_stamp:
            return "target_stamp_rollback"
        displacement = self._position_distance(position, self.last_valid_target)
        if stamp == self.last_valid_target_stamp:
            if displacement > 1e-4:
                return "target_same_stamp_changed"
            return ""
        if displacement <= self.max_target_jump:
            self.jump_anchor_authority = None
            self.jump_anchor_target = None
            self.jump_anchor_stamp = rospy.Time(0)
            return ""
        if (self.jump_anchor_authority == authority
                and self.jump_anchor_target is not None
                and stamp > self.jump_anchor_stamp
                and 0.0 < (stamp - self.jump_anchor_stamp).to_sec()
                <= self.jump_confirm_timeout
                and self._position_distance(position, self.jump_anchor_target)
                <= self.max_target_jump):
            self.jump_anchor_authority = None
            self.jump_anchor_target = None
            self.jump_anchor_stamp = rospy.Time(0)
            return ""
        self.jump_anchor_authority = authority
        self.jump_anchor_target = position
        self.jump_anchor_stamp = stamp
        return "target_jump"

    def _current_inputs_still_authorized_locked(self, now_ros, now_mono,
                                                snapshot_selected):
        selected_reason = self._selected_reason(
            now_ros, now_mono, self.selected,
            self.selected_received_mono, self.selected_order_fault)
        if selected_reason:
            return False
        if (self._authority_metadata(self.selected)
                != self._authority_metadata(snapshot_selected)):
            return False
        if self.selected.target.header.stamp < snapshot_selected.target.header.stamp:
            return False
        odom_reason = self._odom_reason(
            now_ros, now_mono, self.odom,
            self.odom_received_mono, self.odom_order_fault)
        return not odom_reason

    def _publish_valid_locked(self, now_ros, selected, result):
        continuity_reason = self._continuity_reason_locked(selected, result)
        if continuity_reason:
            self._publish_invalid_locked(now_ros, selected, continuity_reason)
            return
        authority = self._authority_metadata(selected)
        self._next_transition_locked(self._valid_authority_key(selected))
        self._next_sequence_locked()
        message = self._base_message_locked(now_ros, selected, True)
        message.manager_epoch = self.manager_epoch
        message.revision = self.revision
        message.sequence = self.sequence
        message.goal_generation = self.goal_generation
        message.state = PlannerGoal.STATE_ACTIVE
        message.valid = True
        message.target_pose = result["target_pose"]
        message.goal_pose = result["goal_pose"]
        message.target_distance = result["target_distance"]
        message.goal_reached = result["goal_reached"]
        message.detail = "standoff_reached" if message.goal_reached else "goal_active"
        self.publisher.publish(message)
        self.last_valid_authority = authority
        self.last_valid_target = self._position_tuple(result["target_pose"])
        self.last_valid_target_stamp = selected.target.header.stamp

    def process_once(self):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            selected = self.selected
            selected_received = self.selected_received_mono
            selected_serial = self.selected_serial
            selected_fault = self.selected_order_fault
            odom = self.odom
            odom_received = self.odom_received_mono
            odom_serial = self.odom_serial
            odom_fault = self.odom_order_fault

        selected_reason = self._selected_reason(
            now_ros, now_mono, selected, selected_received, selected_fault)
        if selected_reason:
            with self.lock:
                if self.shutdown_requested:
                    return
                if selected_serial != self.selected_serial:
                    return
                self._publish_invalid_locked(now_ros, selected, selected_reason)
            return
        odom_reason = self._odom_reason(
            now_ros, now_mono, odom, odom_received, odom_fault)
        if odom_reason:
            with self.lock:
                if self.shutdown_requested:
                    return
                if (selected_serial != self.selected_serial
                        or odom_serial != self.odom_serial):
                    return
                self._publish_invalid_locked(now_ros, selected, odom_reason)
            return

        try:
            result, reason = self._build_goal(selected, odom)
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            result = None
            reason = "tf_unavailable:%s" % type(error).__name__
        except Exception as error:  # tf2 Python bindings may raise TypeError.
            rospy.logerr_throttle(2.0, "Planner goal transform failed: %s", error)
            result = None
            reason = "tf_transform_failed"

        with self.lock:
            if self.shutdown_requested:
                return
            current_now_ros = rospy.Time.now()
            current_now_mono = time.monotonic()
            if result is not None:
                if not self._current_inputs_still_authorized_locked(
                        current_now_ros, current_now_mono, selected):
                    return
                self._publish_valid_locked(current_now_ros, selected, result)
                return
            current_selected_reason = self._selected_reason(
                current_now_ros, current_now_mono, self.selected,
                self.selected_received_mono, self.selected_order_fault)
            if (current_selected_reason
                    or self._authority_metadata(self.selected)
                    != self._authority_metadata(selected)):
                return
            self._publish_invalid_locked(current_now_ros, selected, reason)

    def run_worker(self):
        period = 1.0 / self.rate_hz
        next_publish = time.monotonic()
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            wait_time = max(0.0, next_publish - time.monotonic())
            if self.stop_event.wait(wait_time) or rospy.is_shutdown():
                break
            try:
                self.process_once()
            except Exception as error:
                rospy.logerr("Tracking goal worker failed closed: %s", error)
                with self.lock:
                    if not self.shutdown_requested:
                        try:
                            self._publish_invalid_locked(
                                rospy.Time.now(), self.selected,
                                "internal_error")
                        except Exception as publish_error:
                            rospy.logfatal(
                                "Tracking goal invalid publish failed: %s",
                                publish_error)
                            self.stop_event.set()
                            rospy.signal_shutdown(
                                "tracking goal publisher failed closed")
                            break
            next_publish += period
            now = time.monotonic()
            if next_publish <= now:
                next_publish = now + period

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
        if (self.worker.is_alive()
                and threading.current_thread() is not self.worker):
            self.worker.join(timeout=max(1.0, 2.0 * self.tf_timeout))
        with self.lock:
            try:
                self._publish_invalid_locked(
                    rospy.Time.now(), self.selected, "shutdown")
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise


def main():
    rospy.init_node("tracking_goal_manager_node")
    TrackingGoalManager()
    rospy.spin()


if __name__ == "__main__":
    main()
