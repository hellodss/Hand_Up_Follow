#!/usr/bin/env python3
"""Observe SCAN-Planner in shadow mode without granting motion authority.

The native SCAN closed-loop controller publishes an unstamped Twist.  That
message cannot prove which PlannerGoal or trajectory produced it, so this
node deliberately publishes PlannerCommand with ``valid == false`` and
``has_target == false``.  The velocity is retained only for comparison and
logging.  Accidentally wiring this output to planner_router therefore remains
fail-closed.
"""

import math
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2

from hand_up_follow.msg import PlannerCommand, PlannerGoal, PlannerStatus


MAX_RATE_HZ = 200.0
MAX_RETIRED_GENERATIONS = 64
MAX_COORDINATE_ABS = 1.0e9
MAX_DISTANCE = 1.0e6
MAX_TIMEOUT = 1.0
MAX_FUTURE_TOLERANCE = 0.5
MAX_REVOKE_LATENCY = 0.25
MAX_RAW_LINEAR_SPEED = 100.0
MAX_RAW_ANGULAR_SPEED = 100.0


def finite(*values):
    return all(math.isfinite(float(value)) for value in values)


def number_fingerprint(value):
    number = float(value)
    if math.isnan(number):
        return ("nan",)
    if math.isinf(number):
        return ("inf", 1 if number > 0.0 else -1)
    return ("finite", number)


def stamp_key(header, include_seq=True):
    key = (str(header.frame_id),
           int(header.stamp.secs), int(header.stamp.nsecs))
    return (int(header.seq),) + key if include_seq else key


def pose_key(pose):
    return (
        float(pose.position.x), float(pose.position.y),
        float(pose.position.z), float(pose.orientation.x),
        float(pose.orientation.y), float(pose.orientation.z),
        float(pose.orientation.w))


def pose_fingerprint(pose):
    return tuple(number_fingerprint(value) for value in pose_key(pose))


def goal_fingerprint(message):
    return (
        stamp_key(message.header, include_seq=False),
        stamp_key(message.selection_header),
        stamp_key(message.target_header), int(message.manager_epoch),
        int(message.revision), int(message.sequence),
        int(message.goal_generation), int(message.state), bool(message.valid),
        str(message.policy), int(message.mode), int(message.target_state),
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


def quaternion_valid(quaternion):
    values = (
        quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not finite(*values):
        return False
    norm = math.sqrt(sum(float(value) ** 2 for value in values))
    return 0.99 <= norm <= 1.01


def ros_stamp_reason(header, expected_frame, timeout, future_tolerance):
    if header.frame_id != expected_frame:
        return "frame_mismatch"
    if header.stamp == rospy.Time(0):
        return "zero_stamp"
    age = (rospy.Time.now() - header.stamp).to_sec()
    if not math.isfinite(age):
        return "nonfinite_stamp_age"
    if age < -future_tolerance:
        return "future_stamp"
    if age > timeout:
        return "source_stamp_stale"
    return ""


class ScanShadowMonitorNode:
    def __init__(self):
        self.planning_frame = str(rospy.get_param(
            "~planning_frame", "odom")).strip()
        self.base_frame = str(rospy.get_param(
            "~base_frame", "base_link")).strip()
        self.sensor_type = str(rospy.get_param(
            "~sensor_type", "lidar")).strip().lower()
        self.sensor_frame = str(rospy.get_param(
            "~sensor_frame", "lidar")).strip()
        self.sensor_pose_child_frame = str(rospy.get_param(
            "~sensor_pose_child_frame", self.sensor_frame)).strip()
        self.sensor_pose_sensor_max_skew = float(rospy.get_param(
            "~sensor_pose_sensor_max_skew", 0.10))
        self.goal_timeout = float(rospy.get_param("~goal_timeout", 0.5))
        self.odom_timeout = float(rospy.get_param("~odom_timeout", 0.3))
        self.sensor_timeout = float(rospy.get_param("~sensor_timeout", 0.3))
        self.sensor_pose_timeout = float(rospy.get_param(
            "~sensor_pose_timeout", 0.3))
        self.raw_command_timeout = float(rospy.get_param(
            "~raw_command_timeout", 0.2))
        self.future_tolerance = float(rospy.get_param(
            "~future_stamp_tolerance", 0.1))
        self.rate_hz = float(rospy.get_param("~publish_rate", 10.0))
        self.max_revoke_latency = float(rospy.get_param(
            "~max_revoke_latency", 0.25))
        self.max_raw_linear_speed = float(rospy.get_param(
            "~max_raw_linear_speed", 10.0))
        self.max_raw_angular_speed = float(rospy.get_param(
            "~max_raw_angular_speed", 10.0))
        self.require_sensor = bool(rospy.get_param("~require_sensor", True))
        self.require_sensor_pose = bool(rospy.get_param(
            "~require_sensor_pose", True))
        self.allow_coasting = bool(rospy.get_param(
            "~allow_coasting", False))
        self._validate_configuration()

        self.lock = threading.RLock()
        self.publish_lock = threading.RLock()
        self.stop_event = threading.Event()
        self.shutdown_requested = False

        self.goal = None
        self.goal_fingerprint = None
        self.last_goal_sequence = 0
        self.last_goal_fingerprint = None
        self.current_goal_generation = 0
        self.current_goal_revision = 0
        self.current_goal_semantic_key = None
        self.retired_goal_generations = set()
        self.goal_received_mono = None
        self.current_manager_epoch = 0
        self.retired_manager_epochs = set()
        self.goal_order_fault = ""
        self.goal_message_fault = ""
        self.goal_motion_eligible = False
        self.prerequisites_ready = False
        self.odom = None
        self.odom_received_mono = None
        self.sensor_header = None
        self.sensor_received_mono = None
        self.sensor_pose = None
        self.sensor_pose_received_mono = None
        self.raw_command = None
        self.raw_command_received_mono = None

        self.shadow_publisher = rospy.Publisher(
            "follow/planner/scan_planner/shadow_command",
            PlannerCommand, queue_size=1)
        self.status_publisher = rospy.Publisher(
            "follow/planner/scan_planner/status",
            PlannerStatus, queue_size=1, latch=True)
        self.diagnostics_publisher = rospy.Publisher(
            "follow/scan/diagnostics", DiagnosticArray, queue_size=1)

        self.goal_subscriber = rospy.Subscriber(
            "follow/planner/goal", PlannerGoal, self.on_goal, queue_size=1)
        self.odom_subscriber = rospy.Subscriber(
            "odom", Odometry, self.on_odom, queue_size=1)
        self.sensor_pose_subscriber = rospy.Subscriber(
            "sensor/pose", Odometry, self.on_sensor_pose, queue_size=1)
        if self.sensor_type == "lidar":
            self.sensor_subscriber = rospy.Subscriber(
                "sensor/cloud", PointCloud2, self.on_sensor, queue_size=1)
        else:
            self.sensor_subscriber = rospy.Subscriber(
                "sensor/depth", Image, self.on_sensor, queue_size=1)
        self.raw_subscriber = rospy.Subscriber(
            "follow/scan/raw_cmd_vel", Twist,
            self.on_raw_command, queue_size=1)

        self.worker = threading.Thread(
            target=self.run_worker,
            name="scan_shadow_monitor_wall_worker", daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.worker.start()
        rospy.loginfo(
            "SCAN shadow monitor started (sensor=%s, output is never valid)",
            self.sensor_type)

    def _validate_configuration(self):
        if self.planning_frame != "odom":
            raise rospy.ROSInitException(
                "planning_frame must be odom in Stage 3A")
        if not self.base_frame:
            raise rospy.ROSInitException(
                "base_frame must be non-empty")
        if self.planning_frame == self.base_frame:
            raise rospy.ROSInitException(
                "planning_frame must differ from base_frame")
        if self.sensor_type not in ("lidar", "depth"):
            raise rospy.ROSInitException(
                "sensor_type must be lidar or depth")
        if self.allow_coasting:
            raise rospy.ROSInitException(
                "allow_coasting is unsupported in Stage 3A shadow mode")
        if self.require_sensor and not self.sensor_frame:
            raise rospy.ROSInitException(
                "sensor_frame must be non-empty when sensor input is required")
        if self.require_sensor_pose and not self.sensor_pose_child_frame:
            raise rospy.ROSInitException(
                "sensor_pose_child_frame must be non-empty when pose is required")
        positive = (
            ("goal_timeout", self.goal_timeout),
            ("odom_timeout", self.odom_timeout),
            ("sensor_timeout", self.sensor_timeout),
            ("sensor_pose_timeout", self.sensor_pose_timeout),
            ("raw_command_timeout", self.raw_command_timeout),
            ("publish_rate", self.rate_hz),
            ("max_revoke_latency", self.max_revoke_latency),
            ("max_raw_linear_speed", self.max_raw_linear_speed),
            ("max_raw_angular_speed", self.max_raw_angular_speed))
        for name, value in positive:
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSInitException("%s must be finite and > 0" % name)
        for name, value in (
                ("goal_timeout", self.goal_timeout),
                ("odom_timeout", self.odom_timeout),
                ("sensor_timeout", self.sensor_timeout),
                ("sensor_pose_timeout", self.sensor_pose_timeout),
                ("raw_command_timeout", self.raw_command_timeout)):
            if value > MAX_TIMEOUT:
                raise rospy.ROSInitException(
                    "%s exceeds the Stage-3A safety limit" % name)
        if self.rate_hz > MAX_RATE_HZ:
            raise rospy.ROSInitException("publish_rate exceeds engineering limit")
        if self.max_raw_linear_speed > MAX_RAW_LINEAR_SPEED:
            raise rospy.ROSInitException(
                "max_raw_linear_speed exceeds the engineering limit")
        if self.max_raw_angular_speed > MAX_RAW_ANGULAR_SPEED:
            raise rospy.ROSInitException(
                "max_raw_angular_speed exceeds the engineering limit")
        if not math.isfinite(self.future_tolerance) or self.future_tolerance < 0.0:
            raise rospy.ROSInitException(
                "future_stamp_tolerance must be finite and >= 0")
        if self.future_tolerance > MAX_FUTURE_TOLERANCE:
            raise rospy.ROSInitException(
                "future_stamp_tolerance exceeds the safety limit")
        if (not math.isfinite(self.sensor_pose_sensor_max_skew)
                or self.sensor_pose_sensor_max_skew < 0.0):
            raise rospy.ROSInitException(
                "sensor_pose_sensor_max_skew must be finite and >= 0")
        if self.max_revoke_latency > MAX_REVOKE_LATENCY:
            raise rospy.ROSInitException(
                "max_revoke_latency exceeds the Stage-3A safety limit")
        if 1.0 / self.rate_hz > self.max_revoke_latency:
            raise rospy.ROSInitException(
                "publish_rate cannot satisfy max_revoke_latency")

    def _retire_epoch_locked(self, epoch):
        if not epoch:
            return
        self.retired_manager_epochs.add(epoch)

    def _clear_raw_locked(self):
        self.raw_command = None
        self.raw_command_received_mono = None

    @staticmethod
    def _receipt_gap(previous_received_mono, now_mono, timeout):
        return (previous_received_mono is None
                or now_mono - previous_received_mono > timeout)

    def _clear_goal_locked(self, reason):
        self.goal = None
        self.goal_fingerprint = None
        self.goal_received_mono = None
        self.goal_order_fault = reason
        self.goal_message_fault = ""
        self.goal_motion_eligible = False
        self.prerequisites_ready = False
        self._clear_raw_locked()

    def on_goal(self, message):
        now_mono = time.monotonic()
        epoch = int(message.manager_epoch)
        sequence = int(message.sequence)
        fingerprint = goal_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            previous_received_mono = self.goal_received_mono
            if epoch == 0 or sequence == 0:
                self._clear_goal_locked("goal_authority_zero")
                return
            if epoch in self.retired_manager_epochs:
                self._clear_goal_locked("retired_manager_epoch_replay")
                return
            if self.current_manager_epoch and epoch != self.current_manager_epoch:
                self._retire_epoch_locked(self.current_manager_epoch)
                self.current_manager_epoch = epoch
                self.goal = None
                self.goal_fingerprint = None
                self.last_goal_sequence = 0
                self.last_goal_fingerprint = None
                self.current_goal_generation = 0
                self.current_goal_revision = 0
                self.current_goal_semantic_key = None
                self.retired_goal_generations.clear()
                self.goal_received_mono = None
                self.goal_message_fault = ""
                self.goal_motion_eligible = False
                self.prerequisites_ready = False
                self._clear_raw_locked()
            elif not self.current_manager_epoch:
                self.current_manager_epoch = epoch
                self._clear_raw_locked()

            if sequence < self.last_goal_sequence:
                self._clear_goal_locked("goal_sequence_rollback")
                return
            if sequence == self.last_goal_sequence:
                if fingerprint != self.last_goal_fingerprint:
                    self._clear_goal_locked("goal_sequence_conflict")
                return

            # A rejected high sequence cannot later be reused with a different
            # payload to bypass equal-sequence immutability.
            self.last_goal_sequence = sequence
            self.last_goal_fingerprint = fingerprint

            if int(message.revision) == 0:
                self._clear_goal_locked("goal_revision_zero")
                return
            if int(message.goal_generation) == 0:
                self._clear_goal_locked("goal_generation_zero")
                return
            if message.state not in (
                    PlannerGoal.STATE_INVALID, PlannerGoal.STATE_ACTIVE):
                self._clear_goal_locked("goal_state_invalid")
                return
            if bool(message.valid) != (
                    message.state == PlannerGoal.STATE_ACTIVE):
                self._clear_goal_locked("goal_state_valid_mismatch")
                return

            generation = int(message.goal_generation)
            revision = int(message.revision)
            semantic_key = goal_semantic_key(message)
            generation_changed = generation != self.current_goal_generation
            if generation_changed:
                # Native Twist has no generation or trajectory token. Require
                # a command received strictly after every authority change,
                # including the first accepted goal in a process.
                self._clear_raw_locked()
            if (generation in self.retired_goal_generations
                    and generation != self.current_goal_generation):
                self._clear_goal_locked("retired_goal_generation_replay")
                return
            if self.current_goal_generation:
                if generation == self.current_goal_generation:
                    if (revision != self.current_goal_revision
                            or semantic_key != self.current_goal_semantic_key):
                        self._clear_goal_locked(
                            "goal_generation_semantic_conflict")
                        return
                else:
                    if revision <= self.current_goal_revision:
                        self._clear_goal_locked("goal_revision_rollback")
                        return
                    if (len(self.retired_goal_generations)
                            >= MAX_RETIRED_GENERATIONS):
                        self.retired_goal_generations.pop()
                    self.retired_goal_generations.add(
                        self.current_goal_generation)

            self.goal = message
            self.goal_fingerprint = fingerprint
            self.current_goal_generation = generation
            self.current_goal_revision = revision
            self.current_goal_semantic_key = semantic_key
            self.goal_received_mono = now_mono
            self.goal_order_fault = ""
            self.goal_message_fault = ""
            goal_reason = self._goal_reason(now_mono)
            # Match the bridge: an envelope rejected at receipt remains
            # rejected until a strictly newer PlannerGoal sequence arrives.
            # In particular, a future-stamped goal cannot become active merely
            # because ROS time later catches up with its old payload.
            if goal_reason:
                self.goal_message_fault = goal_reason
            motion_eligible = not goal_reason
            if (motion_eligible != self.goal_motion_eligible
                    or self._receipt_gap(
                        previous_received_mono, now_mono,
                        self.goal_timeout)):
                # A stop/revoke observation is an authority barrier. A later
                # recovery must see a new native Twist rather than reusing a
                # command produced before the barrier.
                self._clear_raw_locked()
            self.goal_motion_eligible = motion_eligible

    def on_odom(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            now_mono = time.monotonic()
            gap = self._receipt_gap(
                self.odom_received_mono, now_mono, self.odom_timeout)
            self.odom = message
            self.odom_received_mono = now_mono
            if gap or self._odom_reason(now_mono):
                self._clear_raw_locked()

    def on_sensor(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            now_mono = time.monotonic()
            gap = self._receipt_gap(
                self.sensor_received_mono, now_mono, self.sensor_timeout)
            self.sensor_header = message.header
            self.sensor_received_mono = now_mono
            if (self.require_sensor
                    and (gap or self._sensor_reason(now_mono)
                         or self._sensor_pair_reason())):
                self._clear_raw_locked()

    def on_sensor_pose(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            now_mono = time.monotonic()
            gap = self._receipt_gap(
                self.sensor_pose_received_mono, now_mono,
                self.sensor_pose_timeout)
            self.sensor_pose = message
            self.sensor_pose_received_mono = now_mono
            if (self.require_sensor_pose
                    and (gap or self._sensor_pose_reason(now_mono)
                         or self._sensor_pair_reason())):
                self._clear_raw_locked()

    def on_raw_command(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            now_mono = time.monotonic()
            prerequisite_reason = self._first_reason(
                self._goal_reason(now_mono),
                self._odom_reason(now_mono),
                self._sensor_pose_reason(now_mono),
                self._sensor_reason(now_mono),
                self._sensor_pair_reason())
            if prerequisite_reason:
                self._clear_raw_locked()
                return
            self.raw_command = message
            self.raw_command_received_mono = now_mono

    def _goal_reason(self, now_mono):
        if self.goal_order_fault:
            return self.goal_order_fault
        if self.goal_message_fault:
            return self.goal_message_fault
        if self.goal is None or self.goal_received_mono is None:
            return "no_goal"
        receipt_age = now_mono - self.goal_received_mono
        if receipt_age < 0.0 or receipt_age > self.goal_timeout:
            return "goal_receipt_stale"
        message = self.goal
        if (int(message.manager_epoch) == 0
                or int(message.revision) == 0
                or int(message.sequence) == 0
                or int(message.goal_generation) == 0):
            return "goal_authority_zero"
        reason = ros_stamp_reason(
            message.header, self.planning_frame,
            self.goal_timeout, self.future_tolerance)
        if reason:
            return "goal_" + reason
        if not message.valid:
            return "goal_invalid"
        if message.mode not in (
                PlannerGoal.MODE_IDLE, PlannerGoal.MODE_FOLLOW,
                PlannerGoal.MODE_APPROACH, PlannerGoal.MODE_HOLD,
                PlannerGoal.MODE_ACTION):
            return "goal_mode_unknown"
        if message.mode not in (PlannerGoal.MODE_FOLLOW,
                                PlannerGoal.MODE_APPROACH):
            return "goal_mode_inactive"
        if message.target_state not in (
                PlannerGoal.TARGET_NONE, PlannerGoal.TARGET_TRACKED,
                PlannerGoal.TARGET_COASTING):
            return "goal_target_state_unknown"
        if message.target_state != PlannerGoal.TARGET_TRACKED:
            return "goal_target_state_invalid"
        if message.target_source not in (
                PlannerGoal.SOURCE_VISUAL_RANGE, PlannerGoal.SOURCE_UWB):
            return "goal_target_source_invalid"
        if (message.mode == PlannerGoal.MODE_APPROACH
                and message.target_source != PlannerGoal.SOURCE_VISUAL_RANGE):
            return "goal_control_profile_invalid"
        if int(message.target_track_id) == 0 or not message.policy:
            return "goal_target_authority_invalid"
        if (message.mode == PlannerGoal.MODE_APPROACH
                and (int(message.task_id) == 0
                     or int(message.task_revision) == 0)):
            return "goal_task_authority_invalid"
        if (message.header.stamp != message.target_header.stamp
                or not message.target_header.frame_id
                or not message.selection_header.frame_id
                or (message.target_header.frame_id
                    != message.selection_header.frame_id)):
            return "goal_source_header_mismatch"
        reason = ros_stamp_reason(
            message.selection_header, message.selection_header.frame_id,
            self.goal_timeout, self.future_tolerance)
        if reason:
            return "goal_selection_" + reason
        reason = ros_stamp_reason(
            message.target_header, message.target_header.frame_id,
            self.goal_timeout, self.future_tolerance)
        if reason:
            return "goal_target_" + reason
        values = pose_key(message.goal_pose) + pose_key(message.target_pose) + (
            float(message.standoff_distance), float(message.target_distance),
            float(message.position_variance),
            float(message.target_confidence))
        if not finite(*values):
            return "goal_nonfinite"
        positions = (
            float(message.target_pose.position.x),
            float(message.target_pose.position.y),
            float(message.target_pose.position.z),
            float(message.goal_pose.position.x),
            float(message.goal_pose.position.y),
            float(message.goal_pose.position.z))
        if any(abs(value) > MAX_COORDINATE_ABS for value in positions):
            return "goal_coordinate_out_of_range"
        if (not quaternion_valid(message.goal_pose.orientation)
                or not quaternion_valid(message.target_pose.orientation)):
            return "goal_quaternion_invalid"
        if (float(message.standoff_distance) < 0.0
                or float(message.standoff_distance) > MAX_DISTANCE
                or float(message.target_distance) < 0.0
                or float(message.target_distance) > MAX_DISTANCE
                or float(message.position_variance) < 0.0
                or (float(message.position_variance)
                    > MAX_DISTANCE * MAX_DISTANCE)
                or not 0.0 <= float(message.target_confidence) <= 1.0):
            return "goal_scalar_invalid"
        if message.goal_reached:
            return "goal_reached"
        return ""

    def _odom_reason(self, now_mono):
        if self.odom is None or self.odom_received_mono is None:
            return "no_odom"
        receipt_age = now_mono - self.odom_received_mono
        if receipt_age < 0.0 or receipt_age > self.odom_timeout:
            return "odom_receipt_stale"
        message = self.odom
        reason = ros_stamp_reason(
            message.header, self.planning_frame,
            self.odom_timeout, self.future_tolerance)
        if reason:
            return "odom_" + reason
        if message.child_frame_id != self.base_frame:
            return "odom_child_frame_mismatch"
        pose = message.pose.pose
        twist = message.twist.twist
        values = pose_key(pose) + (
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)
        if not finite(*values):
            return "odom_nonfinite"
        if not quaternion_valid(pose.orientation):
            return "odom_quaternion_invalid"
        if not finite(*(tuple(message.pose.covariance)
                        + tuple(message.twist.covariance))):
            return "odom_covariance_nonfinite"
        return ""

    def _sensor_reason(self, now_mono):
        if not self.require_sensor:
            return ""
        if self.sensor_header is None or self.sensor_received_mono is None:
            return "no_sensor"
        receipt_age = now_mono - self.sensor_received_mono
        if receipt_age < 0.0 or receipt_age > self.sensor_timeout:
            return "sensor_receipt_stale"
        expected_frame = self.sensor_frame or self.sensor_header.frame_id
        if not expected_frame:
            return "sensor_frame_empty"
        reason = ros_stamp_reason(
            self.sensor_header, expected_frame,
            self.sensor_timeout, self.future_tolerance)
        if reason:
            return "sensor_" + reason
        return ""

    def _sensor_pose_reason(self, now_mono):
        if not self.require_sensor_pose:
            return ""
        if self.sensor_pose is None or self.sensor_pose_received_mono is None:
            return "no_sensor_pose"
        receipt_age = now_mono - self.sensor_pose_received_mono
        if receipt_age < 0.0 or receipt_age > self.sensor_pose_timeout:
            return "sensor_pose_receipt_stale"
        message = self.sensor_pose
        reason = ros_stamp_reason(
            message.header, self.planning_frame,
            self.sensor_pose_timeout, self.future_tolerance)
        if reason:
            return "sensor_pose_" + reason
        if message.child_frame_id != self.sensor_pose_child_frame:
            return "sensor_pose_child_frame_mismatch"
        pose = message.pose.pose
        twist = message.twist.twist
        values = pose_key(pose) + (
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)
        if not finite(*values):
            return "sensor_pose_nonfinite"
        if not quaternion_valid(pose.orientation):
            return "sensor_pose_quaternion_invalid"
        if not finite(*(tuple(message.pose.covariance)
                        + tuple(message.twist.covariance))):
            return "sensor_pose_covariance_nonfinite"
        return ""

    def _sensor_pair_reason(self):
        if not self.require_sensor or not self.require_sensor_pose:
            return ""
        if self.sensor_header is None or self.sensor_pose is None:
            return ""
        skew = abs((self.sensor_header.stamp
                    - self.sensor_pose.header.stamp).to_sec())
        if not math.isfinite(skew):
            return "sensor_pose_measurement_skew_nonfinite"
        if skew > self.sensor_pose_sensor_max_skew:
            return "sensor_pose_measurement_skew"
        return ""

    def _raw_reason(self, now_mono):
        if self.raw_command is None or self.raw_command_received_mono is None:
            return "no_raw_command"
        receipt_age = now_mono - self.raw_command_received_mono
        if receipt_age < 0.0 or receipt_age > self.raw_command_timeout:
            return "raw_command_stale"
        message = self.raw_command
        if not finite(
                message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z):
            return "raw_command_nonfinite"
        if max(abs(float(message.linear.x)),
               abs(float(message.linear.y)),
               abs(float(message.linear.z))) > self.max_raw_linear_speed:
            return "raw_command_linear_out_of_range"
        if max(abs(float(message.angular.x)),
               abs(float(message.angular.y)),
               abs(float(message.angular.z))) > self.max_raw_angular_speed:
            return "raw_command_angular_out_of_range"
        return ""

    @staticmethod
    def _first_reason(*reasons):
        for reason in reasons:
            if reason:
                return reason
        return ""

    @staticmethod
    def _reason_state(reason, ready):
        if ready:
            return PlannerStatus.STATE_STOPPED
        if reason in (
                "goal_invalid", "goal_reached", "goal_mode_inactive",
                "goal_target_state_invalid"):
            return PlannerStatus.STATE_STOPPED
        if reason in (
                "no_goal", "no_odom", "no_sensor", "no_sensor_pose",
                "no_raw_command"):
            return PlannerStatus.STATE_WAITING
        stale_tokens = (
            "stale", "receipt_stale", "source_stamp_stale")
        if any(token in reason for token in stale_tokens):
            return PlannerStatus.STATE_STALE
        return PlannerStatus.STATE_REJECTED

    def _snapshot_locked(self, now_mono):
        goal_reason = self._goal_reason(now_mono)
        odom_reason = self._odom_reason(now_mono)
        sensor_reason = self._sensor_reason(now_mono)
        sensor_pose_reason = self._sensor_pose_reason(now_mono)
        sensor_pair_reason = self._sensor_pair_reason()
        prereq_reason = self._first_reason(
            goal_reason, odom_reason, sensor_pose_reason,
            sensor_reason, sensor_pair_reason)
        prerequisites_ready = not prereq_reason
        if prerequisites_ready != self.prerequisites_ready:
            # A native Twist is only comparable if it arrived after all
            # prerequisite streams entered the current ready interval.
            self._clear_raw_locked()
        self.prerequisites_ready = prerequisites_ready
        self.goal_motion_eligible = not goal_reason
        raw_reason = self._raw_reason(now_mono)
        reason = self._first_reason(
            prereq_reason, raw_reason)
        ready = not reason
        detail = ("shadow_only:ready_unbound_raw_twist"
                  if ready else "shadow_only:" + reason)

        command = PlannerCommand()
        command.header.stamp = rospy.Time.now()
        command.header.frame_id = self.base_frame
        command.backend = "scan_planner"
        # Native Twist carries no goal or trajectory token. Never attach the
        # latest goal capability to an unprovable raw command.
        command.goal_generation = 0
        command.valid = False
        command.mode = (
            int(self.goal.mode) if self.goal is not None
            else PlannerCommand.MODE_IDLE)
        command.has_target = False
        command.target_state = (
            int(self.goal.target_state) if self.goal is not None
            else PlannerCommand.TARGET_NONE)
        raw_fresh = ready and self.raw_command is not None and not raw_reason
        if raw_fresh:
            command.vx = float(self.raw_command.linear.x)
            command.vy = float(self.raw_command.linear.y)
            command.wz = float(self.raw_command.angular.z)
        command.detail = detail

        status = PlannerStatus()
        status.header.stamp = command.header.stamp
        status.header.frame_id = self.base_frame
        status.active_backend = "direct_p"
        status.shadow_backend = "scan_planner"
        status.selected_backend = "direct_p"
        status.expected_goal_generation = (
            int(self.goal.goal_generation) if self.goal is not None else 0)
        status.accepted_goal_generation = 0
        status.state = self._reason_state(reason, ready)
        status.active = False
        status.command_fresh = not raw_reason
        status.command_valid = False
        status.command_age = (
            -1.0 if self.raw_command_received_mono is None else
            min(1000000.0, max(
                0.0, now_mono - self.raw_command_received_mono)))
        status.source_age = (
            -1.0 if self.goal_received_mono is None else
            min(1000000.0, max(
                0.0, now_mono - self.goal_received_mono)))
        status.detail = detail

        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = command.header.stamp
        diagnostic = DiagnosticStatus()
        diagnostic.name = "hand_up_follow_scan_adapter/shadow_monitor"
        diagnostic.hardware_id = "scan_planner"
        diagnostic.level = (
            DiagnosticStatus.OK
            if ready or reason == "goal_reached" else
            DiagnosticStatus.ERROR
            if status.state == PlannerStatus.STATE_REJECTED else
            DiagnosticStatus.WARN)
        diagnostic.message = detail
        diagnostic.values = [
            KeyValue("motion_authority", "false"),
            KeyValue("manager_epoch", str(
                int(self.goal.manager_epoch) if self.goal is not None else 0)),
            KeyValue("goal_generation", str(
                int(self.goal.goal_generation) if self.goal is not None else 0)),
            KeyValue("goal_reason", goal_reason or "ok"),
            KeyValue("odom_reason", odom_reason or "ok"),
            KeyValue("sensor_reason", sensor_reason or "ok"),
            KeyValue("sensor_pose_reason", sensor_pose_reason or "ok"),
            KeyValue("sensor_pair_reason", sensor_pair_reason or "ok"),
            KeyValue("raw_command_reason", raw_reason or "ok"),
            KeyValue("raw_vx", "%.6f" % float(command.vx)),
            KeyValue("raw_vy", "%.6f" % float(command.vy)),
            KeyValue("raw_wz", "%.6f" % float(command.wz))]
        diagnostics.status.append(diagnostic)
        return command, status, diagnostics

    def publish_snapshot(self):
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            command, status, diagnostics = self._snapshot_locked(now_mono)
        with self.publish_lock:
            if self.shutdown_requested:
                return
            self.shadow_publisher.publish(command)
            self.status_publisher.publish(status)
            self.diagnostics_publisher.publish(diagnostics)

    def run_worker(self):
        period = 1.0 / self.rate_hz
        while (not self.stop_event.wait(period)
               and not rospy.is_shutdown()):
            try:
                self.publish_snapshot()
            except rospy.ROSException:
                if not (self.shutdown_requested or rospy.is_shutdown()):
                    raise
            except Exception as exc:  # Fail closed; keep diagnostics alive.
                rospy.logerr_throttle(
                    1.0, "SCAN shadow monitor publish failed: %s", exc)

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
        if (self.worker.is_alive()
                and threading.current_thread() is not self.worker):
            self.worker.join(timeout=1.0)
        command = PlannerCommand()
        command.header.stamp = rospy.Time.now()
        command.header.frame_id = self.base_frame
        command.backend = "scan_planner"
        command.valid = False
        command.mode = PlannerCommand.MODE_IDLE
        command.has_target = False
        command.target_state = PlannerCommand.TARGET_NONE
        command.detail = "shadow_only:shutdown"
        with self.publish_lock:
            try:
                self.shadow_publisher.publish(command)
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise


def main():
    rospy.init_node("scan_shadow_monitor_node")
    ScanShadowMonitorNode()
    rospy.spin()


if __name__ == "__main__":
    main()
