#!/usr/bin/env python3
"""Fail-closed SE(2) tracker for explicitly bound SCAN trajectories.

This node is the only Phase-3C component that creates a scan_planner
PlannerCommand.  It never publishes Twist.  Motion candidates require an
exact PlannerGoal + ScanPlannerStatus + ScanTrajectory token match and fresh
wall-time leases; any fault clears the trajectory and publishes zero/invalid.
"""

import copy
import math
import secrets
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool

from hand_up_follow.msg import PlannerCommand, PlannerGoal
from hand_up_follow_scan_adapter.msg import (
    ScanGoal, ScanPlannerStatus, ScanTrajectory)


MAX_RATE_HZ = 200.0
MAX_TIMEOUT = 1.0
MAX_FUTURE_TOLERANCE = 0.5
MAX_REVOKE_LATENCY = 0.25
MAX_DURATION = 120.0
MAX_POINTS = 16384
MAX_COORDINATE = 1.0e9
MAX_LINEAR_SPEED = 2.0
MAX_ANGULAR_SPEED = 4.0
MAX_LINEAR_ACCEL = 20.0
MAX_ANGULAR_ACCEL = 40.0
MAX_RETIRED = 128
EPSILON = 1.0e-9


def finite(values):
    return all(math.isfinite(float(value)) for value in values)


def number_key(value):
    value = float(value)
    if math.isnan(value):
        return ("nan",)
    if math.isinf(value):
        return ("inf", 1 if value > 0.0 else -1)
    return ("finite", value)


def header_key(header, include_seq=False):
    value = (int(header.stamp.secs), int(header.stamp.nsecs), header.frame_id)
    return ((int(header.seq),) + value) if include_seq else value


def pose_key(pose):
    return tuple(number_key(value) for value in (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y,
        pose.orientation.z, pose.orientation.w))


def point_key(point):
    return tuple(number_key(value) for value in (
        point.x, point.y, point.z))


def boolean_param(name, default):
    value = rospy.get_param(name, default)
    if not isinstance(value, bool):
        raise rospy.ROSInitException("%s must be a boolean" % name)
    return value


def goal_fingerprint(message):
    return (
        header_key(message.header), header_key(message.selection_header, True),
        header_key(message.target_header, True), int(message.manager_epoch),
        int(message.revision), int(message.sequence),
        int(message.goal_generation), int(message.state), bool(message.valid),
        message.policy, int(message.mode), int(message.target_state),
        int(message.target_source), int(message.target_track_id),
        int(message.task_id), int(message.task_revision),
        pose_key(message.target_pose), pose_key(message.goal_pose),
        number_key(message.standoff_distance),
        number_key(message.target_distance),
        number_key(message.position_variance),
        number_key(message.target_confidence), bool(message.goal_reached),
        message.detail)


def goal_semantic_key(message):
    return (
        bool(message.valid), int(message.state), message.policy,
        int(message.mode), int(message.target_state),
        int(message.target_source), int(message.target_track_id),
        int(message.task_id), int(message.task_revision))


def status_fingerprint(message):
    return (
        header_key(message.header), int(message.planner_epoch),
        int(message.sequence), int(message.adapter_epoch),
        int(message.scan_goal_sequence), int(message.manager_epoch),
        int(message.goal_revision), int(message.bound_goal_sequence),
        int(message.goal_generation), int(message.trajectory_sequence),
        int(message.native_trajectory_id), int(message.state),
        bool(message.valid), bool(message.goal_active),
        bool(message.trajectory_active), bool(message.odom_fresh),
        bool(message.sensor_fresh), message.detail)


def dispatch_fingerprint(message):
    return (
        header_key(message.header), int(message.adapter_epoch),
        int(message.sequence), int(message.operation),
        goal_fingerprint(message.goal), message.detail)


def trajectory_fingerprint(message):
    return (
        header_key(message.header), int(message.planner_epoch),
        int(message.trajectory_sequence), int(message.native_trajectory_id),
        int(message.adapter_epoch), int(message.scan_goal_sequence),
        int(message.manager_epoch), int(message.goal_revision),
        int(message.bound_goal_sequence), int(message.goal_generation),
        bool(message.valid), int(message.order),
        (int(message.duration.secs), int(message.duration.nsecs)),
        tuple(number_key(value) for value in message.knots),
        tuple(point_key(point) for point in message.control_points),
        tuple(number_key(value) for value in message.yaw_points),
        number_key(message.yaw_dt), message.detail)


def odom_fingerprint(message):
    pose = message.pose.pose
    twist = message.twist.twist
    return (
        header_key(message.header), message.child_frame_id, pose_key(pose),
        tuple(number_key(value) for value in (
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)))


def quaternion_reason(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not finite(values):
        return "quaternion_nonfinite"
    norm = math.hypot(*(float(value) for value in values))
    return "" if 0.99 <= norm <= 1.01 else "quaternion_not_unit"


def rpy_from_quaternion(quaternion):
    x, y, z, w = (float(quaternion.x), float(quaternion.y),
                  float(quaternion.z), float(quaternion.w))
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    pitch_term = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_term)
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def de_boor(points, knots, degree, parameter):
    final_index = len(points) - 1
    lower = float(knots[degree])
    upper = float(knots[len(knots) - degree - 1])
    bounded = min(max(float(parameter), lower), upper)
    span = degree
    while span < final_index and float(knots[span + 1]) <= bounded:
        span += 1
    if bounded >= upper:
        span = final_index
    work = [list(points[span - degree + index])
            for index in range(degree + 1)]
    for level in range(1, degree + 1):
        for index in range(degree, level - 1, -1):
            left = index + span - degree
            right = index + 1 + span - level
            denominator = float(knots[right]) - float(knots[left])
            if not math.isfinite(denominator) or denominator <= 0.0:
                raise ValueError("knot_denominator_invalid")
            alpha = (bounded - float(knots[left])) / denominator
            work[index] = [
                (1.0 - alpha) * work[index - 1][axis]
                + alpha * work[index][axis]
                for axis in range(3)]
    result = tuple(work[degree])
    if not finite(result):
        raise ValueError("spline_sample_nonfinite")
    return result


def derivative_curve(points, knots, degree):
    if degree <= 0 or len(points) < 2:
        return [], [], 0
    derived = []
    for index in range(len(points) - 1):
        denominator = float(knots[index + degree + 1]) - float(knots[index + 1])
        if not math.isfinite(denominator) or denominator <= 0.0:
            raise ValueError("derivative_knot_denominator_invalid")
        derived.append(tuple(
            degree * (float(points[index + 1][axis])
                      - float(points[index][axis])) / denominator
            for axis in range(3)))
    return derived, list(knots[1:-1]), degree - 1


class ScanTrajectoryTrackerNode:
    MOTION_MODES = (PlannerGoal.MODE_FOLLOW, PlannerGoal.MODE_APPROACH)
    MOTION_PROFILES = (
        (PlannerGoal.MODE_FOLLOW, PlannerGoal.SOURCE_VISUAL_RANGE),
        (PlannerGoal.MODE_FOLLOW, PlannerGoal.SOURCE_UWB),
        (PlannerGoal.MODE_APPROACH, PlannerGoal.SOURCE_VISUAL_RANGE),
    )

    def __init__(self):
        get = rospy.get_param
        self.planning_frame = str(get("~planning_frame", "odom")).strip()
        self.base_frame = str(get("~base_frame", "base_link")).strip()
        self.command_frame = str(get("~command_frame", "base_link")).strip()
        self.goal_timeout = float(get("~goal_timeout", 0.5))
        self.dispatch_timeout = float(get("~dispatch_timeout", 0.35))
        self.status_timeout = float(get("~planner_status_timeout", 0.3))
        self.odom_timeout = float(get("~odom_timeout", 0.3))
        self.future_tolerance = float(get("~future_stamp_tolerance", 0.1))
        self.control_rate = float(get("~control_rate", 50.0))
        self.max_revoke_latency = float(get("~max_revoke_latency", 0.25))
        self.expiry_grace = float(get("~trajectory_expiry_grace", 0.2))
        self.max_duration = float(get("~max_trajectory_duration", 30.0))
        self.max_coordinate_abs = float(get(
            "~max_trajectory_coordinate_abs", 1.0e6))
        self.max_control_points = int(get("~max_control_points", 4096))
        self.duration_tolerance = float(get("~duration_tolerance", 0.001))
        self.max_trajectory_speed = float(get("~max_trajectory_speed", 1.0))
        self.max_trajectory_acceleration = float(get(
            "~max_trajectory_acceleration", 2.0))
        self.lookahead = float(get("~lookahead_time", 0.5))
        self.kp_position = float(get("~kp_position", 0.8))
        self.kp_yaw = float(get("~kp_yaw", 1.5))
        self.heading_threshold = float(get("~heading_error_threshold", 0.8))
        self.max_freeze_duration = float(get(
            "~max_heading_freeze_duration", 1.0))
        self.finish_distance = float(get("~finish_distance", 0.15))
        self.max_tracking_error = float(get("~max_tracking_error", 1.0))
        self.max_vertical_error = float(get("~max_vertical_error", 0.5))
        self.max_tilt = float(get("~max_tilt", 0.75))
        self.max_vx = float(get("~max_vx", 0.25))
        self.max_vy = float(get("~max_vy", 0.15))
        self.max_wz = float(get("~max_wz", 0.60))
        self.max_planar_speed = float(get("~max_planar_speed", 0.30))
        self.max_accel_vx = float(get("~max_accel_vx", 0.40))
        self.max_accel_vy = float(get("~max_accel_vy", 0.30))
        self.max_accel_wz = float(get("~max_accel_wz", 1.20))
        self.allow_reverse = boolean_param("~allow_reverse", False)
        self.require_sensor = boolean_param("~require_sensor", False)
        self.require_sensor_pose = boolean_param(
            "~require_sensor_pose", False)
        self.sensor_type = str(get("~sensor_type", "lidar")).strip()
        self.sensor_frame = str(get("~sensor_frame", "lidar")).strip()
        self.sensor_pose_child = str(get(
            "~sensor_pose_child_frame", self.sensor_frame)).strip()
        self.sensor_timeout = float(get("~sensor_timeout", 0.3))
        self.sensor_pose_timeout = float(get("~sensor_pose_timeout", 0.3))
        self.sensor_skew = float(get("~sensor_pose_sensor_max_skew", 0.1))
        self._validate_configuration()

        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.shutdown_requested = False
        self.backend_epoch = secrets.randbits(64) or 1
        self.command_sequence = 0

        self.goal = None
        self.goal_received_mono = None
        self.manager_epoch = 0
        self.goal_revision = 0
        self.goal_generation = 0
        self.goal_semantic = None
        self.last_goal_sequence = 0
        self.last_goal_fingerprint = None
        self.retired_manager_epochs = []
        self.retired_goal_generations = []
        self.goal_fault = ""
        self.goal_gap = True
        self.minimum_bound_goal_sequence = 1

        self.dispatch = None
        self.dispatch_received_mono = None
        self.adapter_epoch = 0
        self.last_dispatch_sequence = 0
        self.last_dispatch_fingerprint = None
        self.retired_adapter_epochs = []
        self.dispatch_fault = ""

        self.status = None
        self.status_received_mono = None
        self.planner_epoch = 0
        self.last_status_sequence = 0
        self.last_status_fingerprint = None
        self.retired_planner_epochs = []
        self.status_fault = ""

        self.trajectory = None
        self.trajectory_received_mono = None
        self.trajectory_points = None
        self.trajectory_knots = None
        self.velocity_points = None
        self.velocity_knots = None
        self.accel_points = None
        self.accel_knots = None
        self.last_trajectory_sequence = 0
        self.last_trajectory_fingerprint = None
        self.trajectory_order_epoch = 0
        self.trajectory_orders = {}
        self.local_trajectory_sequence = 0
        self.active_trajectory_sequence = 0
        self.trajectory_fault = ""
        self.execution_elapsed = 0.0
        self.last_step_mono = time.monotonic()
        self.freeze_started_mono = None
        self.was_frozen = False

        self.odom = None
        self.odom_received_mono = None
        self.last_odom_stamp = rospy.Time(0)
        self.last_odom_fingerprint = None
        self.odom_fault = ""
        self.sensor_header = None
        self.sensor_received_mono = None
        self.last_sensor_stamp = rospy.Time(0)
        self.last_sensor_frame = ""
        self.sensor_pose = None
        self.sensor_pose_received_mono = None
        self.last_sensor_pose_stamp = rospy.Time(0)
        self.last_sensor_pose_fingerprint = None

        self.output_vx = 0.0
        self.output_vy = 0.0
        self.output_wz = 0.0
        self.last_control_mono = time.monotonic()

        self.command_publisher = rospy.Publisher(
            "follow/planner/scan_planner/command", PlannerCommand,
            queue_size=1)
        self.frozen_publisher = rospy.Publisher(
            "follow/scan/planning/execution_frozen", Bool, queue_size=1)
        self.diagnostics_publisher = rospy.Publisher(
            "follow/scan/candidate/diagnostics", DiagnosticArray,
            queue_size=1, latch=True)
        self.goal_subscriber = rospy.Subscriber(
            "follow/planner/goal", PlannerGoal, self.on_goal, queue_size=1)
        self.dispatch_subscriber = rospy.Subscriber(
            "follow/scan/authority_goal", ScanGoal, self.on_dispatch,
            queue_size=1)
        self.status_subscriber = rospy.Subscriber(
            "follow/scan/planning/authority_status", ScanPlannerStatus,
            self.on_status, queue_size=1)
        self.trajectory_subscriber = rospy.Subscriber(
            "follow/scan/planning/bound_trajectory", ScanTrajectory,
            self.on_trajectory, queue_size=1)
        self.odom_subscriber = rospy.Subscriber(
            "odom", Odometry, self.on_odom, queue_size=1)
        self.sensor_pose_subscriber = None
        self.sensor_subscriber = None
        if self.require_sensor_pose:
            self.sensor_pose_subscriber = rospy.Subscriber(
                "sensor/pose", Odometry, self.on_sensor_pose, queue_size=1)
        if self.require_sensor and self.sensor_type == "depth":
            self.sensor_subscriber = rospy.Subscriber(
                "sensor/depth", Image, self.on_sensor, queue_size=1)
        elif self.require_sensor:
            self.sensor_subscriber = rospy.Subscriber(
                "sensor/cloud", PointCloud2, self.on_sensor, queue_size=1)

        rospy.on_shutdown(self.shutdown)
        self.worker = threading.Thread(
            target=self.run_worker, name="scan_candidate_wall_worker",
            daemon=True)
        self.worker.start()

    def _validate_configuration(self):
        if (self.planning_frame != "odom" or not self.base_frame
                or self.command_frame != self.base_frame):
            raise rospy.ROSInitException("candidate frames must be odom/base_link")
        if self.sensor_type not in ("lidar", "depth"):
            raise rospy.ROSInitException("sensor_type must be lidar or depth")
        positive = {
            "goal_timeout": self.goal_timeout,
            "dispatch_timeout": self.dispatch_timeout,
            "planner_status_timeout": self.status_timeout,
            "odom_timeout": self.odom_timeout,
            "control_rate": self.control_rate,
            "max_revoke_latency": self.max_revoke_latency,
            "max_trajectory_duration": self.max_duration,
            "max_trajectory_coordinate_abs": self.max_coordinate_abs,
            "max_trajectory_speed": self.max_trajectory_speed,
            "max_trajectory_acceleration": self.max_trajectory_acceleration,
            "lookahead_time": self.lookahead,
            "kp_position": self.kp_position,
            "kp_yaw": self.kp_yaw,
            "heading_error_threshold": self.heading_threshold,
            "max_heading_freeze_duration": self.max_freeze_duration,
            "finish_distance": self.finish_distance,
            "max_tracking_error": self.max_tracking_error,
            "max_vertical_error": self.max_vertical_error,
            "max_tilt": self.max_tilt,
            "max_vx": self.max_vx,
            "max_vy": self.max_vy,
            "max_wz": self.max_wz,
            "max_planar_speed": self.max_planar_speed,
            "max_accel_vx": self.max_accel_vx,
            "max_accel_vy": self.max_accel_vy,
            "max_accel_wz": self.max_accel_wz,
            "sensor_timeout": self.sensor_timeout,
            "sensor_pose_timeout": self.sensor_pose_timeout,
        }
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise rospy.ROSInitException("%s must be finite and > 0" % name)
        for name, value in (
                ("future_stamp_tolerance", self.future_tolerance),
                ("trajectory_expiry_grace", self.expiry_grace),
                ("duration_tolerance", self.duration_tolerance),
                ("sensor_pose_sensor_max_skew", self.sensor_skew)):
            if not math.isfinite(value) or value < 0.0:
                raise rospy.ROSInitException("%s must be finite and >= 0" % name)
        if (self.goal_timeout > MAX_TIMEOUT
                or self.dispatch_timeout > MAX_TIMEOUT
                or self.status_timeout > MAX_TIMEOUT
                or self.odom_timeout > MAX_TIMEOUT
                or self.sensor_timeout > MAX_TIMEOUT
                or self.sensor_pose_timeout > MAX_TIMEOUT
                or self.future_tolerance > MAX_FUTURE_TOLERANCE
                or self.control_rate > MAX_RATE_HZ
                or self.max_revoke_latency > MAX_REVOKE_LATENCY
                or 1.0 / self.control_rate > self.max_revoke_latency):
            raise rospy.ROSInitException("candidate timing exceeds safety limits")
        worker_period = 1.0 / self.control_rate
        if any(timeout + worker_period > self.max_revoke_latency for timeout in (
                self.goal_timeout, self.dispatch_timeout,
                self.status_timeout, self.odom_timeout,
                self.sensor_timeout, self.sensor_pose_timeout)):
            raise rospy.ROSInitException(
                "candidate lease plus worker period exceeds revoke "
                "latency budget")
        if (not 4 <= self.max_control_points <= MAX_POINTS
                or self.max_duration > MAX_DURATION
                or self.max_coordinate_abs > MAX_COORDINATE):
            raise rospy.ROSInitException("candidate trajectory limit invalid")
        if (self.expiry_grace > 1.0 or self.duration_tolerance > 0.1
                or self.sensor_skew > 1.0
                or self.max_freeze_duration > 5.0
                or self.max_trajectory_speed > MAX_LINEAR_SPEED
                or self.max_trajectory_acceleration > MAX_LINEAR_ACCEL):
            raise rospy.ROSInitException(
                "candidate lifecycle limit invalid")
        if (self.max_vx > MAX_LINEAR_SPEED or self.max_vy > MAX_LINEAR_SPEED
                or self.max_planar_speed > MAX_LINEAR_SPEED
                or self.max_wz > MAX_ANGULAR_SPEED
                or self.max_accel_vx > MAX_LINEAR_ACCEL
                or self.max_accel_vy > MAX_LINEAR_ACCEL
                or self.max_accel_wz > MAX_ANGULAR_ACCEL):
            raise rospy.ROSInitException("candidate control limit invalid")
        if (self.max_planar_speed < max(self.max_vx, self.max_vy)
                or self.heading_threshold > math.pi
                or self.max_tilt > math.pi / 2.0):
            raise rospy.ROSInitException("candidate geometry limit invalid")

    def _clear_trajectory_locked(self, reason):
        self.trajectory = None
        self.trajectory_received_mono = None
        self.trajectory_points = None
        self.trajectory_knots = None
        self.velocity_points = None
        self.velocity_knots = None
        self.accel_points = None
        self.accel_knots = None
        self.active_trajectory_sequence = 0
        self.execution_elapsed = 0.0
        self.freeze_started_mono = None
        self.was_frozen = False
        self.trajectory_fault = reason

    def _trajectory_matches_goal_locked(self, goal):
        return (self.trajectory is not None
                and int(self.trajectory.manager_epoch)
                == int(goal.manager_epoch)
                and int(self.trajectory.goal_revision) == int(goal.revision)
                and int(self.trajectory.goal_generation)
                == int(goal.goal_generation)
                and 0 < int(self.trajectory.bound_goal_sequence)
                <= int(goal.sequence))

    def _enter_goal_gap_locked(self, reason):
        self.goal_gap = True
        self.minimum_bound_goal_sequence = max(
            self.minimum_bound_goal_sequence, self.last_goal_sequence + 1)
        self._clear_trajectory_locked(reason)

    def on_goal(self, message):
        now_mono = time.monotonic()
        epoch = int(message.manager_epoch)
        sequence = int(message.sequence)
        fingerprint = goal_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            if epoch == 0 or sequence == 0:
                self.goal_fault = "goal_authority_zero"
                self._enter_goal_gap_locked(self.goal_fault)
                return
            if epoch in self.retired_manager_epochs:
                self.goal_fault = "retired_manager_epoch_replay"
                self._enter_goal_gap_locked(self.goal_fault)
                return
            if epoch != self.manager_epoch:
                if self.manager_epoch:
                    if len(self.retired_manager_epochs) >= MAX_RETIRED:
                        self.goal_fault = "manager_epoch_retirement_overflow"
                        self._enter_goal_gap_locked(self.goal_fault)
                        return
                    self.retired_manager_epochs.append(self.manager_epoch)
                self.manager_epoch = epoch
                self.goal_revision = 0
                self.goal_generation = 0
                self.goal_semantic = None
                self.last_goal_sequence = 0
                self.last_goal_fingerprint = None
                self.retired_goal_generations = []
                self.goal_fault = ""
                self.minimum_bound_goal_sequence = sequence
                if not self._trajectory_matches_goal_locked(message):
                    self._clear_trajectory_locked("manager_epoch_changed")
            if sequence < self.last_goal_sequence:
                self.goal_fault = "goal_sequence_rollback"
                self._enter_goal_gap_locked(self.goal_fault)
                return
            if sequence == self.last_goal_sequence:
                if fingerprint != self.last_goal_fingerprint:
                    self.goal_fault = "goal_sequence_conflict"
                    self._enter_goal_gap_locked(self.goal_fault)
                return
            self.last_goal_sequence = sequence
            self.last_goal_fingerprint = fingerprint
            if (int(message.revision) == 0
                    or int(message.goal_generation) == 0
                    or message.state not in (
                        PlannerGoal.STATE_INVALID, PlannerGoal.STATE_ACTIVE)
                    or bool(message.valid)
                    != (message.state == PlannerGoal.STATE_ACTIVE)):
                self.goal_fault = "goal_envelope_invalid"
                self._enter_goal_gap_locked(self.goal_fault)
                return
            semantic = goal_semantic_key(message)
            generation = int(message.goal_generation)
            revision = int(message.revision)
            if generation in self.retired_goal_generations:
                self.goal_fault = "retired_goal_generation_replay"
                self._enter_goal_gap_locked(self.goal_fault)
                return
            if generation != self.goal_generation:
                if self.goal_revision and revision <= self.goal_revision:
                    self.goal_fault = "goal_revision_not_increasing"
                    self._enter_goal_gap_locked(self.goal_fault)
                    return
                if self.goal_generation:
                    if len(self.retired_goal_generations) >= MAX_RETIRED:
                        self.goal_fault = "goal_generation_retirement_overflow"
                        self._enter_goal_gap_locked(self.goal_fault)
                        return
                    self.retired_goal_generations.append(self.goal_generation)
                self.goal_revision = revision
                self.goal_generation = generation
                self.goal_semantic = semantic
                self.minimum_bound_goal_sequence = sequence
                if not self._trajectory_matches_goal_locked(message):
                    self._clear_trajectory_locked("goal_generation_changed")
            elif revision != self.goal_revision or semantic != self.goal_semantic:
                self.goal_fault = "goal_authority_changed_without_generation"
                self._enter_goal_gap_locked(self.goal_fault)
                return
            self.goal = copy.deepcopy(message)
            self.goal_received_mono = now_mono
            self.goal_fault = ""
            if not message.valid or message.goal_reached:
                self._enter_goal_gap_locked("goal_inactive")
            elif self.goal_gap:
                self.goal_gap = False
                self.minimum_bound_goal_sequence = sequence

    def on_dispatch(self, message):
        now_mono = time.monotonic()
        now_ros = rospy.Time.now()
        epoch = int(message.adapter_epoch)
        sequence = int(message.sequence)
        fingerprint = dispatch_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            if epoch == 0 or sequence == 0:
                self.dispatch = None
                self.dispatch_received_mono = None
                self.dispatch_fault = "dispatch_authority_zero"
                self._clear_trajectory_locked(self.dispatch_fault)
                return
            if epoch in self.retired_adapter_epochs:
                self.dispatch = None
                self.dispatch_received_mono = None
                self.dispatch_fault = "retired_adapter_epoch_replay"
                self._clear_trajectory_locked(self.dispatch_fault)
                return
            if epoch != self.adapter_epoch:
                if message.operation != ScanGoal.OP_CANCEL_ALL:
                    self.dispatch = None
                    self.dispatch_received_mono = None
                    self.dispatch_fault = "adapter_epoch_requires_cancel_all"
                    self._clear_trajectory_locked(self.dispatch_fault)
                    return
                if self.adapter_epoch:
                    if len(self.retired_adapter_epochs) >= MAX_RETIRED:
                        self.dispatch = None
                        self.dispatch_received_mono = None
                        self.dispatch_fault = "adapter_epoch_retirement_overflow"
                        self._clear_trajectory_locked(self.dispatch_fault)
                        return
                    self.retired_adapter_epochs.append(self.adapter_epoch)
                self.adapter_epoch = epoch
                self.last_dispatch_sequence = 0
                self.last_dispatch_fingerprint = None
                self.dispatch = None
                self.dispatch_received_mono = None
                self._clear_trajectory_locked("adapter_epoch_changed")
            if sequence < self.last_dispatch_sequence:
                self.dispatch = None
                self.dispatch_received_mono = None
                self.dispatch_fault = "dispatch_sequence_rollback"
                self._clear_trajectory_locked(self.dispatch_fault)
                return
            if sequence == self.last_dispatch_sequence:
                if fingerprint != self.last_dispatch_fingerprint:
                    self.dispatch = None
                    self.dispatch_received_mono = None
                    self.dispatch_fault = "dispatch_sequence_conflict"
                    self._clear_trajectory_locked(self.dispatch_fault)
                elif (self.dispatch is not None
                      and self.dispatch.operation == ScanGoal.OP_APPLY):
                    # Exact envelope replay is the bridge's wall-time lease.
                    self.dispatch_received_mono = now_mono
                return

            # Consume before validation so a rejected sequence cannot be
            # corrected in place.
            self.last_dispatch_sequence = sequence
            self.last_dispatch_fingerprint = fingerprint
            age = (now_ros - message.header.stamp).to_sec()
            if (message.header.frame_id != self.planning_frame
                    or message.header.stamp == rospy.Time(0)
                    or not math.isfinite(age)
                    or age < -self.future_tolerance
                    or age > self.dispatch_timeout
                    or message.operation not in (
                        ScanGoal.OP_CANCEL_ALL, ScanGoal.OP_CANCEL,
                        ScanGoal.OP_APPLY)):
                self.dispatch = None
                self.dispatch_received_mono = None
                self.dispatch_fault = "dispatch_envelope_invalid"
                self._clear_trajectory_locked(self.dispatch_fault)
                return
            if message.operation != ScanGoal.OP_APPLY:
                self.dispatch = None
                self.dispatch_received_mono = None
                self.dispatch_fault = ""
                self._clear_trajectory_locked("dispatch_cancelled")
                return

            goal = message.goal
            if (int(goal.manager_epoch) == 0 or int(goal.revision) == 0
                    or int(goal.sequence) == 0
                    or int(goal.goal_generation) == 0
                    or not goal.valid
                    or goal.state != PlannerGoal.STATE_ACTIVE
                    or goal.goal_reached
                    or goal.mode not in self.MOTION_MODES
                    or goal.target_state != PlannerGoal.TARGET_TRACKED
                    or goal.header.frame_id != self.planning_frame):
                self.dispatch = None
                self.dispatch_received_mono = None
                self.dispatch_fault = "dispatch_goal_invalid"
                self._clear_trajectory_locked(self.dispatch_fault)
                return
            self.dispatch = copy.deepcopy(message)
            self.dispatch_received_mono = now_mono
            self.dispatch_fault = ""
            # Every new APPLY is a hard replan barrier, including updates
            # inside one PlannerGoal generation. A token-matching trajectory
            # may already be queued from another TCPROS connection; its
            # explicit envelope proves causality even if receipt order is
            # reversed, so preserve only that exact candidate.
            preserve = (self.trajectory is not None
                        and int(self.trajectory.adapter_epoch) == epoch
                        and int(self.trajectory.scan_goal_sequence) == sequence
                        and int(self.trajectory.manager_epoch)
                        == int(goal.manager_epoch)
                        and int(self.trajectory.goal_revision)
                        == int(goal.revision)
                        and int(self.trajectory.bound_goal_sequence)
                        == int(goal.sequence)
                        and int(self.trajectory.goal_generation)
                        == int(goal.goal_generation))
            if not preserve:
                self._clear_trajectory_locked(
                    "awaiting_dispatched_trajectory")

    def on_status(self, message):
        now_mono = time.monotonic()
        now_ros = rospy.Time.now()
        epoch = int(message.planner_epoch)
        sequence = int(message.sequence)
        fingerprint = status_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            if epoch == 0 or sequence == 0:
                self.status = None
                self.status_received_mono = None
                self.status_fault = "planner_status_authority_zero"
                self._clear_trajectory_locked(self.status_fault)
                return
            if epoch in self.retired_planner_epochs:
                self.status = None
                self.status_received_mono = None
                self.status_fault = "retired_planner_epoch_replay"
                self._clear_trajectory_locked(self.status_fault)
                return
            if epoch != self.planner_epoch:
                if self.planner_epoch:
                    if len(self.retired_planner_epochs) >= MAX_RETIRED:
                        self.status = None
                        self.status_received_mono = None
                        self.status_fault = "planner_epoch_retirement_overflow"
                        self._clear_trajectory_locked(self.status_fault)
                        return
                    self.retired_planner_epochs.append(self.planner_epoch)
                self.planner_epoch = epoch
                self.last_status_sequence = 0
                self.last_status_fingerprint = None
                if (self.trajectory is not None
                        and int(self.trajectory.planner_epoch) != epoch):
                    self._clear_trajectory_locked("planner_epoch_changed")
            if sequence < self.last_status_sequence:
                self.status_fault = "status_sequence_rollback"
                self._clear_trajectory_locked(self.status_fault)
                return
            if sequence == self.last_status_sequence:
                if fingerprint != self.last_status_fingerprint:
                    self.status_fault = "status_sequence_conflict"
                    self._clear_trajectory_locked(self.status_fault)
                return
            self.last_status_sequence = sequence
            self.last_status_fingerprint = fingerprint
            age = (now_ros - message.header.stamp).to_sec()
            if (message.header.frame_id != self.planning_frame
                    or message.header.stamp == rospy.Time(0)
                    or not math.isfinite(age)
                    or age < -self.future_tolerance
                    or age > self.status_timeout
                    or message.state not in (
                        ScanPlannerStatus.STATE_WAITING,
                        ScanPlannerStatus.STATE_PLANNING,
                        ScanPlannerStatus.STATE_ACTIVE,
                        ScanPlannerStatus.STATE_STOPPED,
                        ScanPlannerStatus.STATE_ERROR)):
                self.status = None
                self.status_received_mono = None
                self.status_fault = "planner_status_invalid"
                self._clear_trajectory_locked(self.status_fault)
                return
            self.status = copy.deepcopy(message)
            self.status_received_mono = now_mono
            self.status_fault = ""
            if (not message.valid or not message.goal_active
                    or message.state in (
                        ScanPlannerStatus.STATE_STOPPED,
                        ScanPlannerStatus.STATE_ERROR)):
                self._clear_trajectory_locked("planner_status_inactive")

    def _validate_trajectory_locked(self, message):
        if (not message.valid or message.header.frame_id != self.planning_frame
                or message.header.stamp == rospy.Time(0)
                or int(message.planner_epoch) == 0
                or int(message.planner_epoch) in self.retired_planner_epochs
                or int(message.trajectory_sequence) == 0
                or int(message.native_trajectory_id) < 0):
            raise ValueError("trajectory_envelope_invalid")
        if (int(message.adapter_epoch) == 0
                or int(message.scan_goal_sequence) == 0
                or int(message.manager_epoch) == 0
                or int(message.goal_revision) == 0
                or int(message.bound_goal_sequence) == 0
                or int(message.goal_generation) == 0):
            raise ValueError("trajectory_binding_invalid")
        if int(message.order) != 3:
            raise ValueError("trajectory_order_invalid")
        points = [(float(point.x), float(point.y), float(point.z))
                  for point in message.control_points]
        knots = [float(value) for value in message.knots]
        if not 4 <= len(points) <= self.max_control_points:
            raise ValueError("control_point_count_invalid")
        if len(knots) != len(points) + int(message.order) + 1:
            raise ValueError("knot_count_invalid")
        if not finite(value for point in points for value in point):
            raise ValueError("control_point_nonfinite")
        if any(abs(value) > self.max_coordinate_abs
               for point in points for value in point):
            raise ValueError("control_point_limit")
        if (not finite(knots)
                or any(knots[index + 1] <= knots[index]
                       for index in range(len(knots) - 1))):
            raise ValueError("knots_not_strictly_increasing")
        if (len(message.yaw_points) > self.max_control_points
                or not finite(message.yaw_points)
                or not math.isfinite(float(message.yaw_dt))):
            raise ValueError("trajectory_yaw_invalid")
        lower = knots[3]
        upper = knots[len(knots) - 4]
        duration = float(message.duration.to_sec())
        if (not math.isfinite(duration) or not 0.0 < duration <= self.max_duration
                or abs((upper - lower) - duration) > self.duration_tolerance):
            raise ValueError("trajectory_duration_mismatch")
        velocity_points, velocity_knots, velocity_degree = derivative_curve(
            points, knots, 3)
        accel_points, accel_knots, accel_degree = derivative_curve(
            velocity_points, velocity_knots, velocity_degree)
        if any(math.sqrt(sum(value * value for value in point))
               > self.max_trajectory_speed for point in velocity_points):
            raise ValueError("trajectory_speed_limit")
        if any(math.sqrt(sum(value * value for value in point))
               > self.max_trajectory_acceleration for point in accel_points):
            raise ValueError("trajectory_acceleration_limit")
        for index in range(21):
            parameter = lower + duration * index / 20.0
            velocity = de_boor(
                velocity_points, velocity_knots, velocity_degree, parameter)
            acceleration = de_boor(
                accel_points, accel_knots, accel_degree, parameter)
            if math.sqrt(sum(value * value for value in velocity)) > self.max_trajectory_speed:
                raise ValueError("trajectory_speed_limit")
            if math.sqrt(sum(value * value for value in acceleration)) > self.max_trajectory_acceleration:
                raise ValueError("trajectory_acceleration_limit")
        return (points, knots, velocity_points, velocity_knots,
                accel_points, accel_knots, duration)

    def on_trajectory(self, message):
        now_mono = time.monotonic()
        # Bound work before constructing the immutable fingerprint.  ROS array
        # fields are attacker-controlled; materializing an arbitrarily large
        # tuple here would otherwise consume CPU/memory before validation can
        # reject the payload.
        if (len(message.control_points) > MAX_POINTS
                or len(message.knots) > MAX_POINTS + 4
                or len(message.yaw_points) > MAX_POINTS):
            with self.lock:
                if not self.shutdown_requested:
                    self.trajectory_fault = "trajectory_payload_too_large"
                    self._clear_trajectory_locked(self.trajectory_fault)
            return
        fingerprint = trajectory_fingerprint(message)
        epoch = int(message.planner_epoch)
        sequence = int(message.trajectory_sequence)
        with self.lock:
            if self.shutdown_requested:
                return
            if epoch == 0 or epoch in self.retired_planner_epochs:
                self.trajectory_fault = "trajectory_planner_epoch_invalid"
                self._clear_trajectory_locked(self.trajectory_fault)
                return
            last_sequence, last_fingerprint = self.trajectory_orders.get(
                epoch, (0, None))
            if sequence < last_sequence:
                self.trajectory_fault = "trajectory_sequence_rollback"
                self._clear_trajectory_locked(self.trajectory_fault)
                return
            if sequence == last_sequence:
                if fingerprint != last_fingerprint:
                    self.trajectory_fault = "trajectory_sequence_conflict"
                    self._clear_trajectory_locked(self.trajectory_fault)
                return
            # Consume before payload validation: rejected sequence numbers may
            # never be corrected/reused.
            if (epoch not in self.trajectory_orders
                    and len(self.trajectory_orders) >= MAX_RETIRED):
                self.trajectory_fault = "trajectory_epoch_order_overflow"
                self._clear_trajectory_locked(self.trajectory_fault)
                return
            self.trajectory_orders[epoch] = (sequence, fingerprint)
            self.trajectory_order_epoch = epoch
            self.last_trajectory_sequence = sequence
            self.last_trajectory_fingerprint = fingerprint
            try:
                (points, knots, velocity_points, velocity_knots,
                 accel_points, accel_knots, duration) = (
                    self._validate_trajectory_locked(message))
            except (ValueError, OverflowError) as exc:
                self._clear_trajectory_locked(str(exc))
                return
            now_ros = rospy.Time.now()
            age = (now_ros - message.header.stamp).to_sec()
            if (not math.isfinite(age) or age < -self.future_tolerance
                    or age > duration + self.expiry_grace):
                self._clear_trajectory_locked("trajectory_stamp_invalid")
                return
            self.trajectory = copy.deepcopy(message)
            self.trajectory_received_mono = now_mono
            self.trajectory_points = points
            self.trajectory_knots = knots
            self.velocity_points = velocity_points
            self.velocity_knots = velocity_knots
            self.accel_points = accel_points
            self.accel_knots = accel_knots
            self.local_trajectory_sequence += 1
            self.active_trajectory_sequence = self.local_trajectory_sequence
            self.execution_elapsed = max(0.0, age)
            self.last_step_mono = now_mono
            self.freeze_started_mono = None
            self.was_frozen = False
            self.trajectory_fault = ""

    def on_odom(self, message):
        now_mono = time.monotonic()
        now_ros = rospy.Time.now()
        stamp = message.header.stamp
        fingerprint = odom_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            values = (
                message.pose.pose.position.x, message.pose.pose.position.y,
                message.pose.pose.position.z,
                message.twist.twist.linear.x, message.twist.twist.linear.y,
                message.twist.twist.linear.z,
                message.twist.twist.angular.x, message.twist.twist.angular.y,
                message.twist.twist.angular.z)
            reason = ""
            if stamp < self.last_odom_stamp:
                reason = "odom_stamp_rollback"
            elif stamp == self.last_odom_stamp and stamp != rospy.Time(0):
                if fingerprint == self.last_odom_fingerprint:
                    # A transport replay is not a fresh physical sample.
                    return
                reason = "odom_same_stamp_conflict"
            elif (message.header.frame_id != self.planning_frame
                    or message.child_frame_id != self.base_frame):
                reason = "odom_frame_mismatch"
            elif stamp == rospy.Time(0):
                reason = "odom_stamp_invalid"
            elif not finite(values):
                reason = "odom_nonfinite"
            else:
                reason = quaternion_reason(message.pose.pose.orientation)
            if not reason:
                age = (now_ros - stamp).to_sec()
                if (not math.isfinite(age) or age < -self.future_tolerance
                        or age > self.odom_timeout):
                    reason = "odom_stamp_envelope"
            if stamp > self.last_odom_stamp:
                self.last_odom_stamp = stamp
                self.last_odom_fingerprint = fingerprint
            if reason:
                self.odom_fault = reason
                self.odom = None
                self.odom_received_mono = None
                self._clear_trajectory_locked(reason)
                return
            self.odom = copy.deepcopy(message)
            self.odom_received_mono = now_mono
            self.odom_fault = ""

    def on_sensor(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            if message.header.stamp < self.last_sensor_stamp:
                reason = "sensor_stamp_rollback"
            elif (message.header.stamp == self.last_sensor_stamp
                  and message.header.stamp != rospy.Time(0)):
                if message.header.frame_id == self.last_sensor_frame:
                    return
                reason = "sensor_same_stamp_conflict"
            elif (message.header.stamp == rospy.Time(0)
                    or not message.header.frame_id
                    or (self.sensor_frame
                        and message.header.frame_id != self.sensor_frame)):
                reason = "sensor_invalid"
            else:
                age = (now_ros - message.header.stamp).to_sec()
                reason = ("sensor_stamp_envelope" if (
                    not math.isfinite(age) or age < -self.future_tolerance
                    or age > self.sensor_timeout) else "")
            if message.header.stamp > self.last_sensor_stamp:
                self.last_sensor_stamp = message.header.stamp
                self.last_sensor_frame = message.header.frame_id
            if reason:
                self.sensor_header = None
                self.sensor_received_mono = None
                self._clear_trajectory_locked(reason)
                return
            self.sensor_header = copy.deepcopy(message.header)
            self.sensor_received_mono = now_mono

    def on_sensor_pose(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        fingerprint = odom_fingerprint(message)
        with self.lock:
            if self.shutdown_requested:
                return
            if message.header.stamp < self.last_sensor_pose_stamp:
                reason = "sensor_pose_stamp_rollback"
            elif (message.header.stamp == self.last_sensor_pose_stamp
                  and message.header.stamp != rospy.Time(0)):
                if fingerprint == self.last_sensor_pose_fingerprint:
                    return
                reason = "sensor_pose_same_stamp_conflict"
            elif (message.header.stamp == rospy.Time(0)
                    or message.header.frame_id != self.planning_frame
                    or message.child_frame_id != self.sensor_pose_child):
                reason = "sensor_pose_invalid"
            else:
                values = (
                    message.pose.pose.position.x,
                    message.pose.pose.position.y,
                    message.pose.pose.position.z)
                reason = ("sensor_pose_nonfinite" if not finite(values)
                          else quaternion_reason(
                              message.pose.pose.orientation))
                if not reason:
                    age = (now_ros - message.header.stamp).to_sec()
                    if (not math.isfinite(age)
                            or age < -self.future_tolerance
                            or age > self.sensor_pose_timeout):
                        reason = "sensor_pose_stamp_envelope"
            if message.header.stamp > self.last_sensor_pose_stamp:
                self.last_sensor_pose_stamp = message.header.stamp
                self.last_sensor_pose_fingerprint = fingerprint
            if reason:
                self.sensor_pose = None
                self.sensor_pose_received_mono = None
                self._clear_trajectory_locked(reason)
                return
            self.sensor_pose = copy.deepcopy(message)
            self.sensor_pose_received_mono = now_mono

    def _stamp_reason(self, header, timeout, prefix, now_ros):
        if header.stamp == rospy.Time(0):
            return prefix + "_stamp_zero"
        age = (now_ros - header.stamp).to_sec()
        if not math.isfinite(age):
            return prefix + "_stamp_nonfinite"
        if age < -self.future_tolerance:
            return prefix + "_stamp_future"
        if age > timeout:
            return prefix + "_stamp_stale"
        return ""

    def _prerequisite_reason_locked(self, now_ros, now_mono):
        if self.goal_fault:
            return self.goal_fault
        if self.goal is None or self.goal_received_mono is None:
            return "no_goal"
        if now_mono - self.goal_received_mono > self.goal_timeout:
            self._enter_goal_gap_locked("goal_receipt_stale")
            return "goal_receipt_stale"
        reason = self._stamp_reason(
            self.goal.header, self.goal_timeout, "goal", now_ros)
        if reason:
            self._enter_goal_gap_locked(reason)
            return reason
        if (not self.goal.valid or self.goal.goal_reached
                or self.goal.mode not in self.MOTION_MODES
                or self.goal.target_state != PlannerGoal.TARGET_TRACKED
                or (self.goal.mode, self.goal.target_source)
                not in self.MOTION_PROFILES):
            self._enter_goal_gap_locked("goal_inactive")
            return "goal_inactive"
        if self.dispatch_fault:
            return self.dispatch_fault
        if self.dispatch is None or self.dispatch_received_mono is None:
            return "no_active_dispatch"
        if now_mono - self.dispatch_received_mono > self.dispatch_timeout:
            self.dispatch = None
            self.dispatch_received_mono = None
            self.dispatch_fault = "dispatch_receipt_stale"
            self._clear_trajectory_locked(self.dispatch_fault)
            return self.dispatch_fault
        dispatched_goal = self.dispatch.goal
        if (self.dispatch.operation != ScanGoal.OP_APPLY
                or int(dispatched_goal.manager_epoch) != self.manager_epoch
                or int(dispatched_goal.revision) != self.goal_revision
                or int(dispatched_goal.goal_generation) != self.goal_generation
                or int(dispatched_goal.sequence)
                < self.minimum_bound_goal_sequence
                or int(dispatched_goal.sequence) > self.last_goal_sequence
                or goal_semantic_key(dispatched_goal) != self.goal_semantic):
            self._clear_trajectory_locked("dispatch_goal_pending")
            return "dispatch_goal_pending"
        if self.status_fault:
            return self.status_fault
        if self.status is None or self.status_received_mono is None:
            return "no_planner_status"
        if now_mono - self.status_received_mono > self.status_timeout:
            self._clear_trajectory_locked("planner_status_stale")
            return "planner_status_stale"
        reason = self._stamp_reason(
            self.status.header, self.status_timeout, "planner_status", now_ros)
        if reason:
            self.status = None
            self.status_received_mono = None
            self.status_fault = reason
            self._clear_trajectory_locked(reason)
            return reason
        expected_dispatch = (
            int(self.dispatch.adapter_epoch), int(self.dispatch.sequence),
            self.manager_epoch, self.goal_revision,
            int(dispatched_goal.sequence), self.goal_generation)
        status_dispatch = (
            int(self.status.adapter_epoch), int(self.status.scan_goal_sequence),
            int(self.status.manager_epoch), int(self.status.goal_revision),
            int(self.status.bound_goal_sequence),
            int(self.status.goal_generation))
        if status_dispatch != expected_dispatch:
            return "planner_status_dispatch_pending"
        if (not self.status.valid or not self.status.goal_active
                or not self.status.trajectory_active
                or self.status.state != ScanPlannerStatus.STATE_ACTIVE):
            return "planner_status_not_active"
        if not self.status.odom_fresh or not self.status.sensor_fresh:
            self._clear_trajectory_locked("planner_input_not_fresh")
            return "planner_input_not_fresh"
        if self.odom_fault:
            return self.odom_fault
        if self.odom is None or self.odom_received_mono is None:
            return "no_odom"
        if now_mono - self.odom_received_mono > self.odom_timeout:
            self._clear_trajectory_locked("odom_receipt_stale")
            return "odom_receipt_stale"
        reason = self._stamp_reason(
            self.odom.header, self.odom_timeout, "odom", now_ros)
        if reason:
            self.odom = None
            self.odom_received_mono = None
            self.odom_fault = reason
            self._clear_trajectory_locked(reason)
            return reason
        if self.require_sensor:
            if (self.sensor_header is None or self.sensor_received_mono is None
                    or now_mono - self.sensor_received_mono > self.sensor_timeout):
                self._clear_trajectory_locked("sensor_stale")
                return "sensor_stale"
            reason = self._stamp_reason(
                self.sensor_header, self.sensor_timeout, "sensor", now_ros)
            if reason:
                self.sensor_header = None
                self.sensor_received_mono = None
                self._clear_trajectory_locked(reason)
                return reason
        if self.require_sensor_pose:
            if (self.sensor_pose is None
                    or self.sensor_pose_received_mono is None
                    or now_mono - self.sensor_pose_received_mono
                    > self.sensor_pose_timeout):
                self._clear_trajectory_locked("sensor_pose_stale")
                return "sensor_pose_stale"
            reason = self._stamp_reason(
                self.sensor_pose.header, self.sensor_pose_timeout,
                "sensor_pose", now_ros)
            if reason:
                self.sensor_pose = None
                self.sensor_pose_received_mono = None
                self._clear_trajectory_locked(reason)
                return reason
            if (self.require_sensor and abs(
                    (self.sensor_pose.header.stamp
                     - self.sensor_header.stamp).to_sec()) > self.sensor_skew):
                self._clear_trajectory_locked("sensor_pose_skew")
                return "sensor_pose_skew"
        if self.trajectory is None:
            return self.trajectory_fault or "no_bound_trajectory"
        trajectory = self.trajectory
        trajectory_dispatch = (
            int(trajectory.adapter_epoch),
            int(trajectory.scan_goal_sequence),
            int(trajectory.manager_epoch), int(trajectory.goal_revision),
            int(trajectory.bound_goal_sequence),
            int(trajectory.goal_generation))
        if trajectory_dispatch != expected_dispatch:
            self._clear_trajectory_locked("trajectory_dispatch_mismatch")
            return "trajectory_dispatch_mismatch"
        if int(trajectory.planner_epoch) != int(self.status.planner_epoch):
            return "awaiting_matching_planner_epoch"
        trajectory_sequence = int(trajectory.trajectory_sequence)
        status_trajectory_sequence = int(self.status.trajectory_sequence)
        if status_trajectory_sequence < trajectory_sequence:
            return "awaiting_matching_trajectory_status"
        if status_trajectory_sequence > trajectory_sequence:
            self._clear_trajectory_locked("trajectory_superseded_by_status")
            return "trajectory_superseded_by_status"
        if int(trajectory.native_trajectory_id) != int(
                self.status.native_trajectory_id):
            self._clear_trajectory_locked("status_trajectory_token_mismatch")
            return "status_trajectory_token_mismatch"
        start_age = (now_ros - trajectory.header.stamp).to_sec()
        if not math.isfinite(start_age):
            self._clear_trajectory_locked("trajectory_start_nonfinite")
            return "trajectory_start_nonfinite"
        if start_age < 0.0:
            return "trajectory_not_started"
        return ""

    def _invalid_command_locked(self, reason):
        self.command_sequence += 1
        message = PlannerCommand()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.command_frame
        message.backend = "scan_planner"
        message.authority_mode = PlannerCommand.AUTHORITY_GOAL_BOUND
        message.backend_epoch = self.backend_epoch
        message.command_sequence = self.command_sequence
        if self.goal is not None:
            message.goal_generation = self.goal.goal_generation
            message.manager_epoch = self.goal.manager_epoch
            message.goal_revision = self.goal.revision
        if self.trajectory is not None:
            message.bound_goal_sequence = self.trajectory.bound_goal_sequence
            message.trajectory_sequence = self.active_trajectory_sequence
        message.valid = False
        message.mode = (self.goal.mode if self.goal is not None
                        else PlannerCommand.MODE_IDLE)
        message.has_target = False
        message.target_state = PlannerCommand.TARGET_NONE
        message.detail = reason
        self.output_vx = self.output_vy = self.output_wz = 0.0
        self.last_control_mono = time.monotonic()
        return message

    def _active_command_locked(self, now_mono):
        trajectory = self.trajectory
        duration = float(trajectory.duration.to_sec())
        dt = max(0.0, min(0.1, now_mono - self.last_step_mono))
        self.last_step_mono = now_mono
        if self.execution_elapsed > duration + self.expiry_grace:
            raise ValueError("trajectory_expired")

        lower = self.trajectory_knots[3]
        parameter = lower + min(self.execution_elapsed, duration)
        desired_parameter = lower + min(
            duration, self.execution_elapsed + self.lookahead)
        desired = de_boor(
            self.trajectory_points, self.trajectory_knots, 3,
            desired_parameter)
        velocity = de_boor(
            self.velocity_points, self.velocity_knots, 2, parameter)
        if self.execution_elapsed >= duration:
            velocity = (0.0, 0.0, 0.0)
        odom_pose = self.odom.pose.pose
        roll, pitch, yaw = rpy_from_quaternion(odom_pose.orientation)
        if abs(roll) > self.max_tilt or abs(pitch) > self.max_tilt:
            raise ValueError("odom_tilt_limit")
        error = (
            desired[0] - float(odom_pose.position.x),
            desired[1] - float(odom_pose.position.y),
            desired[2] - float(odom_pose.position.z))
        if abs(error[2]) > self.max_vertical_error:
            raise ValueError("vertical_tracking_error")
        planar_error = math.hypot(error[0], error[1])
        if planar_error > self.max_tracking_error:
            raise ValueError("planar_tracking_error")
        if math.hypot(velocity[0], velocity[1]) > EPSILON:
            desired_yaw = math.atan2(velocity[1], velocity[0])
        else:
            desired_yaw = math.atan2(error[1], error[0])
        heading_error = wrap_angle(desired_yaw - yaw)
        frozen = abs(heading_error) > self.heading_threshold
        if frozen:
            if self.freeze_started_mono is None:
                self.freeze_started_mono = now_mono
            if now_mono - self.freeze_started_mono > self.max_freeze_duration:
                raise ValueError("heading_freeze_timeout")
            target_vx = 0.0
            target_vy = 0.0
            # Frozen means rotate in place, not a slowly decelerating arc.
            self.output_vx = 0.0
            self.output_vy = 0.0
            target_wz = clamp(
                self.kp_yaw * heading_error, -self.max_wz, self.max_wz)
        else:
            self.freeze_started_mono = None
            world_vx = velocity[0] + self.kp_position * error[0]
            world_vy = velocity[1] + self.kp_position * error[1]
            cosine, sine = math.cos(yaw), math.sin(yaw)
            target_vx = cosine * world_vx + sine * world_vy
            target_vy = -sine * world_vx + cosine * world_vy
            target_wz = clamp(
                self.kp_yaw * heading_error, -self.max_wz, self.max_wz)
            if not self.allow_reverse:
                target_vx = max(0.0, target_vx)
            target_vx = clamp(target_vx, -self.max_vx, self.max_vx)
            target_vy = clamp(target_vy, -self.max_vy, self.max_vy)
            norm = math.hypot(target_vx, target_vy)
            if norm > self.max_planar_speed:
                scale = self.max_planar_speed / norm
                target_vx *= scale
                target_vy *= scale
            # Advance only after this cycle has proved the current heading is
            # eligible for translation. A newly-entered freeze therefore
            # cannot consume even one trajectory tick.
            self.execution_elapsed = min(
                duration + self.expiry_grace, self.execution_elapsed + dt)

        control_dt = max(0.0, min(0.1, now_mono - self.last_control_mono))
        self.last_control_mono = now_mono
        self.output_vx += clamp(
            target_vx - self.output_vx,
            -self.max_accel_vx * control_dt,
            self.max_accel_vx * control_dt)
        self.output_vy += clamp(
            target_vy - self.output_vy,
            -self.max_accel_vy * control_dt,
            self.max_accel_vy * control_dt)
        self.output_wz += clamp(
            target_wz - self.output_wz,
            -self.max_accel_wz * control_dt,
            self.max_accel_wz * control_dt)
        output_norm = math.hypot(self.output_vx, self.output_vy)
        if output_norm > self.max_planar_speed:
            scale = self.max_planar_speed / output_norm
            self.output_vx *= scale
            self.output_vy *= scale
        self.was_frozen = frozen

        if (self.execution_elapsed >= duration
                and math.hypot(
                    float(odom_pose.position.x) - self.trajectory_points[-1][0],
                    float(odom_pose.position.y) - self.trajectory_points[-1][1])
                <= self.finish_distance):
            raise ValueError("trajectory_complete")

        self.command_sequence += 1
        command = PlannerCommand()
        command.header.stamp = rospy.Time.now()
        command.header.frame_id = self.command_frame
        command.backend = "scan_planner"
        command.goal_generation = trajectory.goal_generation
        command.authority_mode = PlannerCommand.AUTHORITY_GOAL_BOUND
        command.manager_epoch = trajectory.manager_epoch
        command.goal_revision = trajectory.goal_revision
        command.bound_goal_sequence = trajectory.bound_goal_sequence
        command.backend_epoch = self.backend_epoch
        command.command_sequence = self.command_sequence
        command.trajectory_sequence = self.active_trajectory_sequence
        command.valid = True
        command.mode = self.goal.mode
        command.has_target = True
        command.target_state = self.goal.target_state
        command.vx = self.output_vx
        command.vy = self.output_vy
        command.wz = self.output_wz
        command.detail = "scan_candidate_active"
        return command, frozen

    def _publish_diagnostics_locked(self, now_ros, reason, active, frozen):
        status = DiagnosticStatus()
        status.name = "hand_up_follow_scan_adapter/trajectory_candidate"
        status.hardware_id = "scan_planner"
        status.level = (DiagnosticStatus.OK if active
                        else DiagnosticStatus.WARN)
        status.message = reason
        status.values = [
            KeyValue("motion_authority", "candidate_test_only"),
            KeyValue("backend_epoch", str(self.backend_epoch)),
            KeyValue("command_sequence", str(self.command_sequence)),
            KeyValue("manager_epoch", str(self.manager_epoch)),
            KeyValue("goal_generation", str(self.goal_generation)),
            KeyValue("planner_epoch", str(self.planner_epoch)),
            KeyValue("trajectory_sequence", str(
                self.active_trajectory_sequence)),
            KeyValue("native_trajectory_sequence", str(
                int(self.trajectory.trajectory_sequence)
                if self.trajectory is not None else 0)),
            KeyValue("active", str(active).lower()),
            KeyValue("execution_frozen", str(frozen).lower()),
            KeyValue("physical_cmd_vel_allowed", "false"),
        ]
        array = DiagnosticArray()
        array.header.stamp = now_ros
        array.status = [status]
        self.diagnostics_publisher.publish(array)

    def run_worker(self):
        period = 1.0 / self.control_rate
        while not self.stop_event.wait(period) and not rospy.is_shutdown():
            now_mono = time.monotonic()
            now_ros = rospy.Time.now()
            with self.lock:
                if self.shutdown_requested:
                    return
                reason = self._prerequisite_reason_locked(now_ros, now_mono)
                active = False
                frozen = False
                if not reason:
                    try:
                        command, frozen = self._active_command_locked(now_mono)
                        active = True
                        reason = "active"
                    except (ValueError, OverflowError) as exc:
                        reason = str(exc)
                        self._clear_trajectory_locked(reason)
                        command = self._invalid_command_locked(reason)
                else:
                    command = self._invalid_command_locked(reason)
                try:
                    self.command_publisher.publish(command)
                    self.frozen_publisher.publish(Bool(frozen))
                    self._publish_diagnostics_locked(
                        now_ros, reason, active, frozen)
                except rospy.ROSException:
                    if not (self.shutdown_requested or rospy.is_shutdown()):
                        raise

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
        if (hasattr(self, "worker") and self.worker.is_alive()
                and threading.current_thread() is not self.worker):
            self.worker.join(timeout=1.0)
        with self.lock:
            command = self._invalid_command_locked("tracker_shutdown")
            try:
                self.command_publisher.publish(command)
                self.frozen_publisher.publish(Bool(False))
            except rospy.ROSException:
                pass


def main():
    rospy.init_node("scan_trajectory_tracker_node")
    try:
        ScanTrajectoryTrackerNode()
    except rospy.ROSInitException as exc:
        rospy.logfatal("SCAN trajectory tracker configuration error: %s", exc)
        rospy.signal_shutdown(str(exc))
        return
    rospy.spin()


if __name__ == "__main__":
    main()
