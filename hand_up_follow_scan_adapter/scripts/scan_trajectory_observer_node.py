#!/usr/bin/env python3
"""Validate and sample SCAN's native B-spline for shadow diagnostics only.

The pinned ``scan_planner/Bspline`` message has no header, frame, planner
epoch, or goal-generation token.  This node therefore never turns a
trajectory into motion authority and never claims that it belongs to the
latest PlannerGoal.  It publishes only a sampled ``nav_msgs/Path`` and ROS
diagnostics.  Native messages are consumed as ``rospy.AnyMsg`` and decoded
with a bounded copy of the pinned wire contract so this optional adapter can
still be built and started without sourcing the SCAN overlay.
"""

import hashlib
import math
import struct
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool


BSPLINE_TYPE = "scan_planner/Bspline"
# Verified with ``rosmsg md5`` in the pinned Jetson overlay. Do not derive
# this value from a hand-expanded definition: genmsg's nested-message MD5 text
# rules are subtle and an incorrect value rejects every real trajectory.
BSPLINE_MD5 = "b352d4f7278a546180de67cbe6793e49"
DATA_DISP_TYPE = "scan_planner/DataDisp"
DATA_DISP_MD5 = "8cc3ee9eb5e91a9074c1e70ea8f247fa"

MAX_SERIALIZED_BYTES_LIMIT = 16 * 1024 * 1024
MAX_CONTROL_POINTS_LIMIT = 16384
MAX_PATH_SAMPLES_LIMIT = 5000
MAX_DURATION_LIMIT = 120.0
MAX_RATE_HZ = 100.0
MAX_TIMEOUT = 30.0
MAX_FUTURE_TOLERANCE = 1.0
MAX_COORDINATE_LIMIT = 1.0e9
MAX_RAW_SPEED_LIMIT = 100.0


def finite(*values):
    return all(math.isfinite(float(value)) for value in values)


def quaternion_valid(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not finite(*values):
        return False
    norm = math.sqrt(sum(float(value) ** 2 for value in values))
    return 0.99 <= norm <= 1.01


def bool_text(value):
    return "true" if value else "false"


class DecodeError(ValueError):
    pass


class WireReader:
    """Small bounded reader for the two pinned SCAN message layouts."""

    def __init__(self, payload):
        self.payload = memoryview(payload)
        self.offset = 0

    def remaining(self):
        return len(self.payload) - self.offset

    def unpack(self, fmt):
        size = struct.calcsize(fmt)
        if size > self.remaining():
            raise DecodeError("truncated_payload")
        values = struct.unpack_from(fmt, self.payload, self.offset)
        self.offset += size
        return values

    def count(self, limit, field):
        count = self.unpack("<I")[0]
        if count > limit:
            raise DecodeError("%s_count_out_of_range" % field)
        return count

    def float64_array(self, limit, field):
        count = self.count(limit, field)
        size = count * 8
        if size > self.remaining():
            raise DecodeError("truncated_%s" % field)
        if not count:
            return []
        values = list(struct.unpack_from("<%dd" % count, self.payload,
                                         self.offset))
        self.offset += size
        return values

    def string(self, max_bytes, field):
        count = self.count(max_bytes, field)
        if count > self.remaining():
            raise DecodeError("truncated_%s" % field)
        raw = bytes(self.payload[self.offset:self.offset + count])
        self.offset += count
        try:
            return raw.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise DecodeError("%s_invalid_utf8" % field) from exc

    def finish(self):
        if self.remaining():
            raise DecodeError("trailing_payload_bytes")


def connection_reason(message, expected_type, expected_md5):
    header = getattr(message, "_connection_header", None) or {}
    data_type = str(header.get("type", ""))
    md5sum = str(header.get("md5sum", ""))
    if data_type != expected_type:
        return "datatype_mismatch"
    if md5sum != expected_md5:
        return "md5_mismatch"
    return ""


def decode_bspline(message, max_bytes, max_control_points):
    reason = connection_reason(message, BSPLINE_TYPE, BSPLINE_MD5)
    if reason:
        raise DecodeError(reason)
    raw_payload = message._buff
    if len(raw_payload) > max_bytes:
        raise DecodeError("serialized_payload_too_large")
    payload = bytes(raw_payload)

    reader = WireReader(payload)
    order = reader.unpack("<i")[0]
    trajectory_id = reader.unpack("<q")[0]
    start_secs, start_nsecs = reader.unpack("<II")
    if start_nsecs >= 1000000000:
        raise DecodeError("start_time_nsec_invalid")
    knots = reader.float64_array(max_control_points + 16, "knots")
    point_count = reader.count(max_control_points, "control_points")
    point_bytes = point_count * 24
    if point_bytes > reader.remaining():
        raise DecodeError("truncated_control_points")
    points = []
    for _ in range(point_count):
        points.append(reader.unpack("<ddd"))
    yaw_points = reader.float64_array(max_control_points, "yaw_points")
    yaw_dt = reader.unpack("<d")[0]
    reader.finish()
    return {
        "order": order,
        "trajectory_id": trajectory_id,
        "start_time": rospy.Time(start_secs, start_nsecs),
        "knots": knots,
        "points": points,
        "yaw_points": yaw_points,
        "yaw_dt": yaw_dt,
        "fingerprint": hashlib.sha256(payload).hexdigest(),
    }


def decode_data_disp(message, max_bytes):
    reason = connection_reason(message, DATA_DISP_TYPE, DATA_DISP_MD5)
    if reason:
        raise DecodeError(reason)
    raw_payload = message._buff
    if len(raw_payload) > max_bytes:
        raise DecodeError("serialized_payload_too_large")
    payload = bytes(raw_payload)
    reader = WireReader(payload)
    sequence, stamp_secs, stamp_nsecs = reader.unpack("<III")
    if stamp_nsecs >= 1000000000:
        raise DecodeError("stamp_nsec_invalid")
    frame_id = reader.string(4096, "header_frame")
    values = reader.unpack("<ddddd")
    reader.finish()
    if not finite(*values):
        raise DecodeError("payload_nonfinite")
    return {
        "sequence": sequence,
        "stamp": rospy.Time(stamp_secs, stamp_nsecs),
        "frame_id": frame_id,
    }


def de_boor(points, knots, order, parameter):
    """Evaluate the same degree/order convention used by UniformBspline."""
    control_count = len(points)
    final_index = control_count - 1
    lower = knots[order]
    upper = knots[len(knots) - order - 1]
    bounded = min(max(parameter, lower), upper)
    span = order
    while span < final_index and knots[span + 1] < bounded:
        span += 1
    work = [list(points[span - order + index])
            for index in range(order + 1)]
    for level in range(1, order + 1):
        for index in range(order, level - 1, -1):
            left_index = index + span - order
            right_index = index + 1 + span - level
            denominator = knots[right_index] - knots[left_index]
            if denominator <= 0.0 or not math.isfinite(denominator):
                raise DecodeError("knot_denominator_invalid")
            alpha = (bounded - knots[left_index]) / denominator
            work[index] = [
                (1.0 - alpha) * work[index - 1][axis]
                + alpha * work[index][axis]
                for axis in range(3)]
    result = tuple(work[order])
    if not finite(*result):
        raise DecodeError("sample_nonfinite")
    return result


class ScanTrajectoryObserverNode:
    def __init__(self):
        self.planning_frame = str(rospy.get_param(
            "~planning_frame", "odom")).strip()
        self.base_frame = str(rospy.get_param(
            "~base_frame", "base_link")).strip()
        # Native trajectories are published once and may execute longer than
        # their update cadence. This is diagnostic-only; actual lifecycle
        # validity uses start_time + duration and a wall deadline.
        self.trajectory_update_timeout = float(rospy.get_param(
            "~trajectory_update_timeout", 1.0))
        self.trajectory_expiry_grace = float(rospy.get_param(
            "~trajectory_expiry_grace", 0.25))
        self.odom_timeout = float(rospy.get_param("~odom_timeout", 0.3))
        self.occupancy_timeout = float(rospy.get_param(
            "~occupancy_timeout", 1.0))
        self.raw_timeout = float(rospy.get_param("~raw_command_timeout", 0.2))
        self.fsm_timeout = float(rospy.get_param("~fsm_timeout", 0.3))
        self.execution_frozen_timeout = float(rospy.get_param(
            "~execution_frozen_timeout", 0.3))
        self.future_tolerance = float(rospy.get_param(
            "~future_stamp_tolerance", 0.1))
        self.sample_interval = float(rospy.get_param(
            "~trajectory_sample_interval", 0.10))
        self.max_duration = float(rospy.get_param(
            "~max_trajectory_duration", 30.0))
        self.max_coordinate_abs = float(rospy.get_param(
            "~max_trajectory_coordinate_abs", 1000000.0))
        self.max_raw_linear_speed = float(rospy.get_param(
            "~max_raw_linear_speed", 10.0))
        self.max_raw_angular_speed = float(rospy.get_param(
            "~max_raw_angular_speed", 10.0))
        self.max_serialized_bytes = int(rospy.get_param(
            "~max_serialized_bytes", 4 * 1024 * 1024))
        self.max_control_points = int(rospy.get_param(
            "~max_control_points", 4096))
        self.max_path_samples = int(rospy.get_param(
            "~max_path_samples", 500))
        self.publish_rate = float(rospy.get_param("~publish_rate", 5.0))
        self.observe_occupancy = rospy.get_param(
            "~observe_occupancy", False)
        self._validate_configuration()

        self.lock = threading.RLock()
        self.publish_lock = threading.RLock()
        self.stop_event = threading.Event()
        self.shutdown_requested = False

        self.last_trajectory_id = 0
        self.last_trajectory_fingerprint = None
        self.trajectory = None
        self.trajectory_path = None
        self.trajectory_received_mono = None
        self.trajectory_fault = ""
        self.path_visible = False
        self.path_revision = 0

        self.odom = None
        self.odom_received_mono = None
        self.occupancy = None
        self.occupancy_received_mono = None
        self.raw_command = None
        self.raw_received_mono = None
        self.data_disp = None
        self.data_disp_received_mono = None
        self.data_disp_fault = ""
        self.execution_frozen = None
        self.execution_frozen_received_mono = None

        self.path_publisher = rospy.Publisher(
            "follow/scan/shadow/trajectory", Path, queue_size=1, latch=True)
        self.diagnostics_publisher = rospy.Publisher(
            "follow/scan/shadow/runtime_diagnostics",
            DiagnosticArray, queue_size=1)

        self.bspline_subscriber = rospy.Subscriber(
            "follow/scan/planning/bspline", rospy.AnyMsg,
            self.on_bspline, queue_size=1)
        self.data_disp_subscriber = rospy.Subscriber(
            "follow/scan/planning/data_display", rospy.AnyMsg,
            self.on_data_disp, queue_size=1)
        self.odom_subscriber = rospy.Subscriber(
            "odom", Odometry, self.on_odom, queue_size=1)
        self.raw_subscriber = rospy.Subscriber(
            "follow/scan/raw_cmd_vel", Twist,
            self.on_raw_command, queue_size=1)
        self.execution_frozen_subscriber = rospy.Subscriber(
            "follow/scan/planning/execution_frozen", Bool,
            self.on_execution_frozen, queue_size=1)
        self.occupancy_subscriber = None
        if self.observe_occupancy:
            # Upstream performs a full inflated-grid traversal whenever this
            # topic has subscribers.  Keep this expensive observation opt-in.
            self.occupancy_subscriber = rospy.Subscriber(
                "follow/scan/grid_map/occupancy_inflate", PointCloud2,
                self.on_occupancy, queue_size=1)

        self.worker = threading.Thread(
            target=self.run_worker,
            name="scan_trajectory_observer_wall_worker", daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.worker.start()
        rospy.logwarn(
            "SCAN trajectory observer started (shadow-only, occupancy=%s)",
            self.observe_occupancy)

    def _validate_configuration(self):
        if not isinstance(self.observe_occupancy, bool):
            raise rospy.ROSInitException(
                "observe_occupancy must be a YAML/ROS boolean")
        if self.planning_frame != "odom":
            raise rospy.ROSInitException(
                "planning_frame must be odom for the pinned SCAN runtime")
        if not self.base_frame or self.base_frame == self.planning_frame:
            raise rospy.ROSInitException("base_frame is invalid")
        for name, value in (
                ("trajectory_update_timeout",
                 self.trajectory_update_timeout),
                ("odom_timeout", self.odom_timeout),
                ("occupancy_timeout", self.occupancy_timeout),
                ("raw_command_timeout", self.raw_timeout),
                ("fsm_timeout", self.fsm_timeout),
                ("execution_frozen_timeout", self.execution_frozen_timeout)):
            if not math.isfinite(value) or value <= 0.0 or value > MAX_TIMEOUT:
                raise rospy.ROSInitException(
                    "%s must be finite and in (0, %.1f]" %
                    (name, MAX_TIMEOUT))
        if (not math.isfinite(self.trajectory_expiry_grace)
                or self.trajectory_expiry_grace < 0.0
                or self.trajectory_expiry_grace > MAX_TIMEOUT):
            raise rospy.ROSInitException("trajectory_expiry_grace is invalid")
        if (not math.isfinite(self.future_tolerance)
                or not 0.0 <= self.future_tolerance <= MAX_FUTURE_TOLERANCE):
            raise rospy.ROSInitException("future_stamp_tolerance is invalid")
        if (not math.isfinite(self.sample_interval)
                or not 0.005 <= self.sample_interval <= 1.0):
            raise rospy.ROSInitException("trajectory_sample_interval is invalid")
        if (not math.isfinite(self.max_duration)
                or not 0.0 < self.max_duration <= MAX_DURATION_LIMIT):
            raise rospy.ROSInitException("max_trajectory_duration is invalid")
        if (not math.isfinite(self.max_coordinate_abs)
                or not 0.0 < self.max_coordinate_abs <= MAX_COORDINATE_LIMIT):
            raise rospy.ROSInitException(
                "max_trajectory_coordinate_abs is invalid")
        for name, value in (
                ("max_raw_linear_speed", self.max_raw_linear_speed),
                ("max_raw_angular_speed", self.max_raw_angular_speed)):
            if (not math.isfinite(value)
                    or not 0.0 < value <= MAX_RAW_SPEED_LIMIT):
                raise rospy.ROSInitException("%s is invalid" % name)
        if not 128 <= self.max_serialized_bytes <= MAX_SERIALIZED_BYTES_LIMIT:
            raise rospy.ROSInitException("max_serialized_bytes is invalid")
        if not 4 <= self.max_control_points <= MAX_CONTROL_POINTS_LIMIT:
            raise rospy.ROSInitException("max_control_points is invalid")
        if not 2 <= self.max_path_samples <= MAX_PATH_SAMPLES_LIMIT:
            raise rospy.ROSInitException("max_path_samples is invalid")
        if (not math.isfinite(self.publish_rate)
                or not 0.0 < self.publish_rate <= MAX_RATE_HZ):
            raise rospy.ROSInitException("publish_rate is invalid")

    def _validate_and_sample(self, trajectory, received_mono):
        order = int(trajectory["order"])
        trajectory_id = int(trajectory["trajectory_id"])
        points = trajectory["points"]
        knots = trajectory["knots"]
        yaw_points = trajectory["yaw_points"]
        yaw_dt = float(trajectory["yaw_dt"])
        if order != 3:
            raise DecodeError("order_not_cubic")
        if trajectory_id <= 0:
            raise DecodeError("trajectory_id_nonpositive")
        if len(points) < order + 1:
            raise DecodeError("insufficient_control_points")
        if len(knots) != len(points) + order + 1:
            raise DecodeError("knot_control_point_count_mismatch")
        if not finite(*(value for point in points for value in point)):
            raise DecodeError("control_point_nonfinite")
        if any(abs(float(value)) > self.max_coordinate_abs
               for point in points for value in point):
            raise DecodeError("control_point_out_of_range")
        if not finite(*knots):
            raise DecodeError("knot_nonfinite")
        if any(knots[index + 1] <= knots[index]
               for index in range(len(knots) - 1)):
            raise DecodeError("knots_not_strictly_increasing")
        if not finite(*yaw_points, yaw_dt):
            raise DecodeError("yaw_nonfinite")
        if yaw_points and yaw_dt <= 0.0:
            raise DecodeError("yaw_interval_nonpositive")

        lower = float(knots[order])
        upper = float(knots[len(knots) - order - 1])
        duration = upper - lower
        if not math.isfinite(duration) or duration <= 0.0:
            raise DecodeError("duration_nonpositive")
        if duration > self.max_duration:
            raise DecodeError("duration_out_of_range")
        start_time = trajectory["start_time"]
        if start_time == rospy.Time(0):
            raise DecodeError("start_time_zero")
        ros_now = rospy.Time.now()
        execution_age = (ros_now - start_time).to_sec()
        if not math.isfinite(execution_age):
            raise DecodeError("start_time_age_nonfinite")
        if execution_age < -self.future_tolerance:
            raise DecodeError("start_time_future")
        if execution_age > duration + self.trajectory_expiry_grace:
            raise DecodeError("trajectory_expired_at_receipt")
        remaining = max(0.0, duration - max(0.0, execution_age))
        trajectory["execution_age_at_receipt"] = execution_age
        trajectory["wall_deadline"] = (
            received_mono + remaining + self.trajectory_expiry_grace)
        trajectory["lifecycle_checked_mono"] = received_mono
        trajectory["lifecycle_checked_ros"] = ros_now
        trajectory["frozen_ros_time"] = 0.0

        sample_count = int(math.ceil(duration / self.sample_interval)) + 1
        if sample_count > self.max_path_samples:
            raise DecodeError("sample_count_out_of_range")
        sample_count = max(2, sample_count)
        path = Path()
        path.header.stamp = start_time
        path.header.frame_id = self.planning_frame
        for index in range(sample_count):
            offset = duration * float(index) / float(sample_count - 1)
            position = de_boor(points, knots, order, lower + offset)
            pose = PoseStamped()
            pose.header.seq = index
            pose.header.stamp = start_time + rospy.Duration.from_sec(offset)
            pose.header.frame_id = self.planning_frame
            pose.pose.position.x = position[0]
            pose.pose.position.y = position[1]
            pose.pose.position.z = position[2]
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        trajectory["duration"] = duration
        trajectory["sample_count"] = sample_count
        return path

    def _empty_path(self):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = self.planning_frame
        return path

    def _revoke_path_locked(self):
        if not self.path_visible:
            return None
        self.path_visible = False
        self.path_revision += 1
        return self.path_revision

    def _publish_path(self, path, revision):
        """Publish only the newest queued Path state, serialized with stop."""
        with self.publish_lock:
            with self.lock:
                if (self.shutdown_requested
                        or revision != self.path_revision):
                    return
            self.path_publisher.publish(path)

    def on_bspline(self, message):
        now_mono = time.monotonic()
        publish_path = None
        try:
            decoded = decode_bspline(
                message, self.max_serialized_bytes,
                self.max_control_points)
        except (DecodeError, ValueError, OverflowError, struct.error) as exc:
            with self.lock:
                if self.shutdown_requested:
                    return
                self.trajectory = None
                self.trajectory_path = None
                self.trajectory_received_mono = None
                self.trajectory_fault = "trajectory_decode_%s" % str(exc)
                revision = self._revoke_path_locked()
                if revision is not None:
                    publish_path = (self._empty_path(), revision)
            if publish_path is not None:
                self._publish_path(*publish_path)
            return

        trajectory_id = int(decoded["trajectory_id"])
        fingerprint = decoded["fingerprint"]
        with self.lock:
            if self.shutdown_requested:
                return
            if trajectory_id <= 0:
                self.trajectory = None
                self.trajectory_path = None
                self.trajectory_received_mono = None
                self.trajectory_fault = "trajectory_id_nonpositive"
                revision = self._revoke_path_locked()
                if revision is not None:
                    publish_path = (self._empty_path(), revision)
            elif trajectory_id < self.last_trajectory_id:
                self.trajectory = None
                self.trajectory_path = None
                self.trajectory_received_mono = None
                self.trajectory_fault = "trajectory_id_rollback"
                revision = self._revoke_path_locked()
                if revision is not None:
                    publish_path = (self._empty_path(), revision)
            elif trajectory_id == self.last_trajectory_id:
                if fingerprint != self.last_trajectory_fingerprint:
                    self.trajectory = None
                    self.trajectory_path = None
                    self.trajectory_received_mono = None
                    self.trajectory_fault = "trajectory_id_conflict"
                    revision = self._revoke_path_locked()
                    if revision is not None:
                        publish_path = (self._empty_path(), revision)
                # Exact repeats are idempotent and deliberately do not refresh
                # receipt TTL; replay cannot simulate new planner activity.
            else:
                self.last_trajectory_id = trajectory_id
                self.last_trajectory_fingerprint = fingerprint
                self.trajectory = None
                self.trajectory_path = None
                self.trajectory_received_mono = None
                self.trajectory_fault = ""
                try:
                    path = self._validate_and_sample(decoded, now_mono)
                except (DecodeError, ValueError, OverflowError) as exc:
                    self.trajectory_fault = "trajectory_%s" % str(exc)
                    revision = self._revoke_path_locked()
                    if revision is not None:
                        publish_path = (self._empty_path(), revision)
                else:
                    self.trajectory = decoded
                    self.trajectory_path = path
                    self.trajectory_received_mono = now_mono
                    self.path_visible = True
                    self.path_revision += 1
                    publish_path = (path, self.path_revision)
        if publish_path is not None:
            self._publish_path(*publish_path)

    def on_data_disp(self, message):
        now_mono = time.monotonic()
        try:
            decoded = decode_data_disp(message, self.max_serialized_bytes)
        except (DecodeError, ValueError, OverflowError, struct.error) as exc:
            with self.lock:
                self.data_disp = None
                self.data_disp_received_mono = None
                self.data_disp_fault = "data_disp_decode_%s" % str(exc)
            return
        with self.lock:
            if self.shutdown_requested:
                return
            self.data_disp = decoded
            self.data_disp_received_mono = now_mono
            self.data_disp_fault = ""

    def on_odom(self, message):
        with self.lock:
            if not self.shutdown_requested:
                self.odom = message
                self.odom_received_mono = time.monotonic()

    def on_occupancy(self, message):
        with self.lock:
            if not self.shutdown_requested:
                self.occupancy = message
                self.occupancy_received_mono = time.monotonic()

    def on_raw_command(self, message):
        with self.lock:
            if not self.shutdown_requested:
                self.raw_command = message
                self.raw_received_mono = time.monotonic()

    def on_execution_frozen(self, message):
        with self.lock:
            if not self.shutdown_requested:
                now_mono = time.monotonic()
                self._advance_trajectory_lifecycle_locked(now_mono)
                self.execution_frozen = bool(message.data)
                self.execution_frozen_received_mono = now_mono

    @staticmethod
    def _receipt_reason(received_mono, now_mono, timeout, label):
        if received_mono is None:
            return "no_%s" % label
        age = now_mono - received_mono
        if age < 0.0 or age > timeout:
            return "%s_stale" % label
        return ""

    def _trajectory_reason_locked(self, now_mono):
        if self.trajectory_fault:
            return self.trajectory_fault
        if self.trajectory is None:
            return "no_trajectory"
        if self.trajectory_received_mono is None:
            return "no_trajectory_receipt"
        if now_mono < self.trajectory_received_mono:
            return "trajectory_wall_time_rollback"
        self._advance_trajectory_lifecycle_locked(now_mono)
        if now_mono > self.trajectory["wall_deadline"]:
            return "trajectory_wall_expired"
        execution_age = self._effective_execution_age_locked()
        if not math.isfinite(execution_age):
            return "trajectory_execution_age_nonfinite"
        if execution_age < -self.future_tolerance:
            return "trajectory_start_time_future"
        if (execution_age > self.trajectory["duration"]
                + self.trajectory_expiry_grace):
            return "trajectory_expired"
        return ""

    def _execution_is_freshly_frozen_locked(self, now_mono):
        if not self.execution_frozen:
            return False
        if self.execution_frozen_received_mono is None:
            return False
        age = now_mono - self.execution_frozen_received_mono
        return 0.0 <= age <= self.execution_frozen_timeout

    def _advance_trajectory_lifecycle_locked(self, now_mono):
        """Mirror SCAN controller time-freeze without extending on stale Bool."""
        if self.trajectory is None:
            return
        last_mono = self.trajectory.get(
            "lifecycle_checked_mono", now_mono)
        ros_now = rospy.Time.now()
        last_ros = self.trajectory.get("lifecycle_checked_ros", ros_now)
        wall_delta = now_mono - last_mono
        ros_delta = (ros_now - last_ros).to_sec()
        if (wall_delta > 0.0
                and self._execution_is_freshly_frozen_locked(now_mono)):
            self.trajectory["wall_deadline"] += wall_delta
            # Upstream ignores timer deltas above 0.2 s. Do not let a ROS
            # clock jump masquerade as time spent frozen.
            if math.isfinite(ros_delta) and 0.0 < ros_delta <= 0.2:
                self.trajectory["frozen_ros_time"] += ros_delta
        self.trajectory["lifecycle_checked_mono"] = now_mono
        self.trajectory["lifecycle_checked_ros"] = ros_now

    def _effective_execution_age_locked(self):
        if self.trajectory is None:
            return -1.0
        return ((rospy.Time.now() - self.trajectory["start_time"]).to_sec()
                - float(self.trajectory.get("frozen_ros_time", 0.0)))

    def _odom_reason_locked(self, now_mono):
        reason = self._receipt_reason(
            self.odom_received_mono, now_mono, self.odom_timeout, "odom")
        if reason:
            return reason
        message = self.odom
        if message.header.frame_id != self.planning_frame:
            return "odom_frame_mismatch"
        if message.child_frame_id != self.base_frame:
            return "odom_child_frame_mismatch"
        if message.header.stamp == rospy.Time(0):
            return "odom_stamp_zero"
        age = (rospy.Time.now() - message.header.stamp).to_sec()
        if not math.isfinite(age):
            return "odom_stamp_age_nonfinite"
        if age < -self.future_tolerance:
            return "odom_stamp_future"
        if age > self.odom_timeout:
            return "odom_source_stale"
        pose = message.pose.pose
        twist = message.twist.twist
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)
        if not finite(*values, *message.pose.covariance,
                      *message.twist.covariance):
            return "odom_nonfinite"
        if not quaternion_valid(pose.orientation):
            return "odom_quaternion_invalid"
        return ""

    def _occupancy_reason_locked(self, now_mono):
        if not self.observe_occupancy:
            return "observation_disabled"
        reason = self._receipt_reason(
            self.occupancy_received_mono, now_mono,
            self.occupancy_timeout, "occupancy")
        if reason:
            return reason
        message = self.occupancy
        if message.header.frame_id != self.planning_frame:
            return "occupancy_frame_mismatch"
        # The pinned publisher leaves stamp at zero.  Wall receipt is the only
        # honest liveness evidence, and even that does not prove a new sensor
        # integration occurred.
        if message.width and message.point_step == 0:
            return "occupancy_point_step_zero"
        minimum_row_step = int(message.width) * int(message.point_step)
        if int(message.row_step) < minimum_row_step:
            return "occupancy_row_step_invalid"
        if len(message.data) < int(message.row_step) * int(message.height):
            return "occupancy_data_truncated"
        return ""

    def _raw_reason_locked(self, now_mono):
        reason = self._receipt_reason(
            self.raw_received_mono, now_mono, self.raw_timeout, "raw")
        if reason:
            return reason
        message = self.raw_command
        values = (
            message.linear.x, message.linear.y, message.linear.z,
            message.angular.x, message.angular.y, message.angular.z)
        if not finite(*values):
            return "raw_nonfinite"
        if max(abs(float(value)) for value in values[:3]) > self.max_raw_linear_speed:
            return "raw_linear_out_of_range"
        if max(abs(float(value)) for value in values[3:]) > self.max_raw_angular_speed:
            return "raw_angular_out_of_range"
        if (self.trajectory_received_mono is None
                or self.raw_received_mono < self.trajectory_received_mono):
            return "raw_not_after_trajectory"
        return ""

    def _data_disp_reason_locked(self, now_mono):
        if self.data_disp_fault:
            return self.data_disp_fault
        return self._receipt_reason(
            self.data_disp_received_mono, now_mono,
            self.fsm_timeout, "fsm_heartbeat")

    def _execution_frozen_reason_locked(self, now_mono):
        return self._receipt_reason(
            self.execution_frozen_received_mono, now_mono,
            self.execution_frozen_timeout, "execution_frozen")

    @staticmethod
    def _first_required_reason(*reasons):
        for reason in reasons:
            if reason:
                return reason
        return ""

    def _diagnostics_locked(self, now_mono):
        trajectory_reason = self._trajectory_reason_locked(now_mono)
        odom_reason = self._odom_reason_locked(now_mono)
        occupancy_reason = self._occupancy_reason_locked(now_mono)
        raw_reason = self._raw_reason_locked(now_mono)
        data_disp_reason = self._data_disp_reason_locked(now_mono)
        frozen_reason = self._execution_frozen_reason_locked(now_mono)
        required_occupancy_reason = (
            occupancy_reason if self.observe_occupancy else "")
        reason = self._first_required_reason(
            trajectory_reason, odom_reason, data_disp_reason,
            frozen_reason, raw_reason, required_occupancy_reason)
        complete = not reason
        detail = (
            "shadow_observer:complete_unbound_trajectory"
            if complete else "shadow_observer:" + reason)

        trajectory_age = (
            -1.0 if self.trajectory_received_mono is None else
            max(0.0, now_mono - self.trajectory_received_mono))
        trajectory_update_fresh = (
            self.trajectory_received_mono is not None
            and 0.0 <= now_mono - self.trajectory_received_mono
            <= self.trajectory_update_timeout)
        execution_age = -1.0
        duration = -1.0
        sample_count = 0
        trajectory_id = 0
        if self.trajectory is not None:
            trajectory_id = int(self.trajectory["trajectory_id"])
            duration = float(self.trajectory["duration"])
            sample_count = int(self.trajectory["sample_count"])
            execution_age = self._effective_execution_age_locked()
        raw_age = (-1.0 if self.raw_received_mono is None else
                   max(0.0, now_mono - self.raw_received_mono))
        raw_after_trajectory = (
            self.raw_received_mono is not None
            and self.trajectory_received_mono is not None
            and self.raw_received_mono >= self.trajectory_received_mono)

        array = DiagnosticArray()
        array.header.stamp = rospy.Time.now()
        status = DiagnosticStatus()
        status.name = "hand_up_follow_scan_adapter/trajectory_observer"
        status.hardware_id = "scan_planner"
        invalid_tokens = (
            "decode_", "mismatch", "nonfinite", "invalid",
            "rollback", "conflict", "out_of_range", "nonpositive")
        status.level = (
            DiagnosticStatus.OK if complete else
            DiagnosticStatus.ERROR
            if any(token in reason for token in invalid_tokens)
            else DiagnosticStatus.WARN)
        status.message = detail
        status.values = [
            KeyValue("motion_authority", "false"),
            KeyValue("goal_binding", "unavailable_upstream"),
            KeyValue("fsm_state", "unobservable_upstream"),
            KeyValue("planning_frame", self.planning_frame),
            KeyValue("trajectory_frame_source", "adapter_runtime_contract"),
            KeyValue("trajectory_representation", "sampled_de_boor_path"),
            KeyValue("trajectory_valid", bool_text(not trajectory_reason)),
            KeyValue("trajectory_id", str(trajectory_id)),
            KeyValue("trajectory_age", "%.6f" % trajectory_age),
            KeyValue("trajectory_update_fresh",
                     bool_text(trajectory_update_fresh)),
            KeyValue("trajectory_update_reason",
                     "ok" if trajectory_update_fresh
                     else "trajectory_update_stale"),
            KeyValue("trajectory_execution_age", "%.6f" % execution_age),
            KeyValue("trajectory_duration", "%.6f" % duration),
            KeyValue("trajectory_sample_count", str(sample_count)),
            KeyValue("trajectory_reason", trajectory_reason or "ok"),
            KeyValue("odom_fresh", bool_text(not odom_reason)),
            KeyValue("odom_reason", odom_reason or "ok"),
            KeyValue("occupancy_observation_enabled",
                     bool_text(self.observe_occupancy)),
            KeyValue("occupancy_fresh", bool_text(
                self.observe_occupancy and not occupancy_reason)),
            KeyValue("occupancy_reason", occupancy_reason or "ok"),
            KeyValue("occupancy_stamp_policy",
                     "wall_receipt_upstream_stamp_unusable"),
            KeyValue("raw_fresh", bool_text(not raw_reason)),
            KeyValue("raw_after_trajectory", bool_text(raw_after_trajectory)),
            KeyValue("raw_age", "%.6f" % raw_age),
            KeyValue("raw_reason", raw_reason or "ok"),
            KeyValue("fsm_heartbeat_fresh", bool_text(not data_disp_reason)),
            KeyValue("fsm_heartbeat_reason", data_disp_reason or "ok"),
            KeyValue("execution_frozen_fresh", bool_text(not frozen_reason)),
            KeyValue("execution_frozen", bool_text(
                bool(self.execution_frozen)
                if not frozen_reason else False)),
            KeyValue("execution_frozen_reason", frozen_reason or "ok"),
            KeyValue("observation_complete", bool_text(complete)),
            KeyValue("reason", reason or "ok"),
            KeyValue("detail", detail)]
        array.status.append(status)
        return array, bool(trajectory_reason)

    def publish_snapshot(self):
        publish_empty = False
        with self.lock:
            diagnostics, trajectory_invalid = self._diagnostics_locked(
                time.monotonic())
            if trajectory_invalid:
                revision = self._revoke_path_locked()
                if revision is not None:
                    publish_empty = (self._empty_path(), revision)
        if publish_empty:
            self._publish_path(*publish_empty)
        self.diagnostics_publisher.publish(diagnostics)

    def run_worker(self):
        period = 1.0 / self.publish_rate
        while not self.stop_event.wait(period):
            if rospy.is_shutdown():
                break
            self.publish_snapshot()

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
            self._revoke_path_locked()
        if (self.worker.is_alive()
                and threading.current_thread() is not self.worker):
            self.worker.join(timeout=min(1.0, 2.0 / self.publish_rate))
        # Callback Path publications take this same lock and recheck shutdown,
        # making this unconditional empty Path the final publication.
        with self.publish_lock:
            try:
                self.path_publisher.publish(self._empty_path())
            except rospy.ROSException:
                pass


def main():
    rospy.init_node("scan_trajectory_observer_node")
    ScanTrajectoryObserverNode()
    rospy.spin()


if __name__ == "__main__":
    main()
