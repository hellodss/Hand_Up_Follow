#!/usr/bin/env python3
"""Exercise the SCAN observer without installing the optional overlay."""

import copy
import math
import struct
import threading
import time
import unittest

import genpy
import rosgraph
import rospy
import rostest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool


BSPLINE_MD5 = "b352d4f7278a546180de67cbe6793e49"
DATA_DISP_MD5 = "8cc3ee9eb5e91a9074c1e70ea8f247fa"


class _SyntheticWireMessage(genpy.Message):
    """Minimal publisher class whose bytes follow an external ROS datatype."""

    __slots__ = ["payload"]
    _slot_types = ["uint8[]"]
    _has_header = False

    def __init__(self, payload=b""):
        self.payload = payload

    def serialize(self, stream):
        stream.write(self.payload)

    def deserialize(self, payload):
        self.payload = bytes(payload)
        return self


class SyntheticBspline(_SyntheticWireMessage):
    _type = "scan_planner/Bspline"
    _md5sum = BSPLINE_MD5
    _full_text = """int32 order
int64 traj_id
time start_time
float64[] knots
geometry_msgs/Point[] pos_pts
float64[] yaw_pts
float64 yaw_dt
"""


class SyntheticDataDisp(_SyntheticWireMessage):
    _type = "scan_planner/DataDisp"
    _md5sum = DATA_DISP_MD5
    _full_text = """std_msgs/Header header
float64 a
float64 b
float64 c
float64 d
float64 e
"""


def _float64_array(values):
    values = tuple(float(value) for value in values)
    return struct.pack("<I", len(values)) + (
        struct.pack("<%dd" % len(values), *values) if values else b"")


def make_bspline_payload(trajectory_id, stamp, points=None, knots=None,
                         order=3, yaw_points=(), yaw_dt=0.0):
    if points is None:
        points = (
            (0.00, 0.00, 0.40),
            (0.02, 0.00, 0.40),
            (0.04, 0.01, 0.40),
            (0.06, 0.02, 0.40),
            (0.08, 0.03, 0.40),
            (0.10, 0.04, 0.40),
            (0.12, 0.05, 0.40),
            (0.14, 0.06, 0.40),
        )
    if knots is None:
        knots = tuple(-0.30 + 0.10 * index for index in range(12))
    payload = struct.pack(
        "<iqII", int(order), int(trajectory_id),
        int(stamp.secs), int(stamp.nsecs))
    payload += _float64_array(knots)
    payload += struct.pack("<I", len(points))
    for point in points:
        payload += struct.pack("<ddd", *point)
    payload += _float64_array(yaw_points)
    payload += struct.pack("<d", float(yaw_dt))
    return payload


def make_data_disp_payload(sequence, stamp):
    # Header.seq + Header.stamp + empty Header.frame_id + five finite fields.
    return (struct.pack(
        "<IIII", int(sequence), int(stamp.secs), int(stamp.nsecs), 0)
        + struct.pack("<ddddd", 0.0, 0.0, 0.0, 0.0, 0.0))


class ScanTrajectoryObserverTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.paths = []
        self.diagnostics = []
        self.data_sequence = 0

        self.bspline_publisher = rospy.Publisher(
            "/scan_trajectory_observer_test/bspline",
            SyntheticBspline, queue_size=10)
        self.data_publisher = rospy.Publisher(
            "/scan_trajectory_observer_test/data_display",
            SyntheticDataDisp, queue_size=10)
        self.odom_publisher = rospy.Publisher(
            "/scan_trajectory_observer_test/odom", Odometry, queue_size=10)
        self.raw_publisher = rospy.Publisher(
            "/scan_trajectory_observer_test/raw_cmd_vel", Twist,
            queue_size=10)
        self.frozen_publisher = rospy.Publisher(
            "/scan_trajectory_observer_test/execution_frozen", Bool,
            queue_size=10)

        rospy.Subscriber(
            "/scan_trajectory_observer_test/path", Path,
            self.on_path, queue_size=100)
        rospy.Subscriber(
            "/scan_trajectory_observer_test/diagnostics", DiagnosticArray,
            self.on_diagnostics, queue_size=100)

    def on_path(self, message):
        with self.lock:
            self.paths.append((time.monotonic(), copy.deepcopy(message)))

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

    def latest_path(self):
        with self.lock:
            return copy.deepcopy(self.paths[-1][1]) if self.paths else None

    def latest_diagnostic(self):
        with self.lock:
            if not self.diagnostics:
                return None, {}
            message = copy.deepcopy(self.diagnostics[-1][1])
        if not message.status:
            return None, {}
        status = message.status[0]
        return status, {item.key: item.value for item in status.values}

    def diagnostic_reason_is(self, reason):
        _status, values = self.latest_diagnostic()
        return values.get("reason") == reason

    @staticmethod
    def make_odom(stamp):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.z = 0.40
        odom.pose.pose.orientation.w = 1.0
        return odom

    @staticmethod
    def make_raw():
        command = Twist()
        command.linear.x = 0.18
        command.linear.y = -0.04
        command.angular.z = 0.10
        return command

    def publish_support(self, publish_data=True, publish_odom=True,
                        publish_raw=True, publish_frozen=True,
                        frozen_value=False):
        stamp = rospy.Time.now()
        if publish_data:
            self.data_sequence += 1
            self.data_publisher.publish(SyntheticDataDisp(
                make_data_disp_payload(self.data_sequence, stamp)))
        if publish_odom:
            self.odom_publisher.publish(self.make_odom(stamp))
        if publish_raw:
            self.raw_publisher.publish(self.make_raw())
        if publish_frozen:
            self.frozen_publisher.publish(Bool(data=bool(frozen_value)))

    def publish_for(self, duration, trajectory_payload=None,
                    publish_data=True, publish_odom=True,
                    publish_raw=True, publish_frozen=True,
                    frozen_value=False, period=0.015):
        started = time.monotonic()
        while (time.monotonic() - started < duration
               and not rospy.is_shutdown()):
            if trajectory_payload is not None:
                self.bspline_publisher.publish(
                    SyntheticBspline(trajectory_payload))
            self.publish_support(
                publish_data=publish_data, publish_odom=publish_odom,
                publish_raw=publish_raw, publish_frozen=publish_frozen,
                frozen_value=frozen_value)
            time.sleep(period)
        return started

    def publish_new_trajectory(self, trajectory_id, points=None):
        payload = make_bspline_payload(
            trajectory_id, rospy.Time.now(), points=points)
        self.bspline_publisher.publish(SyntheticBspline(payload))
        # A raw Twist seen before a trajectory is intentionally insufficient.
        time.sleep(0.025)
        self.publish_for(0.14)
        return payload

    def assert_empty_path(self, label):
        self.wait_until(
            lambda: (self.latest_path() is not None
                     and not self.latest_path().poses),
            0.7, label)

    def assert_graph_isolation(self):
        publisher_state, _subscribers, _services = rosgraph.Master(
            rospy.get_name()).getSystemState()
        publishers = dict(publisher_state)
        observer = "/scan_trajectory_observer_node"
        for topic in ("/follow/command", "/cmd_vel", "/follow/test_cmd_vel",
                      "/follow/scan/raw_cmd_vel"):
            self.assertNotIn(
                observer, publishers.get(topic, []),
                "trajectory observer publishes forbidden topic %s" % topic)
        self.assertEqual(
            publishers.get("/scan_trajectory_observer_test/path", []),
            [observer])
        self.assertEqual(
            publishers.get(
                "/scan_trajectory_observer_test/diagnostics", []),
            [observer])

    def test_bounded_shadow_trajectory_contract(self):
        self.wait_until(
            lambda: (self.bspline_publisher.get_num_connections() > 0
                     and self.data_publisher.get_num_connections() > 0
                     and self.odom_publisher.get_num_connections() > 0
                     and self.raw_publisher.get_num_connections() > 0
                     and self.frozen_publisher.get_num_connections() > 0),
            4.0, "observer did not subscribe to all synthetic inputs")

        initial_payload = self.publish_new_trajectory(11)
        self.wait_until(
            lambda: (self.latest_path() is not None
                     and len(self.latest_path().poses) >= 2),
            1.0, "valid B-spline was not sampled")
        path = self.latest_path()
        self.assertEqual(path.header.frame_id, "odom")
        self.assertTrue(all(
            pose.header.frame_id == "odom"
            and math.isfinite(pose.pose.position.x)
            and math.isfinite(pose.pose.position.y)
            and math.isfinite(pose.pose.position.z)
            for pose in path.poses))
        self.wait_until(
            lambda: self.diagnostic_reason_is("ok"), 1.0,
            "complete synthetic inputs did not become observable")
        status, values = self.latest_diagnostic()
        self.assertEqual(status.message,
                         "shadow_observer:complete_unbound_trajectory")
        self.assertEqual(values.get("motion_authority"), "false")
        self.assertEqual(values.get("goal_binding"),
                         "unavailable_upstream")
        self.assertEqual(values.get("fsm_state"),
                         "unobservable_upstream")
        self.assertEqual(values.get("trajectory_valid"), "true")
        self.assertEqual(values.get("trajectory_id"), "11")
        self.assertEqual(values.get("raw_after_trajectory"), "true")
        self.assertEqual(values.get("observation_complete"), "true")
        self.assertEqual(values.get("occupancy_observation_enabled"), "false")
        self.assertEqual(values.get("occupancy_reason"),
                         "observation_disabled")

        # A native trajectory is normally emitted once, so an update-age
        # warning is informational while the execution window is still open.
        # Exact replay cannot make that update age look fresh.
        self.publish_for(0.22, trajectory_payload=initial_payload)
        self.wait_until(
            lambda: (self.diagnostic_reason_is("ok")
                     and self.latest_diagnostic()[1].get(
                         "trajectory_update_fresh") == "false"),
            0.7, "trajectory update age incorrectly changed validity")
        self.assertTrue(self.latest_path() is not None
                        and self.latest_path().poses)

        # Lifecycle validity has independent ROS-time and monotonic-wall
        # deadlines. Replaying identical bytes cannot extend either deadline.
        self.publish_for(0.25, trajectory_payload=initial_payload)
        self.wait_until(
            lambda: self.diagnostic_reason_is("trajectory_wall_expired"),
            0.7, "duplicate trajectory replay extended wall deadline")
        self.assert_empty_path(
            "trajectory wall deadline did not clear the latched Path")

        self.publish_new_trajectory(12)
        self.wait_until(
            lambda: self.diagnostic_reason_is("ok"), 0.8,
            "higher trajectory id did not recover observer")

        # Equal-id mutation revokes the visible path and remains latched even
        # if the original bytes are replayed afterwards.
        conflict_points = (
            (0.00, 0.00, 0.40), (0.02, 0.00, 0.40),
            (0.04, 0.01, 0.40), (0.06, 0.02, 0.40),
            (0.08, 0.03, 0.40), (0.10, 0.04, 0.40),
            (0.12, 0.05, 0.40), (0.80, 0.60, 0.40))
        conflict = make_bspline_payload(
            12, rospy.Time.now(), points=conflict_points)
        self.bspline_publisher.publish(SyntheticBspline(conflict))
        self.publish_for(0.08)
        self.wait_until(
            lambda: self.diagnostic_reason_is("trajectory_id_conflict"),
            0.7, "same-id payload conflict was not rejected")
        self.assert_empty_path("same-id conflict did not revoke Path")
        self.bspline_publisher.publish(SyntheticBspline(conflict))
        self.publish_for(0.08)
        self.assertTrue(self.diagnostic_reason_is("trajectory_id_conflict"))

        # A malformed higher id consumes its order slot.  Correcting that same
        # id is a conflict; only another strictly higher id can recover.
        bad_points = list(conflict_points)
        bad_points[-1] = (float("nan"), 0.0, 0.40)
        malformed = make_bspline_payload(
            13, rospy.Time.now(), points=bad_points)
        self.bspline_publisher.publish(SyntheticBspline(malformed))
        self.publish_for(0.08)
        self.wait_until(
            lambda: self.diagnostic_reason_is(
                "trajectory_control_point_nonfinite"),
            0.7, "nonfinite control point was not rejected")
        corrected = make_bspline_payload(13, rospy.Time.now())
        self.bspline_publisher.publish(SyntheticBspline(corrected))
        self.publish_for(0.08)
        self.wait_until(
            lambda: self.diagnostic_reason_is("trajectory_id_conflict"),
            0.7, "malformed trajectory id was reused")

        self.publish_new_trajectory(14)
        self.wait_until(lambda: self.diagnostic_reason_is("ok"), 0.8,
                        "valid id after malformed input did not recover")

        rollback = make_bspline_payload(13, rospy.Time.now())
        self.bspline_publisher.publish(SyntheticBspline(rollback))
        self.publish_for(0.08)
        self.wait_until(
            lambda: self.diagnostic_reason_is("trajectory_id_rollback"),
            0.7, "trajectory id rollback was not rejected")
        self.assert_empty_path("trajectory rollback did not revoke Path")

        # Each independent runtime heartbeat has its own wall-time watchdog.
        self.publish_new_trajectory(15)
        self.publish_for(0.17, publish_data=False)
        self.wait_until(
            lambda: self.diagnostic_reason_is("fsm_heartbeat_stale"),
            0.6, "planner heartbeat dropout was not diagnosed")

        self.publish_new_trajectory(16)
        self.publish_for(0.19, publish_odom=False)
        self.wait_until(
            lambda: self.diagnostic_reason_is("odom_stale"),
            0.6, "odom receipt dropout was not diagnosed")

        self.publish_new_trajectory(17)
        self.publish_for(0.16, publish_raw=False)
        self.wait_until(
            lambda: self.diagnostic_reason_is("raw_stale"),
            0.6, "raw command dropout was not diagnosed")

        # A fresh true execution-frozen heartbeat pauses both the monotonic
        # deadline and effective ROS execution age.  It must remain observable
        # across the trajectory's original duration, then consume only the
        # remaining budget after a fresh false transition.
        self.publish_new_trajectory(18)
        self.publish_for(0.65, frozen_value=True)
        self.wait_until(
            lambda: (self.diagnostic_reason_is("ok")
                     and self.latest_diagnostic()[1].get(
                         "execution_frozen") == "true"
                     and self.latest_diagnostic()[1].get(
                         "trajectory_valid") == "true"),
            0.7, "fresh execution freeze did not pause trajectory lifecycle")
        self.assertTrue(self.latest_path() is not None
                        and self.latest_path().poses)
        self.publish_for(0.48, frozen_value=False)
        self.wait_until(
            lambda: self.diagnostic_reason_is("trajectory_wall_expired"),
            0.7, "unfrozen trajectory did not consume remaining wall budget")
        self.assert_empty_path("unfrozen expiry did not clear Path")

        self.publish_new_trajectory(19)
        self.publish_for(0.16, publish_frozen=False)
        self.wait_until(
            lambda: self.diagnostic_reason_is("execution_frozen_stale"),
            0.6, "execution-frozen heartbeat dropout was not diagnosed")

        self.assert_graph_isolation()


if __name__ == "__main__":
    rospy.init_node("scan_trajectory_observer_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_trajectory_observer",
        ScanTrajectoryObserverTest)
