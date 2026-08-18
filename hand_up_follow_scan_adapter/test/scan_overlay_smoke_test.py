#!/usr/bin/env python3
"""Explicit end-to-end smoke test for the pinned SCAN overlay.

This file is intentionally not registered with CMake/CTest: it requires the
optional external scan_ws overlay.  It publishes only synthetic sensor and
goal inputs, observes SCAN's isolated outputs, and never publishes a robot
motion command.
"""

import copy
import math
import os
import threading
import time
import unittest
import xmlrpc.client

import rosgraph
import rosnode
import rospy
import rostest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2

from hand_up_follow.msg import PlannerCommand, PlannerGoal


EXPECTED_BSPLINE_TYPE = "scan_planner/Bspline"
EXPECTED_BSPLINE_MD5 = "b352d4f7278a546180de67cbe6793e49"
FORBIDDEN_MOTION_TOPICS = (
    "/cmd_vel", "/follow/command", "/follow/test_cmd_vel")
RUNTIME_NODES = (
    "/scan_planner_node",
    "/closed_loop_controller",
    "/scan_goal_bridge_node",
    "/scan_shadow_monitor_node",
    "/scan_trajectory_observer_node",
)


class ScanOverlaySmokeTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.sequence = 0
        self.bspline_count = 0
        self.bspline_header = {}
        self.bspline_received_mono = None
        self.path = None
        self.path_received_mono = None
        self.raw_count = 0
        self.raw_after_bspline_count = 0
        self.raw_after_bspline_max_norm = 0.0
        self.runtime_diagnostics = None
        self.shadow_diagnostics = None
        self.runtime_fault_events = set()
        self.shadow_fault_events = set()
        self.shadow_command = None
        self.native_goal = None
        self.native_goal_count = 0

        self.startup_timeout = float(rospy.get_param(
            "~startup_timeout", 35.0))
        self.run_fault_checks = bool(rospy.get_param(
            "~run_fault_checks", True))
        self.input_publish_rate = float(rospy.get_param(
            "~input_publish_rate", 10.0))
        self.resource_stabilization_seconds = float(rospy.get_param(
            "~resource_stabilization_seconds", 3.0))
        self.resource_sample_seconds = float(rospy.get_param(
            "~resource_sample_seconds", 5.0))
        self.max_total_rss_mb = float(rospy.get_param(
            "~max_total_rss_mb", 1800.0))
        self.max_total_cpu_percent = float(rospy.get_param(
            "~max_total_cpu_percent", 500.0))
        self.max_normalized_cpu_percent = float(rospy.get_param(
            "~max_normalized_cpu_percent", 85.0))
        self.min_available_memory_mb = float(rospy.get_param(
            "~min_available_memory_mb", 384.0))
        if (not math.isfinite(self.input_publish_rate)
                or not 2.0 <= self.input_publish_rate <= 50.0):
            raise AssertionError("input_publish_rate must be in [2, 50] Hz")
        if (not math.isfinite(self.resource_stabilization_seconds)
                or self.resource_stabilization_seconds < 0.0):
            raise AssertionError("resource stabilization time is invalid")
        if (not math.isfinite(self.resource_sample_seconds)
                or self.resource_sample_seconds < 1.0):
            raise AssertionError("resource sample time must be >= 1 second")

        self.goal_publisher = rospy.Publisher(
            "/scan_overlay_smoke/planner_goal", PlannerGoal, queue_size=10)
        self.odom_publisher = rospy.Publisher(
            "/scan_overlay_smoke/odom", Odometry, queue_size=10)
        self.sensor_pose_publisher = rospy.Publisher(
            "/scan_overlay_smoke/sensor_pose", Odometry, queue_size=10)
        self.cloud_publisher = rospy.Publisher(
            "/scan_overlay_smoke/cloud", PointCloud2, queue_size=10)

        rospy.Subscriber(
            "/follow/scan/planning/bspline", rospy.AnyMsg,
            self.on_bspline, queue_size=20)
        rospy.Subscriber(
            "/follow/scan/shadow/trajectory", Path,
            self.on_path, queue_size=20)
        rospy.Subscriber(
            "/follow/scan/raw_cmd_vel", Twist,
            self.on_raw, queue_size=100)
        rospy.Subscriber(
            "/follow/scan/shadow/runtime_diagnostics", DiagnosticArray,
            self.on_runtime_diagnostics, queue_size=20)
        rospy.Subscriber(
            "/follow/scan/diagnostics", DiagnosticArray,
            self.on_shadow_diagnostics, queue_size=20)
        rospy.Subscriber(
            "/follow/planner/scan_planner/shadow_command", PlannerCommand,
            self.on_shadow_command, queue_size=20)
        rospy.Subscriber(
            "/follow/scan/goal", PoseStamped,
            self.on_native_goal, queue_size=20)

        self.publisher_thread = threading.Thread(
            target=self.publish_inputs,
            name="scan_overlay_smoke_inputs", daemon=True)
        self.publisher_thread.start()

    def tearDown(self):
        self.stop_event.set()
        if self.publisher_thread.is_alive():
            self.publisher_thread.join(timeout=1.0)

    @staticmethod
    def wait_until(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.02)
        if not predicate():
            raise AssertionError(label)

    @staticmethod
    def diagnostic_values(message, expected_name):
        if message is None:
            return None, {}
        for status in message.status:
            if status.name == expected_name:
                return status, {
                    value.key: value.value for value in status.values}
        return None, {}

    def latest_runtime(self):
        with self.lock:
            message = copy.deepcopy(self.runtime_diagnostics)
        return self.diagnostic_values(
            message, "hand_up_follow_scan_adapter/trajectory_observer")

    def latest_shadow(self):
        with self.lock:
            message = copy.deepcopy(self.shadow_diagnostics)
        return self.diagnostic_values(
            message, "hand_up_follow_scan_adapter/shadow_monitor")

    def on_bspline(self, message):
        now_mono = time.monotonic()
        header = dict(message._connection_header or {})
        with self.lock:
            self.bspline_count += 1
            self.bspline_header = header
            self.bspline_received_mono = now_mono

    def on_path(self, message):
        if not message.poses:
            return
        with self.lock:
            self.path = copy.deepcopy(message)
            self.path_received_mono = time.monotonic()

    def on_raw(self, message):
        values = (
            message.linear.x, message.linear.y, message.linear.z,
            message.angular.x, message.angular.y, message.angular.z)
        norm = math.sqrt(sum(float(value) ** 2 for value in values))
        now_mono = time.monotonic()
        with self.lock:
            self.raw_count += 1
            if (self.bspline_received_mono is not None
                    and now_mono >= self.bspline_received_mono):
                self.raw_after_bspline_count += 1
                self.raw_after_bspline_max_norm = max(
                    self.raw_after_bspline_max_norm, norm)

    def on_runtime_diagnostics(self, message):
        with self.lock:
            self.runtime_diagnostics = copy.deepcopy(message)
            status, values = self.diagnostic_values(
                message,
                "hand_up_follow_scan_adapter/trajectory_observer")
            if status is not None:
                for key in (
                        "fsm_heartbeat_reason", "raw_reason",
                        "execution_frozen_reason"):
                    self.runtime_fault_events.add(
                        (key, values.get(key, "missing")))

    def on_shadow_diagnostics(self, message):
        with self.lock:
            self.shadow_diagnostics = copy.deepcopy(message)
            status, values = self.diagnostic_values(
                message, "hand_up_follow_scan_adapter/shadow_monitor")
            if status is not None:
                self.shadow_fault_events.add((
                    "raw_command_reason",
                    values.get("raw_command_reason", "missing")))

    def on_shadow_command(self, message):
        with self.lock:
            self.shadow_command = copy.deepcopy(message)

    def on_native_goal(self, message):
        with self.lock:
            self.native_goal = copy.deepcopy(message)
            self.native_goal_count += 1

    @staticmethod
    def make_odom(stamp, child_frame):
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.child_frame_id = child_frame
        message.pose.pose.position.z = 0.40
        message.pose.pose.orientation.w = 1.0
        return message

    def make_goal(self, stamp):
        self.sequence += 1
        message = PlannerGoal()
        message.header.seq = self.sequence
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.selection_header.seq = self.sequence
        message.selection_header.stamp = stamp
        message.selection_header.frame_id = "odom"
        message.target_header.seq = self.sequence
        message.target_header.stamp = stamp
        message.target_header.frame_id = "odom"
        message.manager_epoch = 20260815
        message.revision = 1
        message.sequence = self.sequence
        message.goal_generation = 1
        message.state = PlannerGoal.STATE_ACTIVE
        message.valid = True
        message.policy = "scan_overlay_smoke"
        message.mode = PlannerGoal.MODE_FOLLOW
        message.target_state = PlannerGoal.TARGET_TRACKED
        message.target_source = PlannerGoal.SOURCE_VISUAL_RANGE
        message.target_track_id = 1
        message.target_pose.position.x = 2.0
        message.target_pose.position.z = 0.40
        message.target_pose.orientation.w = 1.0
        message.goal_pose.position.x = 1.5
        message.goal_pose.position.z = 0.40
        message.goal_pose.orientation.w = 1.0
        message.standoff_distance = 0.5
        message.target_distance = 2.0
        message.position_variance = 0.01
        message.target_confidence = 1.0
        message.goal_reached = False
        message.detail = "explicit_scan_overlay_smoke"
        return message

    def publish_inputs(self):
        period = 1.0 / self.input_publish_rate
        while not self.stop_event.wait(period) and not rospy.is_shutdown():
            stamp = rospy.Time.now()
            odom = self.make_odom(stamp, "base_link")
            sensor_pose = self.make_odom(stamp, "lidar")
            cloud_header = copy.deepcopy(sensor_pose.header)
            cloud_header.frame_id = "lidar"
            # The target lies on +x.  This single return lies on -y, so it
            # initializes the lidar occupancy path without obstructing the
            # synthetic target corridor.
            cloud = point_cloud2.create_cloud_xyz32(
                cloud_header, [(0.0, -4.0, 0.0)])
            self.odom_publisher.publish(odom)
            self.sensor_pose_publisher.publish(sensor_pose)
            self.cloud_publisher.publish(cloud)
            self.goal_publisher.publish(self.make_goal(stamp))

    def pipeline_complete(self):
        with self.lock:
            path = copy.deepcopy(self.path)
            shadow_command = copy.deepcopy(self.shadow_command)
            native_goal = copy.deepcopy(self.native_goal)
            raw_count = self.raw_after_bspline_count
            raw_norm = self.raw_after_bspline_max_norm
            header = dict(self.bspline_header)
        runtime_status, runtime = self.latest_runtime()
        shadow_status, shadow = self.latest_shadow()
        return bool(
            header.get("type") == EXPECTED_BSPLINE_TYPE
            and header.get("md5sum") == EXPECTED_BSPLINE_MD5
            and path is not None and len(path.poses) >= 2
            and path.header.frame_id == "odom"
            and raw_count > 0 and raw_norm > 1.0e-5
            and runtime_status is not None
            and runtime.get("observation_complete") == "true"
            and runtime.get("reason") == "ok"
            and runtime.get("motion_authority") == "false"
            and runtime.get("goal_binding") == "unavailable_upstream"
            and runtime.get("trajectory_valid") == "true"
            and runtime.get("raw_after_trajectory") == "true"
            and shadow_status is not None
            and shadow_status.message == "shadow_only:ready_unbound_raw_twist"
            and shadow.get("motion_authority") == "false"
            and native_goal is not None
            and native_goal.header.frame_id == "odom"
            and shadow_command is not None
            and not shadow_command.valid
            and not shadow_command.has_target
            and shadow_command.goal_generation == 0)

    @staticmethod
    def graph_state():
        publishers, subscribers, services = rosgraph.Master(
            rospy.get_name()).getSystemState()
        return dict(publishers), dict(subscribers), dict(services)

    def assert_graph_isolation(self):
        publishers, _subscribers, _services = self.graph_state()
        for topic in FORBIDDEN_MOTION_TOPICS:
            self.assertEqual(
                publishers.get(topic, []), [],
                "forbidden motion topic has publishers: %s=%s" % (
                    topic, publishers.get(topic, [])))
        self.assertEqual(
            publishers.get("/follow/scan/planning/bspline", []),
            ["/scan_planner_node"])
        self.assertEqual(
            publishers.get("/follow/scan/raw_cmd_vel", []),
            ["/closed_loop_controller"])
        self.assertEqual(
            publishers.get("/follow/scan/shadow/trajectory", []),
            ["/scan_trajectory_observer_node"])

    @staticmethod
    def node_pid(node_name):
        master = rosgraph.Master(rospy.get_name())
        uri = rosnode.get_api_uri(master, node_name, skip_cache=True)
        if not uri:
            raise AssertionError("node has no XML-RPC URI: %s" % node_name)
        code, message, pid = xmlrpc.client.ServerProxy(uri).getPid(
            rospy.get_name())
        if code != 1 or int(pid) <= 0:
            raise AssertionError(
                "node PID lookup failed: %s: %s" % (node_name, message))
        return int(pid)

    @staticmethod
    def process_sample(pid):
        with open("/proc/%d/stat" % pid, "r", encoding="utf-8") as stream:
            fields = stream.read().split()
        ticks = int(fields[13]) + int(fields[14])
        rss_kb = 0
        with open("/proc/%d/status" % pid, "r", encoding="utf-8") as stream:
            for line in stream:
                if line.startswith("VmRSS:"):
                    rss_kb = int(line.split()[1])
                    break
        return ticks, rss_kb

    @staticmethod
    def available_memory_mb():
        with open("/proc/meminfo", "r", encoding="utf-8") as stream:
            for line in stream:
                if line.startswith("MemAvailable:"):
                    return float(line.split()[1]) / 1024.0
        raise AssertionError("MemAvailable is absent from /proc/meminfo")

    def sample_resources(self):
        pids = {name: self.node_pid(name) for name in RUNTIME_NODES}
        # Avoid treating startup allocation or the first trajectory optimizer
        # burst as steady-state CPU. Inputs continue at their configured rate.
        if self.resource_stabilization_seconds > 0.0:
            time.sleep(self.resource_stabilization_seconds)
        with self.lock:
            bspline_count_before = self.bspline_count
            native_goal_count_before = self.native_goal_count
            raw_count_before = self.raw_count
        before = {name: self.process_sample(pid)
                  for name, pid in pids.items()}
        started = time.monotonic()
        time.sleep(self.resource_sample_seconds)
        elapsed = time.monotonic() - started
        after = {name: self.process_sample(pid)
                 for name, pid in pids.items()}
        with self.lock:
            bspline_count_after = self.bspline_count
            native_goal_count_after = self.native_goal_count
            raw_count_after = self.raw_count
        ticks_per_second = float(os.sysconf("SC_CLK_TCK"))
        cpu_percent = {
            name: (max(0, after[name][0] - before[name][0])
                   / ticks_per_second / elapsed * 100.0)
            for name in pids}
        rss_mb = {
            name: after[name][1] / 1024.0 for name in pids}
        total_cpu_percent = sum(cpu_percent.values())
        total_rss_mb = sum(rss_mb.values())
        available_mb = self.available_memory_mb()
        logical_cpus = int(os.cpu_count() or 1)
        normalized_cpu_percent = total_cpu_percent / logical_cpus
        bspline_hz = (
            bspline_count_after - bspline_count_before) / elapsed
        native_goal_hz = (
            native_goal_count_after - native_goal_count_before) / elapsed
        raw_hz = (raw_count_after - raw_count_before) / elapsed
        rospy.loginfo(
            "SCAN_OVERLAY_RESOURCE nodes=%d rss_mb=%.1f cpu_percent=%.1f "
            "normalized_cpu_percent=%.1f logical_cpus=%d "
            "mem_available_mb=%.1f interval_s=%.3f input_hz=%.1f "
            "native_goal_hz=%.3f bspline_hz=%.3f raw_hz=%.3f "
            "per_node_cpu=%s per_node_rss_mb=%s",
            len(pids), total_rss_mb, total_cpu_percent,
            normalized_cpu_percent, logical_cpus, available_mb, elapsed,
            self.input_publish_rate, native_goal_hz, bspline_hz, raw_hz,
            ",".join("%s:%.1f" % (name, cpu_percent[name])
                     for name in sorted(cpu_percent)),
            ",".join("%s:%.1f" % (name, rss_mb[name])
                     for name in sorted(rss_mb)))
        self.assertLessEqual(total_rss_mb, self.max_total_rss_mb)
        self.assertLessEqual(total_cpu_percent, self.max_total_cpu_percent)
        self.assertLessEqual(
            normalized_cpu_percent, self.max_normalized_cpu_percent)
        self.assertGreaterEqual(available_mb, self.min_available_memory_mb)

    @staticmethod
    def kill_node(node_name):
        succeeded, failed = rosnode.kill_nodes([node_name])
        if node_name not in succeeded or failed:
            raise AssertionError(
                "failed to stop %s: succeeded=%s failed=%s" % (
                    node_name, succeeded, failed))

    def planner_fault_observed(self, raw_count_before):
        _status, values = self.latest_runtime()
        with self.lock:
            raw_count = self.raw_count
        return bool(
            values.get("fsm_heartbeat_fresh") == "false"
            and values.get("fsm_heartbeat_reason")
            == "fsm_heartbeat_stale"
            and values.get("raw_fresh") == "true"
            and raw_count > raw_count_before)

    def controller_fault_observed(self):
        with self.lock:
            runtime_events = set(self.runtime_fault_events)
            shadow_events = set(self.shadow_fault_events)
            shadow_command = copy.deepcopy(self.shadow_command)
        shadow_raw_revoked = any(
            ("raw_command_reason", reason) in shadow_events
            for reason in ("raw_command_stale", "no_raw_command"))
        return bool(
            ("raw_reason", "raw_stale") in runtime_events
            and ("execution_frozen_reason", "execution_frozen_stale")
            in runtime_events
            and shadow_raw_revoked
            and shadow_command is not None
            and not shadow_command.valid
            and not shadow_command.has_target
            and shadow_command.goal_generation == 0
            and float(shadow_command.vx) == 0.0
            and float(shadow_command.vy) == 0.0
            and float(shadow_command.wz) == 0.0)

    def wait_for_controller_fault(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.controller_fault_observed():
                return
            time.sleep(0.02)
        runtime_status, runtime = self.latest_runtime()
        shadow_status, shadow = self.latest_shadow()
        with self.lock:
            runtime_events = sorted(self.runtime_fault_events)
            shadow_events = sorted(self.shadow_fault_events)
            shadow_command = copy.deepcopy(self.shadow_command)
        raise AssertionError(
            "controller death did not produce all independent dropout "
            "events; runtime_status=%s runtime=%s shadow_status=%s "
            "shadow=%s shadow_command=%s runtime_events=%s "
            "shadow_events=%s" % (
                getattr(runtime_status, "message", None), runtime,
                getattr(shadow_status, "message", None), shadow,
                shadow_command, runtime_events, shadow_events))

    def test_real_overlay_shadow_pipeline(self):
        self.wait_until(
            self.pipeline_complete, self.startup_timeout,
            "real SCAN overlay did not produce the complete isolated "
            "Bspline -> Path -> raw Twist -> diagnostics pipeline")
        self.assert_graph_isolation()
        self.sample_resources()

        if self.run_fault_checks:
            with self.lock:
                raw_count_before = self.raw_count
            self.kill_node("/scan_planner_node")
            self.wait_until(
                lambda: self.planner_fault_observed(raw_count_before),
                2.0,
                "planner death was not diagnosed while the legacy "
                "controller continued publishing isolated raw Twist")

            # Record only post-controller-fault diagnostic events. Startup
            # warnings must not satisfy a dropout assertion retroactively.
            with self.lock:
                self.runtime_fault_events.clear()
                self.shadow_fault_events.clear()
            self.kill_node("/closed_loop_controller")
            self.wait_for_controller_fault(3.0)
            self.assert_graph_isolation_after_faults()

        with self.lock:
            bspline_count = self.bspline_count
            raw_count = self.raw_after_bspline_count
            raw_norm = self.raw_after_bspline_max_norm
            path_samples = len(self.path.poses) if self.path else 0
        rospy.loginfo(
            "SCAN_OVERLAY_SMOKE_PASS bspline_count=%d path_samples=%d "
            "raw_after_bspline=%d max_raw_norm=%.6f motion_authority=false",
            bspline_count, path_samples, raw_count, raw_norm)

    def assert_graph_isolation_after_faults(self):
        publishers, _subscribers, _services = self.graph_state()
        for topic in FORBIDDEN_MOTION_TOPICS:
            self.assertEqual(publishers.get(topic, []), [])
        self.assertEqual(
            publishers.get("/follow/scan/raw_cmd_vel", []), [])
        self.assertEqual(
            publishers.get("/follow/scan/planning/bspline", []), [])


if __name__ == "__main__":
    rospy.init_node("scan_overlay_smoke_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_overlay_smoke",
        ScanOverlaySmokeTest)
