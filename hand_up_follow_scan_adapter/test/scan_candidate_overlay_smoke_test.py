#!/usr/bin/env python3
"""Explicit real-overlay smoke for the token-bound SCAN candidate.

This test is intentionally not registered with CTest.  It requires the exact
``/home/sfnj/scan_candidate_ws`` overlay, publishes synthetic inputs, and can
only arm a controller whose Twist output is isolated at
``/follow/test_cmd_vel``.
"""

import copy
import hashlib
import math
import os
import signal
import threading
import time
import unittest
import xmlrpc.client

import rosgraph
import rosnode
import rospkg
import rospy
import rostest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import SetBool

from hand_up_follow.msg import (
    FollowCommand, PlannerCommand, PlannerGoal, PlannerStatus)
from hand_up_follow_scan_adapter.msg import (
    ScanGoal, ScanPlannerStatus, ScanTrajectory)


EPSILON = 1.0e-5
MAX_REVOKE_LATENCY = 0.25
MAX_SUPPORT_PUBLISH_GAP = 0.09
EXPECTED_WORKSPACE = "/home/sfnj/scan_candidate_ws"
EXPECTED_SCAN_PACKAGE = os.path.join(
    EXPECTED_WORKSPACE,
    "src/SCAN-Planner/src/planner/plan_manage")
EXPECTED_SCAN_BINARY = os.path.join(
    EXPECTED_WORKSPACE, "devel/lib/scan_planner/scan_planner_node")
EXPECTED_BASE_COMMIT = "348e8a590a50a5a6bbab8d8c6dcfd171f009be26"
EXPECTED_PATCH_SHA256 = (
    "6c4dd6288e6ca68c9fd488adafd7684627c473819b14dab4c907fc5bfb4e074f")
EXPECTED_BINARY_MARKERS = (
    b"HAND_UP_FOLLOW_SCAN_AUTHORITY_ABI_V1_STEADY_LEASE",
    b"apply_requires_cancel_ack",
    b"adapter_epoch_requires_cancel_all",
    ScanGoal._md5sum.encode("ascii"),
    ScanTrajectory._md5sum.encode("ascii"),
    ScanPlannerStatus._md5sum.encode("ascii"),
)
RUNTIME_NODES = (
    "/scan_planner_node",
    "/scan_authority_bridge_node",
    "/scan_trajectory_tracker_node",
    "/planner_router_node",
    "/follow_controller_node",
)


class ScanCandidateOverlaySmokeTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.publish_lock = threading.RLock()
        self.stop_event = threading.Event()
        self.goal_sequence = 0
        self.manager_epoch = 2026081701
        self.goal_revision = 1
        self.goal_generation = 2026081702
        self.input_publish_gaps = []
        self.last_input_publish_mono = None
        self.input_thread_error = None
        self.publish_goal_enabled = True
        self.publish_odom_enabled = True
        self.publish_sensor_pose_enabled = True
        self.publish_cloud_enabled = True
        self.authority_goals = []
        self.statuses = []
        self.trajectories = []
        self.commands = []
        self.candidate_diagnostics = []
        self.follow_commands = []
        self.router_statuses = []
        self.velocities = []
        self.prefix = str(rospy.get_param(
            "~prefix", "/scan_candidate_overlay_smoke")).rstrip("/")
        self.startup_timeout = float(rospy.get_param(
            "~startup_timeout", 55.0))
        self.recovery_timeout = float(rospy.get_param(
            "~recovery_timeout", 22.0))
        self.stop_timeout = float(rospy.get_param(
            "~stop_timeout", MAX_REVOKE_LATENCY))
        self.publish_rate = float(rospy.get_param(
            "~input_publish_rate", 20.0))
        if (not math.isfinite(self.publish_rate)
                or not 20.0 <= self.publish_rate <= 50.0):
            raise AssertionError("input_publish_rate must be in [20, 50] Hz")
        if (not math.isfinite(self.stop_timeout)
                or self.stop_timeout <= 0.0
                or self.stop_timeout > MAX_REVOKE_LATENCY):
            raise AssertionError(
                "stop_timeout must be in (0, %.2f] seconds"
                % MAX_REVOKE_LATENCY)

        def topic(suffix):
            return self.prefix + "/" + suffix

        self.goal_publisher = rospy.Publisher(
            topic("goal"), PlannerGoal, queue_size=20)
        self.odom_publisher = rospy.Publisher(
            topic("odom"), Odometry, queue_size=20)
        self.sensor_pose_publisher = rospy.Publisher(
            topic("sensor_pose"), Odometry, queue_size=20)
        self.cloud_publisher = rospy.Publisher(
            topic("cloud"), PointCloud2, queue_size=20)
        rospy.Subscriber(
            topic("authority_goal"), ScanGoal,
            self.on_authority_goal, queue_size=100)
        rospy.Subscriber(
            topic("authority_status"), ScanPlannerStatus,
            self.on_status, queue_size=200)
        rospy.Subscriber(
            topic("bound_trajectory"), ScanTrajectory,
            self.on_trajectory, queue_size=100)
        rospy.Subscriber(
            topic("command"), PlannerCommand,
            self.on_command, queue_size=200)
        rospy.Subscriber(
            topic("candidate_diagnostics"), DiagnosticArray,
            self.on_candidate_diagnostics, queue_size=200)
        rospy.Subscriber(
            topic("follow_command"), FollowCommand,
            self.on_follow_command, queue_size=200)
        rospy.Subscriber(
            topic("router_status"), PlannerStatus,
            self.on_router_status, queue_size=200)
        rospy.Subscriber(
            "/follow/test_cmd_vel", Twist,
            self.on_velocity, queue_size=300)

        self.arm = None
        self.input_thread = threading.Thread(
            target=self.publish_inputs,
            name="scan_candidate_overlay_smoke_inputs", daemon=True)
        self.input_thread.start()

    def tearDown(self):
        # Always revoke the explicit arm before allowing rostest to tear down
        # the isolated controller, including after an assertion failure.
        if self.arm is not None:
            try:
                self.arm(False)
            except (rospy.ServiceException, rospy.ROSException):
                pass
        self.stop_event.set()
        if self.input_thread.is_alive():
            self.input_thread.join(timeout=1.0)

    @staticmethod
    def wait_until(predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            time.sleep(0.02)
        if not predicate():
            raise AssertionError(label)

    def record(self, collection, message, limit=3000):
        with self.lock:
            collection.append((time.monotonic(), copy.deepcopy(message)))
            if len(collection) > limit:
                del collection[:limit // 2]

    def on_authority_goal(self, message):
        self.record(self.authority_goals, message)

    def on_status(self, message):
        self.record(self.statuses, message)

    def on_trajectory(self, message):
        self.record(self.trajectories, message)

    def on_command(self, message):
        self.record(self.commands, message)

    def on_candidate_diagnostics(self, message):
        self.record(self.candidate_diagnostics, message)

    def on_follow_command(self, message):
        self.record(self.follow_commands, message)

    def on_router_status(self, message):
        self.record(self.router_statuses, message)

    def on_velocity(self, message):
        self.record(self.velocities, message)

    def history(self, name):
        with self.lock:
            # Callbacks store deep copies and never mutate them afterwards;
            # a shallow container snapshot keeps repeated token joins cheap.
            return list(getattr(self, name))

    def latest(self, name):
        with self.lock:
            collection = getattr(self, name)
            return copy.deepcopy(collection[-1][1]) if collection else None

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
        with self.lock:
            self.goal_sequence += 1
            sequence = self.goal_sequence
            manager_epoch = self.manager_epoch
            goal_revision = self.goal_revision
            goal_generation = self.goal_generation
        message = PlannerGoal()
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.selection_header.seq = sequence
        message.selection_header.stamp = stamp
        message.selection_header.frame_id = "base_link"
        message.target_header.seq = sequence
        message.target_header.stamp = stamp
        message.target_header.frame_id = "base_link"
        message.manager_epoch = manager_epoch
        message.revision = goal_revision
        message.sequence = sequence
        message.goal_generation = goal_generation
        message.state = PlannerGoal.STATE_ACTIVE
        message.valid = True
        message.policy = "explicit_real_scan_candidate_smoke"
        message.mode = PlannerGoal.MODE_FOLLOW
        message.target_state = PlannerGoal.TARGET_TRACKED
        message.target_source = PlannerGoal.SOURCE_VISUAL_RANGE
        message.target_track_id = 1
        message.target_pose.position.x = 2.0
        message.target_pose.position.z = 0.40
        message.target_pose.orientation.w = 1.0
        message.goal_pose.position.x = 1.50
        message.goal_pose.position.z = 0.40
        message.goal_pose.orientation.w = 1.0
        message.standoff_distance = 0.50
        message.target_distance = 2.0
        message.target_confidence = 1.0
        message.position_variance = 0.01
        message.detail = "real_patched_overlay_smoke"
        return message

    def advance_goal_authority(self):
        """Issue a new deterministic test capability after backend restart."""
        with self.lock:
            self.goal_revision += 1
            self.goal_generation += 1
            minimum_sequence = self.goal_sequence + 1
            return (self.goal_revision, self.goal_generation,
                    minimum_sequence)

    def publish_inputs(self):
        period = 1.0 / self.publish_rate
        try:
            while (not self.stop_event.wait(period)
                   and not rospy.is_shutdown()):
                stamp = rospy.Time.now()
                odom = self.make_odom(stamp, "base_link")
                sensor_pose = self.make_odom(stamp, "lidar")
                header = copy.deepcopy(sensor_pose.header)
                header.frame_id = "lidar"
                # Initialize the lidar path without putting an obstacle in the
                # synthetic +x target corridor.
                cloud = point_cloud2.create_cloud_xyz32(
                    header, [(0.0, -4.0, 0.0)])
                # Stream cutoffs and completed publishes share this lock. A
                # dropout timestamp therefore cannot race with one last frame
                # that was snapshotted before the flag changed.
                with self.publish_lock:
                    with self.lock:
                        publish_goal = self.publish_goal_enabled
                        publish_odom = self.publish_odom_enabled
                        publish_sensor_pose = self.publish_sensor_pose_enabled
                        publish_cloud = self.publish_cloud_enabled
                    if publish_odom:
                        self.odom_publisher.publish(odom)
                    if publish_sensor_pose:
                        self.sensor_pose_publisher.publish(sensor_pose)
                    if publish_cloud:
                        self.cloud_publisher.publish(cloud)
                    if publish_goal:
                        self.goal_publisher.publish(self.make_goal(stamp))
                    completed_mono = time.monotonic()
                    with self.lock:
                        if self.last_input_publish_mono is not None:
                            self.input_publish_gaps.append((
                                completed_mono,
                                completed_mono
                                - self.last_input_publish_mono))
                            if len(self.input_publish_gaps) > 3000:
                                del self.input_publish_gaps[:1500]
                        self.last_input_publish_mono = completed_mono
        except Exception as error:  # Surface daemon-thread failures to rostest.
            with self.lock:
                self.input_thread_error = "%s: %s" % (
                    type(error).__name__, error)

    @staticmethod
    def graph_publishers():
        publishers, _subscribers, _services = rosgraph.Master(
            rospy.get_name()).getSystemState()
        return {topic: set(nodes) for topic, nodes in publishers}

    @staticmethod
    def node_pid(node_name):
        master = rosgraph.Master(rospy.get_name())
        try:
            uri = rosnode.get_api_uri(master, node_name, skip_cache=True)
            if not uri:
                return None
            code, _message, pid = xmlrpc.client.ServerProxy(uri).getPid(
                rospy.get_name())
        except Exception:  # ROS master/node disappearance is expected here.
            return None
        return int(pid) if code == 1 and int(pid) > 0 else None

    @staticmethod
    def node_api_uri(node_name):
        try:
            return rosnode.get_api_uri(
                rosgraph.Master(rospy.get_name()), node_name,
                skip_cache=True)
        except Exception:  # A fault-injected node may disappear mid-query.
            return None

    def cleanup_dead_node_registrations(self, node_name, old_pid, old_uri):
        """Create an explicit empty Master edge before smoke-only respawn.

        A SIGKILL does not unregister a ROS1 node.  If rospy later reuses the
        same XML-RPC URI, a live roscpp subscriber can retain its dead
        PublisherLink because the URI list appears unchanged.  Production
        candidate nodes are required and are not respawned independently;
        this cleanup belongs only to the fault-injection harness.
        """
        self.wait_until(
            lambda: not os.path.exists("/proc/%d" % old_pid), 0.75,
            "%s process did not exit before Master cleanup" % node_name)
        master = rosgraph.Master(rospy.get_name())
        registered_uri = rosnode.get_api_uri(
            master, node_name, skip_cache=True)
        self.assertEqual(
            registered_uri, old_uri,
            "%s Master registration changed before cleanup" % node_name)
        rosnode.cleanup_master_blacklist(master, [node_name])

        def registration_is_absent():
            publishers, subscribers, services = master.getSystemState()
            return all(
                node_name not in nodes
                for group in (publishers, subscribers, services)
                for _name, nodes in group)

        self.wait_until(
            registration_is_absent, 0.75,
            "%s stale Master registration remained" % node_name)

    def bus_has_connection(self, node_name, peer_name, topic, direction):
        uri = self.node_api_uri(node_name)
        if not uri:
            return False
        try:
            code, _message, entries = xmlrpc.client.ServerProxy(
                uri).getBusInfo(rospy.get_name())
        except Exception:
            return False
        if code != 1:
            return False
        return any(
            len(entry) >= 6
            and entry[1] == peer_name
            and entry[2] == direction
            and entry[4] == topic
            and bool(entry[5])
            for entry in entries)

    @staticmethod
    def binary_identity(path):
        digest = hashlib.sha256()
        found = {marker: False for marker in EXPECTED_BINARY_MARKERS}
        overlap = max(len(marker) for marker in EXPECTED_BINARY_MARKERS) - 1
        tail = b""
        with open(path, "rb") as stream:
            while True:
                chunk = stream.read(1024 * 1024)
                if not chunk:
                    break
                digest.update(chunk)
                block = tail + chunk
                for marker in found:
                    found[marker] = found[marker] or marker in block
                tail = block[-overlap:]
        return digest.hexdigest(), found

    def assert_exact_candidate_overlay(self):
        package_path = os.path.realpath(rospkg.RosPack().get_path(
            "scan_planner"))
        self.assertEqual(
            package_path, EXPECTED_SCAN_PACKAGE,
            "scan_planner must resolve from the dedicated patched overlay")
        marker = os.path.join(
            EXPECTED_WORKSPACE, ".hand_up_follow_scan_candidate_overlay")
        self.assertTrue(os.path.isfile(marker),
                        "candidate workspace ownership marker is missing")
        attestation = os.path.join(
            EXPECTED_WORKSPACE, ".hand_up_follow_scan_candidate_build")
        self.assertTrue(os.path.isfile(attestation),
                        "candidate build attestation is missing")
        binary_digest, binary_markers = self.binary_identity(
            EXPECTED_SCAN_BINARY)
        expected_attestation = (
            "format=hand_up_follow_scan_candidate_build_v2\n"
            "base_commit=%s\n"
            "patch_sha256=%s\n"
            "binary_sha256=%s\n" % (
                EXPECTED_BASE_COMMIT, EXPECTED_PATCH_SHA256, binary_digest)
            + "message_md5[hand_up_follow_scan_adapter/ScanGoal]=%s\n" %
            ScanGoal._md5sum
            + "message_md5[hand_up_follow_scan_adapter/ScanTrajectory]=%s\n" %
            ScanTrajectory._md5sum
            + "message_md5[hand_up_follow_scan_adapter/ScanPlannerStatus]=%s\n" %
            ScanPlannerStatus._md5sum)
        with open(attestation, encoding="utf-8") as stream:
            self.assertEqual(
                stream.read(), expected_attestation,
                "candidate build attestation does not match the binary")
        self.assertTrue(
            all(binary_markers.values()),
            "candidate planner binary lacks authority-patch markers")
        pid = self.node_pid("/scan_planner_node")
        self.assertIsNotNone(pid, "patched planner process is not running")
        executable = os.path.realpath("/proc/%d/exe" % pid)
        self.assertEqual(
            executable, EXPECTED_SCAN_BINARY,
            "running planner binary is not the candidate-overlay artifact")

    def assert_graph_isolated(self):
        publishers = self.graph_publishers()
        expected = {
            self.prefix + "/authority_goal": {"/scan_authority_bridge_node"},
            self.prefix + "/bound_trajectory": {"/scan_planner_node"},
            self.prefix + "/authority_status": {"/scan_planner_node"},
            self.prefix + "/command": {"/scan_trajectory_tracker_node"},
            self.prefix + "/follow_command": {"/planner_router_node"},
            "/follow/test_cmd_vel": {"/follow_controller_node"},
        }
        for topic, nodes in expected.items():
            self.assertEqual(
                publishers.get(topic, set()), nodes,
                "unexpected publisher boundary for %s" % topic)
        for forbidden in (
                "/cmd_vel", "/follow/command",
                "/follow/scan/raw_cmd_vel",
                "/follow/planner/direct_p/command"):
            self.assertEqual(
                publishers.get(forbidden, set()), set(),
                "forbidden motion publisher on %s" % forbidden)
        self.assertNotIn("/closed_loop_controller", rosnode.get_node_names())

    @staticmethod
    def command_active(message):
        return bool(
            message is not None and message.valid and message.has_target
            and message.backend == "scan_planner"
            and message.authority_mode
            == PlannerCommand.AUTHORITY_GOAL_BOUND
            and int(message.manager_epoch) != 0
            and int(message.goal_revision) != 0
            and int(message.goal_generation) != 0
            and int(message.bound_goal_sequence) != 0
            and int(message.backend_epoch) != 0
            and int(message.command_sequence) != 0
            and int(message.trajectory_sequence) != 0
            and all(math.isfinite(float(value)) for value in (
                message.vx, message.vy, message.wz)))

    @staticmethod
    def follow_active(message):
        return bool(
            message is not None and message.has_target
            and message.target_state == FollowCommand.TARGET_TRACKED
            and math.hypot(float(message.vx), float(message.vy)) > EPSILON
            and abs(float(message.vx)) <= 0.25 + EPSILON
            and abs(float(message.vy)) <= 0.15 + EPSILON
            and abs(float(message.wz)) <= 0.60 + EPSILON)

    @staticmethod
    def follow_stopped(message):
        return bool(
            message is not None and not message.has_target
            and abs(float(message.vx)) <= EPSILON
            and abs(float(message.vy)) <= EPSILON
            and abs(float(message.wz)) <= EPSILON)

    @staticmethod
    def twist_active(message):
        return bool(
            message is not None
            and math.hypot(float(message.linear.x),
                           float(message.linear.y)) > EPSILON
            and abs(float(message.linear.x)) <= 0.25 + EPSILON
            and abs(float(message.linear.y)) <= 0.15 + EPSILON
            and abs(float(message.angular.z)) <= 0.60 + EPSILON)

    @staticmethod
    def twist_zero(message):
        return bool(
            message is not None
            and abs(float(message.linear.x)) <= EPSILON
            and abs(float(message.linear.y)) <= EPSILON
            and abs(float(message.angular.z)) <= EPSILON)

    def matching_authority_chain(self, expected_generation=None,
                                 received_after=None,
                                 excluded_adapter_epoch=None,
                                 accepted_status=None):
        def messages_after(name):
            return [message for received, message in self.history(name)
                    if (received_after is None
                        or received >= received_after)]

        authority = messages_after("authority_goals")
        statuses = messages_after("statuses")
        trajectories = messages_after("trajectories")
        commands = messages_after("commands")
        diagnostics = messages_after("candidate_diagnostics")

        apply_by_token = {}
        for message in authority:
            if message.operation != ScanGoal.OP_APPLY:
                continue
            if (excluded_adapter_epoch is not None
                    and int(message.adapter_epoch)
                    == int(excluded_adapter_epoch)):
                continue
            goal = message.goal
            token = (
                int(message.adapter_epoch), int(message.sequence),
                int(goal.manager_epoch), int(goal.revision),
                int(goal.sequence), int(goal.goal_generation))
            apply_by_token[token] = message

        status_by_token = {}
        for message in statuses:
            if (not message.valid or not message.goal_active
                    or not message.trajectory_active
                    or not message.odom_fresh or not message.sensor_fresh
                    or message.state != ScanPlannerStatus.STATE_ACTIVE):
                continue
            token = (
                int(message.planner_epoch),
                int(message.trajectory_sequence),
                int(message.native_trajectory_id),
                int(message.adapter_epoch), int(message.scan_goal_sequence),
                int(message.manager_epoch), int(message.goal_revision),
                int(message.bound_goal_sequence),
                int(message.goal_generation))
            status_by_token[token] = message

        native_sequence_by_command = {}
        for array in diagnostics:
            for status in array.status:
                if status.name != (
                        "hand_up_follow_scan_adapter/trajectory_candidate"):
                    continue
                values = {item.key: item.value for item in status.values}
                try:
                    if values.get("active") != "true":
                        continue
                    key = (
                        int(values["backend_epoch"]),
                        int(values["command_sequence"]),
                        int(values["trajectory_sequence"]),
                        int(values["goal_generation"]))
                    native_sequence_by_command[key] = (
                        int(values["planner_epoch"]),
                        int(values["native_trajectory_sequence"]))
                except (KeyError, TypeError, ValueError):
                    continue

        trajectory_by_authority = {}
        for message in trajectories:
            if not message.valid:
                continue
            key = (
                int(message.planner_epoch),
                int(message.trajectory_sequence),
                int(message.manager_epoch), int(message.goal_revision),
                int(message.bound_goal_sequence),
                int(message.goal_generation))
            trajectory_by_authority[key] = message

        for command in reversed(commands):
            if not self.command_active(command):
                continue
            if (accepted_status is not None
                    and not self.router_accepts_command(
                        accepted_status, command)):
                continue
            if (expected_generation is not None
                    and int(command.goal_generation)
                    != int(expected_generation)):
                continue
            diagnostic_key = (
                int(command.backend_epoch), int(command.command_sequence),
                int(command.trajectory_sequence),
                int(command.goal_generation))
            native_token = native_sequence_by_command.get(diagnostic_key)
            if native_token is None:
                continue
            trajectory_key = (
                native_token[0], native_token[1],
                int(command.manager_epoch), int(command.goal_revision),
                int(command.bound_goal_sequence),
                int(command.goal_generation))
            trajectory = trajectory_by_authority.get(trajectory_key)
            if trajectory is None:
                continue
            status_key = (
                int(trajectory.planner_epoch),
                int(trajectory.trajectory_sequence),
                int(trajectory.native_trajectory_id),
                int(trajectory.adapter_epoch),
                int(trajectory.scan_goal_sequence),
                int(trajectory.manager_epoch),
                int(trajectory.goal_revision),
                int(trajectory.bound_goal_sequence),
                int(trajectory.goal_generation))
            status = status_by_token.get(status_key)
            if status is None:
                continue
            authority_key = status_key[3:]
            apply = apply_by_token.get(authority_key)
            if apply is not None:
                return command, trajectory, status, apply
        return None

    def router_context(self):
        status = self.latest("router_statuses")
        command = self.latest("commands")
        if status is None:
            status_text = "router_status=none"
        else:
            status_text = (
                "router_detail=%s expected=(%d,%d,%d,%d) "
                "accepted=(%d,%d,%d,%d,%d)"
                % (status.detail, int(status.expected_manager_epoch),
                   int(status.expected_goal_revision),
                   int(status.expected_goal_generation),
                   int(status.expected_goal_sequence),
                   int(status.accepted_manager_epoch),
                   int(status.accepted_goal_revision),
                   int(status.accepted_goal_generation),
                   int(status.accepted_backend_epoch),
                   int(status.accepted_command_sequence)))
        if command is None:
            command_text = "command=none"
        else:
            command_text = (
                "command=(gen=%d backend_epoch=%d seq=%d traj=%d valid=%s)"
                % (int(command.goal_generation),
                   int(command.backend_epoch),
                   int(command.command_sequence),
                   int(command.trajectory_sequence), bool(command.valid)))
        return status_text + " " + command_text

    @staticmethod
    def router_accepts_command(status, command):
        return bool(
            status is not None and status.active
            and status.state == PlannerStatus.STATE_ACTIVE
            and int(status.accepted_manager_epoch)
            == int(command.manager_epoch)
            and int(status.accepted_goal_revision)
            == int(command.goal_revision)
            and int(status.accepted_goal_generation)
            == int(command.goal_generation)
            and int(status.accepted_goal_sequence)
            == int(command.bound_goal_sequence)
            and int(status.accepted_backend_epoch)
            == int(command.backend_epoch)
            and int(status.accepted_command_sequence)
            == int(command.command_sequence)
            and int(status.accepted_trajectory_sequence)
            == int(command.trajectory_sequence))

    def wait_for_motion(self, timeout, expected_generation=None,
                        received_after=None, excluded_adapter_epoch=None):
        def current_chain_is_active():
            router_status = self.latest("router_statuses")
            if router_status is None or not router_status.active:
                return False
            chain = self.matching_authority_chain(
                expected_generation, received_after,
                excluded_adapter_epoch, router_status)
            if chain is None:
                return False
            command = chain[0]
            if not self.router_accepts_command(router_status, command):
                return False
            if not self.follow_active(self.latest("follow_commands")):
                return False
            return (self.arm is None
                    or self.twist_active(self.latest("velocities")))

        try:
            self.wait_until(
                current_chain_is_active, timeout,
                "exact token chain did not reach isolated motion")
        except AssertionError as error:
            raise AssertionError(
                "%s: %s" % (error, self.router_context()))
        router_status = self.latest("router_statuses")
        return self.matching_authority_chain(
            expected_generation, received_after, excluded_adapter_epoch,
            router_status)

    def first_zero_after(self, started):
        for received, message in self.history("velocities"):
            if received >= started and self.twist_zero(message):
                return received
        return None

    def assert_input_health_since(self, started):
        self.wait_until(
            lambda: (self.last_input_publish_mono is not None
                     and self.last_input_publish_mono > started),
            MAX_SUPPORT_PUBLISH_GAP,
            "no support publish cycle completed after fault injection")
        now_mono = time.monotonic()
        with self.lock:
            error = self.input_thread_error
            last_publish = self.last_input_publish_mono
            gaps = [gap for received, gap in self.input_publish_gaps
                    if received >= started]
        self.assertIsNone(error, "input publisher failed: %s" % error)
        self.assertIsNotNone(last_publish, "input publisher never ran")
        largest_gap = max(gaps) if gaps else 0.0
        self.assertLessEqual(
            largest_gap, MAX_SUPPORT_PUBLISH_GAP,
            "support publisher gap %.3fs makes stop attribution ambiguous"
            % largest_gap)
        self.assertLessEqual(
            now_mono - last_publish, MAX_SUPPORT_PUBLISH_GAP,
            "support publisher is not currently live")

    def wait_for_zero(self, started, label):
        self.wait_until(
            lambda: (self.first_zero_after(started) is not None
                     and self.follow_stopped(
                         self.latest("follow_commands"))),
            self.stop_timeout, label)
        stopped = self.first_zero_after(started)
        self.assertIsNotNone(stopped)
        # The configurable wait may only make this stricter; every injected
        # fault is always measured against the fixed engineering ceiling.
        self.assertLessEqual(
            stopped - started, MAX_REVOKE_LATENCY,
            "zero Twist exceeded the 0.25 s revocation ceiling")
        self.assert_input_health_since(started)

    def set_streams(self, **changes):
        valid = {
            "goal": "publish_goal_enabled",
            "odom": "publish_odom_enabled",
            "sensor_pose": "publish_sensor_pose_enabled",
            "cloud": "publish_cloud_enabled",
        }
        with self.publish_lock:
            with self.lock:
                for name, enabled in changes.items():
                    if name not in valid:
                        raise AssertionError(
                            "unknown input stream: %s" % name)
                    setattr(self, valid[name], bool(enabled))
            return time.monotonic()

    def exercise_input_dropout(self, label, **streams):
        self.wait_for_motion(self.recovery_timeout)
        started = self.set_streams(
            **{name: False for name in streams})
        try:
            self.wait_for_zero(
                started, "%s dropout did not zero test_cmd_vel" % label)
        finally:
            self.set_streams(**{name: True for name in streams})
        self.wait_for_motion(self.recovery_timeout)
        self.assert_graph_isolated()

    def kill_and_wait_for_zero(self, node_name, label):
        self.wait_for_motion(self.recovery_timeout)
        old_pid = self.node_pid(node_name)
        self.assertIsNotNone(old_pid, "%s is not running" % node_name)
        old_uri = self.node_api_uri(node_name)
        self.assertIsNotNone(old_uri, "%s has no ROS API URI" % node_name)
        started = time.monotonic()
        # SIGKILL deliberately bypasses each node's graceful shutdown stop.
        # The observed zero must therefore come from downstream wall leases.
        os.kill(old_pid, signal.SIGKILL)
        self.wait_for_zero(
            started, "%s failure did not zero test_cmd_vel" % label)
        self.cleanup_dead_node_registrations(node_name, old_pid, old_uri)
        return old_pid, old_uri

    def wait_for_respawn(self, node_name, old_pid):
        def respawned():
            pid = self.node_pid(node_name)
            return pid is not None and pid != old_pid

        self.wait_until(
            respawned,
            8.0, "%s did not respawn with a new PID" % node_name)

    def test_real_candidate_binding_isolation_and_faults(self):
        self.wait_until(
            lambda: all(self.node_pid(name) is not None
                        for name in RUNTIME_NODES),
            12.0, "candidate runtime nodes did not start")
        self.assert_exact_candidate_overlay()
        self.wait_until(
            lambda: (self.goal_publisher.get_num_connections() >= 3
                     and self.odom_publisher.get_num_connections() >= 2
                     and self.sensor_pose_publisher.get_num_connections() >= 2
                     and self.cloud_publisher.get_num_connections() >= 2),
            8.0, "candidate nodes did not subscribe to synthetic inputs")

        # The real patched planner must produce a fully correlated authority
        # chain; seeing a native B-spline alone is deliberately insufficient.
        self.wait_for_motion(self.startup_timeout)
        command, trajectory, status, apply = self.matching_authority_chain()
        self.assertGreater(int(trajectory.planner_epoch), 0)
        self.assertGreater(int(trajectory.trajectory_sequence), 0)
        self.assertNotEqual(int(trajectory.native_trajectory_id), -1)
        self.assertEqual(trajectory.header.frame_id, "odom")
        self.assertTrue(status.odom_fresh)
        self.assertTrue(status.sensor_fresh)
        self.assertEqual(
            int(command.bound_goal_sequence), int(apply.goal.sequence))
        self.assert_graph_isolated()

        rospy.wait_for_service("/follow/set_armed", timeout=4.0)
        self.arm = rospy.ServiceProxy("/follow/set_armed", SetBool)

        # Valid planner authority is inert until this one explicit arm.
        self.wait_until(
            lambda: self.twist_zero(self.latest("velocities")),
            2.0, "candidate controller was not stopped while disarmed")
        self.assertTrue(self.arm(True).success)
        self.wait_for_motion(self.recovery_timeout)

        self.exercise_input_dropout("PlannerGoal", goal=True)
        self.exercise_input_dropout("odometry", odom=True)
        self.exercise_input_dropout(
            "sensor pose/cloud", sensor_pose=True, cloud=True)

        # Bridge death persists longer than the patched planner's authority
        # lease.  Its respawn starts with a fresh CANCEL_ALL epoch.
        old_bridge, _old_bridge_uri = self.kill_and_wait_for_zero(
            "/scan_authority_bridge_node", "authority bridge")
        self.wait_for_respawn("/scan_authority_bridge_node", old_bridge)
        self.wait_until(
            lambda: self.bus_has_connection(
                "/scan_authority_bridge_node", "/scan_planner_node",
                self.prefix + "/authority_goal", "o"),
            3.0, "respawned bridge did not reconnect to patched planner")
        self.wait_for_motion(self.recovery_timeout)
        self.assert_graph_isolated()

        # Tracker death is stopped independently by the router lease.  A new
        # tracker has a new backend_epoch and therefore cannot inherit the old
        # PlannerGoal capability.  Advance revision+generation first so the
        # router resets its command-order barrier; cycling the bridge then
        # establishes the matching fresh CANCEL_ALL/APPLY handshake.
        pre_restart_chain = self.matching_authority_chain()
        self.assertIsNotNone(
            pre_restart_chain, "tracker restart lacks an active baseline")
        old_backend_epoch = int(pre_restart_chain[0].backend_epoch)
        old_adapter_epoch = int(pre_restart_chain[3].adapter_epoch)
        old_tracker, _old_tracker_uri = self.kill_and_wait_for_zero(
            "/scan_trajectory_tracker_node", "trajectory tracker")
        self.wait_for_respawn("/scan_trajectory_tracker_node", old_tracker)
        self.wait_until(
            lambda: self.bus_has_connection(
                "/scan_trajectory_tracker_node", "/scan_planner_node",
                self.prefix + "/execution_frozen", "o"),
            3.0, "respawned tracker did not reconnect frozen heartbeat")
        (new_revision, new_generation,
         minimum_goal_sequence) = self.advance_goal_authority()
        self.wait_until(
            lambda: (self.latest("router_statuses") is not None
                     and int(self.latest(
                         "router_statuses").expected_goal_revision)
                     == int(new_revision)
                     and int(self.latest(
                         "router_statuses").expected_goal_generation)
                     == int(new_generation)),
            2.0, "router did not establish the replacement goal generation")
        bridge_before_rebind = self.node_pid("/scan_authority_bridge_node")
        self.assertIsNotNone(bridge_before_rebind)
        bridge_uri_before_rebind = self.node_api_uri(
            "/scan_authority_bridge_node")
        self.assertIsNotNone(bridge_uri_before_rebind)
        rebind_started = time.monotonic()
        os.kill(bridge_before_rebind, signal.SIGKILL)
        self.wait_for_zero(
            rebind_started,
            "bridge rebind fault did not keep test_cmd_vel zero")
        self.cleanup_dead_node_registrations(
            "/scan_authority_bridge_node", bridge_before_rebind,
            bridge_uri_before_rebind)
        self.wait_for_respawn(
            "/scan_authority_bridge_node", bridge_before_rebind)
        self.wait_until(
            lambda: self.bus_has_connection(
                "/scan_authority_bridge_node", "/scan_planner_node",
                self.prefix + "/authority_goal", "o"),
            3.0, "rebind bridge did not reconnect to patched planner")
        self.wait_for_motion(
            self.recovery_timeout, expected_generation=new_generation,
            received_after=rebind_started,
            excluded_adapter_epoch=old_adapter_epoch)
        recovered_router = self.latest("router_statuses")
        recovered_chain = self.matching_authority_chain(
            new_generation, received_after=rebind_started,
            excluded_adapter_epoch=old_adapter_epoch,
            accepted_status=recovered_router)
        self.assertIsNotNone(recovered_chain)
        self.assertEqual(
            int(recovered_chain[0].goal_revision), int(new_revision))
        self.assertGreaterEqual(
            int(recovered_chain[0].bound_goal_sequence),
            int(minimum_goal_sequence))
        self.assertNotEqual(
            int(recovered_chain[0].backend_epoch), old_backend_epoch,
            "respawned tracker reused the retired backend epoch")
        self.assertNotEqual(
            int(recovered_chain[3].adapter_epoch), old_adapter_epoch,
            "respawned bridge reused the retired adapter epoch")
        self.assertIsNotNone(recovered_router)
        self.assertEqual(
            int(recovered_router.accepted_backend_epoch),
            int(recovered_chain[0].backend_epoch))
        self.assert_graph_isolated()

        # Planner is last because the runtime intentionally has no automatic
        # restart.  Loss of its ordered status heartbeat must still revoke the
        # entire downstream chain.
        planner_pid, _planner_uri = self.kill_and_wait_for_zero(
            "/scan_planner_node", "patched planner")
        self.wait_until(
            lambda: (not os.path.exists("/proc/%d" % planner_pid)
                     and self.node_pid("/scan_planner_node") is None),
            3.0, "patched planner process remained alive after the fault")
        self.assertEqual(
            self.graph_publishers().get("/cmd_vel", set()), set())
        self.assertTrue(self.arm(False).success)


if __name__ == "__main__":
    rospy.init_node("scan_candidate_overlay_smoke_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_candidate_overlay_smoke",
        ScanCandidateOverlaySmokeTest)
