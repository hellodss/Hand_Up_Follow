#!/usr/bin/env python3
"""Prove that shadow-only SCAN data cannot influence final velocity."""

import copy
import math
import threading
import time
import unittest

import rosgraph
import rospy
import rostest
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import SetBool

from hand_up_follow.msg import (
    FollowCommand, PlannerCommand, PlannerGoal, PlannerStatus)


EPSILON = 1.0e-5
DIRECT_VX = 0.22
DIRECT_WZ = -0.12


class ScanShadowIsolationTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.goal_sequence = 0
        self.goal_generation = 81001
        self.goal_revision = 1
        self.follow_commands = []
        self.velocities = []
        self.shadow_commands = []
        self.shadow_statuses = []
        self.shadow_diagnostics = []

        self.goal_publisher = rospy.Publisher(
            "/scan_shadow_isolation/goal", PlannerGoal, queue_size=10)
        self.odom_publisher = rospy.Publisher(
            "/scan_shadow_isolation/odom", Odometry, queue_size=10)
        self.sensor_pose_publisher = rospy.Publisher(
            "/scan_shadow_isolation/sensor_pose", Odometry, queue_size=10)
        self.cloud_publisher = rospy.Publisher(
            "/scan_shadow_isolation/cloud", PointCloud2, queue_size=10)
        self.raw_publisher = rospy.Publisher(
            "/scan_shadow_isolation/raw_cmd_vel", Twist, queue_size=100)
        self.direct_publisher = rospy.Publisher(
            "/scan_shadow_isolation/direct_p_command",
            PlannerCommand, queue_size=10)

        rospy.Subscriber(
            "/follow/command", FollowCommand,
            self.on_follow_command, queue_size=200)
        rospy.Subscriber(
            "/follow/test_cmd_vel", Twist,
            self.on_velocity, queue_size=200)
        rospy.Subscriber(
            "/scan_shadow_isolation/shadow_command", PlannerCommand,
            self.on_shadow_command, queue_size=200)
        rospy.Subscriber(
            "/scan_shadow_isolation/shadow_status", PlannerStatus,
            self.on_shadow_status, queue_size=200)
        rospy.Subscriber(
            "/scan_shadow_isolation/diagnostics", DiagnosticArray,
            self.on_shadow_diagnostics, queue_size=200)

    def on_follow_command(self, message):
        with self.lock:
            self.follow_commands.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_velocity(self, message):
        with self.lock:
            self.velocities.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_shadow_command(self, message):
        with self.lock:
            self.shadow_commands.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_shadow_status(self, message):
        with self.lock:
            self.shadow_statuses.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_shadow_diagnostics(self, message):
        with self.lock:
            self.shadow_diagnostics.append(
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

    def snapshot(self, name, started=0.0):
        with self.lock:
            events = getattr(self, name)
            return [(received, copy.deepcopy(message))
                    for received, message in events if received >= started]

    def latest(self, name):
        events = self.snapshot(name)
        return events[-1][1] if events else None

    def make_goal(self, stamp):
        self.goal_sequence += 1
        goal = PlannerGoal()
        goal.header.stamp = stamp
        goal.header.frame_id = "odom"
        goal.selection_header.stamp = stamp
        goal.selection_header.frame_id = "base_link"
        goal.target_header.stamp = stamp
        goal.target_header.frame_id = "base_link"
        goal.manager_epoch = 71001
        goal.revision = self.goal_revision
        goal.sequence = self.goal_sequence
        goal.goal_generation = self.goal_generation
        goal.state = PlannerGoal.STATE_ACTIVE
        goal.valid = True
        goal.policy = "scan_shadow_isolation"
        goal.mode = PlannerGoal.MODE_FOLLOW
        goal.target_state = PlannerGoal.TARGET_TRACKED
        goal.target_source = PlannerGoal.SOURCE_VISUAL_RANGE
        goal.target_track_id = 91
        goal.target_pose.position.x = 3.0
        goal.target_pose.orientation.w = 1.0
        goal.goal_pose.position.x = 2.0
        goal.goal_pose.orientation.w = 1.0
        goal.standoff_distance = 1.0
        goal.target_distance = 3.0
        goal.position_variance = 0.04
        goal.target_confidence = 0.95
        return goal

    @staticmethod
    def make_odom(stamp):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.orientation.w = 1.0
        return odom

    @staticmethod
    def make_cloud(stamp):
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = "lidar"
        return cloud

    @staticmethod
    def make_sensor_pose(stamp):
        pose = Odometry()
        pose.header.stamp = stamp
        pose.header.frame_id = "odom"
        pose.child_frame_id = "lidar"
        pose.pose.pose.orientation.w = 1.0
        return pose

    @staticmethod
    def make_direct(stamp):
        command = PlannerCommand()
        command.header.stamp = stamp
        command.header.frame_id = "base_link"
        command.backend = "direct_p"
        command.goal_generation = 0
        command.valid = True
        command.mode = PlannerCommand.MODE_FOLLOW
        command.has_target = True
        command.target_state = PlannerCommand.TARGET_TRACKED
        command.vx = DIRECT_VX
        command.wz = DIRECT_WZ
        command.detail = "direct_p_test_authority"
        return command

    @staticmethod
    def make_raw(vx, vy, wz):
        command = Twist()
        command.linear.x = vx
        command.linear.y = vy
        command.angular.z = wz
        return command

    def advance_goal_authority(self):
        self.goal_generation += 1
        self.goal_revision += 1

    def publish_cycle(self, raw=None, publish_raw=True, scenario=None,
                      publish_goal=True, publish_cloud=True):
        stamp = rospy.Time.now()
        goal = self.make_goal(stamp) if publish_goal else None
        cloud = self.make_cloud(stamp)
        sensor_pose_stamp = stamp
        sensor_pose = self.make_sensor_pose(sensor_pose_stamp)
        if scenario == "source_frame_mismatch":
            goal.target_header.frame_id = "camera_link"
        elif scenario == "coordinate_out_of_range":
            goal.goal_pose.position.x = 1.0e12
        elif scenario == "distance_out_of_range":
            goal.target_distance = 2.0e6
        elif scenario == "variance_out_of_range":
            goal.position_variance = 2.0e12
        elif scenario == "goal_reached":
            goal.goal_reached = True
        elif scenario == "coasting":
            goal.target_state = PlannerGoal.TARGET_COASTING
        elif scenario == "sensor_frame_mismatch":
            cloud.header.frame_id = "camera_link"
        elif scenario == "sensor_pose_child_mismatch":
            sensor_pose.child_frame_id = "camera_link"
        elif scenario == "sensor_pose_skew":
            sensor_pose = self.make_sensor_pose(
                stamp - rospy.Duration(0.15))

        if publish_goal:
            self.goal_publisher.publish(goal)
        self.odom_publisher.publish(self.make_odom(stamp))
        self.sensor_pose_publisher.publish(sensor_pose)
        if publish_cloud:
            self.cloud_publisher.publish(cloud)
        self.direct_publisher.publish(self.make_direct(stamp))
        if publish_raw:
            self.raw_publisher.publish(
                raw if raw is not None else self.make_raw(0.81, -0.62, 0.47))

    def publish_for(self, duration, raw=None, publish_raw=True, period=0.008,
                    scenario=None, publish_goal=True, publish_cloud=True):
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.publish_cycle(
                raw=raw, publish_raw=publish_raw, scenario=scenario,
                publish_goal=publish_goal, publish_cloud=publish_cloud)
            time.sleep(period)
        return started

    @staticmethod
    def direct_follow(message):
        return (message is not None and message.has_target
                and message.mode == FollowCommand.MODE_FOLLOW
                and abs(message.vx - DIRECT_VX) <= EPSILON
                and abs(message.wz - DIRECT_WZ) <= EPSILON)

    @staticmethod
    def direct_velocity(message):
        return (message is not None
                and abs(message.linear.x - DIRECT_VX) <= EPSILON
                and abs(message.angular.z - DIRECT_WZ) <= EPSILON)

    @staticmethod
    def stopped_shadow(message, detail):
        return (message is not None
                and detail in message.detail
                and not message.valid
                and not message.has_target
                and abs(message.vx) <= EPSILON
                and abs(message.vy) <= EPSILON
                and abs(message.wz) <= EPSILON)

    def assert_shadow_fault(self, scenario, detail):
        self.advance_goal_authority()
        started = self.publish_for(0.20, scenario=scenario)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), detail),
            0.6, "%s did not stop shadow output" % scenario)
        statuses = self.snapshot("shadow_statuses", started)
        self.assertTrue(statuses, "%s emitted no status" % scenario)
        self.assertTrue(any(detail in message.detail
                            and not message.active
                            and not message.command_valid
                            for _, message in statuses),
                        "%s was not reported non-ready" % scenario)
        self.assertTrue(self.direct_follow(self.latest("follow_commands")))
        self.assertTrue(self.direct_velocity(self.latest("velocities")))

        # Use a new authority for each recovery so semantic fault cases cannot
        # poison the next assertion through the generation contract.
        self.advance_goal_authority()
        self.publish_for(0.20)
        self.wait_until(
            lambda: (self.latest("shadow_commands") is not None
                     and "ready_unbound_raw_twist"
                     in self.latest("shadow_commands").detail),
            0.6, "%s did not recover with post-goal raw" % scenario)

    def assert_graph_isolation(self):
        publisher_state, _subscriber_state, _service_state = rosgraph.Master(
            rospy.get_name()).getSystemState()
        publishers = dict(publisher_state)
        monitor = "/scan_shadow_monitor_node"
        router = "/planner_router_node"
        controller = "/follow_controller_node"
        for topic in ("/follow/command", "/cmd_vel", "/follow/test_cmd_vel"):
            self.assertNotIn(
                monitor, publishers.get(topic, []),
                "shadow monitor publishes forbidden topic %s" % topic)
        self.assertEqual(publishers.get("/follow/command", []), [router])
        self.assertEqual(
            publishers.get("/follow/test_cmd_vel", []), [controller])
        self.assertEqual(publishers.get("/cmd_vel", []), [])

    def test_shadow_cannot_control_velocity(self):
        self.wait_until(
            lambda: (self.goal_publisher.get_num_connections() > 0
                     and self.odom_publisher.get_num_connections() > 0
                     and self.sensor_pose_publisher.get_num_connections() > 0
                     and self.cloud_publisher.get_num_connections() > 0
                     and self.raw_publisher.get_num_connections() > 0
                     and self.direct_publisher.get_num_connections() > 0),
            4.0, "production nodes did not subscribe to isolated test inputs")
        self.wait_until(
            lambda: self.latest("follow_commands") is not None,
            3.0, "planner router did not publish its startup stop")
        self.wait_until(
            lambda: self.latest("velocities") is not None,
            3.0, "follow controller did not publish its startup stop")
        rospy.wait_for_service("/follow/set_armed", timeout=3.0)
        arm = rospy.ServiceProxy("/follow/set_armed", SetBool)

        # A raw Twist received before the first authority is unusable.  The
        # first goal clears it, and readiness requires a new post-goal sample.
        pre_goal_at = time.monotonic()
        deadline = pre_goal_at + 0.15
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.raw_publisher.publish(self.make_raw(0.81, -0.62, 0.47))
            time.sleep(0.008)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "no_goal"),
            0.5, "pre-goal raw velocity leaked into shadow output")
        self.publish_for(0.18, publish_raw=False)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "no_raw_command"),
            0.5, "first goal reused raw velocity received before authority")

        # A finite lateral SCAN sample remains visible for measurement, but its
        # PlannerCommand is structurally non-authoritative.
        self.publish_for(0.30, raw=self.make_raw(0.81, -0.62, 0.47))
        self.wait_until(
            lambda: (self.latest("shadow_commands") is not None
                     and abs(self.latest("shadow_commands").vx - 0.81) < EPSILON
                     and abs(self.latest("shadow_commands").vy + 0.62) < EPSILON
                     and abs(self.latest("shadow_commands").wz - 0.47) < EPSILON),
            1.0, "finite SCAN velocity was not retained in shadow output")
        shadow = self.latest("shadow_commands")
        self.assertFalse(shadow.valid)
        self.assertFalse(shadow.has_target)
        self.assertEqual(shadow.backend, "scan_planner")
        self.assertEqual(shadow.goal_generation, 0)
        self.assertTrue(self.latest("shadow_statuses") is not None)
        self.assertFalse(self.latest("shadow_statuses").active)
        self.assertFalse(self.latest("shadow_statuses").command_valid)
        self.assertEqual(
            self.latest("shadow_statuses").accepted_goal_generation, 0)

        self.assertTrue(arm(True).success, "isolated controller did not arm")
        baseline_at = self.publish_for(0.35)
        self.wait_until(
            lambda: self.direct_follow(self.latest("follow_commands")),
            1.0, "direct_p did not reach /follow/command")
        self.wait_until(
            lambda: self.direct_velocity(self.latest("velocities")),
            1.0, "direct_p did not reach isolated test_cmd_vel")

        # High-rate SCAN values, including lateral, extreme and NaN samples,
        # must not alter either routed command or controlled output.
        adversarial_at = time.monotonic()
        raw_cases = (
            self.make_raw(-9.0, 7.0, 8.0),
            self.make_raw(float("nan"), -3.0, 4.0),
            self.make_raw(0.39, 0.88, -0.91),
        )
        deadline = adversarial_at + 0.55
        index = 0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.publish_cycle(raw=raw_cases[index % len(raw_cases)])
            index += 1
            time.sleep(0.003)
        follow_events = self.snapshot("follow_commands", adversarial_at + 0.10)
        velocity_events = self.snapshot("velocities", adversarial_at + 0.10)
        self.assertGreaterEqual(len(follow_events), 5)
        self.assertGreaterEqual(len(velocity_events), 5)
        self.assertTrue(all(self.direct_follow(message)
                            for _, message in follow_events))
        self.assertTrue(all(self.direct_velocity(message)
                            for _, message in velocity_events))

        # Goal envelope, scalar and sensor-consistency faults must all keep
        # the shadow backend non-ready and must suppress even a fresh raw Twist.
        for scenario, detail in (
                ("source_frame_mismatch", "goal_source_header_mismatch"),
                ("coordinate_out_of_range", "goal_coordinate_out_of_range"),
                ("distance_out_of_range", "goal_scalar_invalid"),
                ("variance_out_of_range", "goal_scalar_invalid"),
                ("goal_reached", "goal_reached"),
                ("coasting", "goal_target_state_invalid"),
                ("sensor_frame_mismatch", "sensor_frame_mismatch"),
                ("sensor_pose_child_mismatch",
                 "sensor_pose_child_frame_mismatch"),
                ("sensor_pose_skew", "sensor_pose_measurement_skew")):
            self.assert_shadow_fault(scenario, detail)

        # Eligibility is also a raw-command authority barrier inside one goal
        # generation.  Raw samples observed while goal_reached is asserted
        # cannot become valid again when the next heartbeat clears it.
        barrier_generation = self.goal_generation
        self.publish_for(0.20, scenario="goal_reached")
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "goal_reached"),
            0.5, "goal_reached did not revoke same-generation shadow output")
        self.publish_for(0.18, publish_raw=False)
        self.assertEqual(self.goal_generation, barrier_generation)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "no_raw_command"),
            0.5, "eligibility recovery reused raw from goal_reached state")

        # One raw sample strictly after the recovery heartbeat is sufficient.
        self.raw_publisher.publish(self.make_raw(0.31, -0.27, 0.19))
        self.wait_until(
            lambda: (self.latest("shadow_commands") is not None
                     and "ready_unbound_raw_twist"
                     in self.latest("shadow_commands").detail
                     and abs(self.latest("shadow_commands").vx - 0.31)
                     <= EPSILON
                     and abs(self.latest("shadow_commands").vy + 0.27)
                     <= EPSILON
                     and abs(self.latest("shadow_commands").wz - 0.19)
                     <= EPSILON),
            0.25, "post-recovery raw did not restore shadow readiness")

        # Receipt-time envelope faults are latched to their sequence.  Once
        # ROS time catches a future-stamped goal, fresh support and raw data
        # must not make that same observation eligible retroactively.
        self.advance_goal_authority()
        future_stamp = rospy.Time.now() + rospy.Duration(0.15)
        future_goal = self.make_goal(future_stamp)
        future_generation = self.goal_generation
        self.goal_publisher.publish(future_goal)
        self.publish_for(0.05, publish_goal=False)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "goal_future_stamp"),
            0.5, "future goal envelope was not rejected")
        latched_at = time.monotonic()
        self.publish_for(0.20, publish_goal=False)
        latched_events = self.snapshot("shadow_commands", latched_at)
        self.assertGreaterEqual(len(latched_events), 5)
        self.assertTrue(all(
            self.stopped_shadow(message, "goal_future_stamp")
            for _, message in latched_events),
            "future goal became ready after ROS time caught its stamp")
        self.assertEqual(self.goal_generation, future_generation)

        prior_sequence = self.goal_sequence
        self.publish_for(0.20)
        self.assertGreater(self.goal_sequence, prior_sequence)
        self.wait_until(
            lambda: (self.latest("shadow_commands") is not None
                     and "ready_unbound_raw_twist"
                     in self.latest("shadow_commands").detail),
            0.5, "higher-sequence goal did not clear envelope latch")

        # A required-input TTL transition is another raw-command barrier.
        # Keep all other inputs, including raw Twist, live while cloud receipt
        # expires; the raw observed during that gap cannot survive recovery.
        self.publish_for(0.34, publish_cloud=False)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "sensor_"),
            0.5, "cloud receipt gap did not stop shadow output")
        self.assertIn("stale", self.latest("shadow_commands").detail)

        # Restore cloud and all other prerequisites, but deliberately withhold
        # raw for less than its natural TTL. The only valid outcome is no_raw,
        # proving the prerequisite false->true edge cleared the old sample.
        self.publish_for(0.05, publish_raw=False)
        self.wait_until(
            lambda: self.stopped_shadow(
                self.latest("shadow_commands"), "no_raw_command"),
            0.25, "cloud recovery reused raw received during TTL gap")
        self.raw_publisher.publish(self.make_raw(0.28, -0.16, 0.11))
        self.wait_until(
            lambda: (self.latest("shadow_commands") is not None
                     and "ready_unbound_raw_twist"
                     in self.latest("shadow_commands").detail
                     and abs(self.latest("shadow_commands").vx - 0.28)
                     <= EPSILON
                     and abs(self.latest("shadow_commands").vy + 0.16)
                     <= EPSILON
                     and abs(self.latest("shadow_commands").wz - 0.11)
                     <= EPSILON),
            0.25, "post-cloud-recovery raw did not restore readiness")

        # Stop only SCAN raw velocity.  Other shadow inputs and direct_p remain
        # live, so diagnostics must name the raw-command dropout while the
        # isolated final output continues to follow direct_p.
        self.publish_for(
            0.12, raw=self.make_raw(0.28, -0.16, 0.11), period=0.02)
        self.wait_until(
            lambda: (self.latest("shadow_commands") is not None
                     and "ready_unbound_raw_twist"
                     in self.latest("shadow_commands").detail),
            0.25, "dropout baseline did not synchronize support and raw")
        dropout_at = self.publish_for(
            0.24, publish_raw=False, period=0.02)
        self.wait_until(
            lambda: any(
                "raw_command_stale" in message.detail
                for _, message in self.snapshot(
                    "shadow_statuses", dropout_at)),
            0.5, "SCAN raw-command dropout was not diagnosed")
        self.wait_until(
            lambda: any(
                message.status
                and "raw_command_stale" in message.status[0].message
                for _, message in self.snapshot(
                    "shadow_diagnostics", dropout_at)),
            0.5, "SCAN dropout was absent from diagnostics topic")
        dropped_shadow = self.latest("shadow_commands")
        self.assertFalse(dropped_shadow.valid)
        self.assertFalse(dropped_shadow.has_target)
        self.assertAlmostEqual(dropped_shadow.vx, 0.0, delta=EPSILON)
        self.assertAlmostEqual(dropped_shadow.vy, 0.0, delta=EPSILON)
        self.assertAlmostEqual(dropped_shadow.wz, 0.0, delta=EPSILON)
        self.assertTrue(self.direct_follow(self.latest("follow_commands")))
        self.assertTrue(self.direct_velocity(self.latest("velocities")))
        self.assertTrue(self.snapshot("shadow_statuses", dropout_at))

        self.assert_graph_isolation()
        self.assertTrue(arm(False).success, "controller cleanup disarm failed")
        self.assertTrue(baseline_at < adversarial_at)


if __name__ == "__main__":
    rospy.init_node("scan_shadow_isolation_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_shadow_isolation",
        ScanShadowIsolationTest)
