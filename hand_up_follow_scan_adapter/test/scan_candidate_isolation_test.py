#!/usr/bin/env python3
"""Prove the goal-bound SCAN candidate can reach only test_cmd_vel."""

import copy
import math
import threading
import time

import rosgraph
import rosnode
import rospy
import rostest
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from hand_up_follow.msg import FollowCommand, PlannerStatus
from scan_candidate_protocol_test import (
    EPSILON, ScanCandidateProtocolTest)


class ScanCandidateIsolationTest(ScanCandidateProtocolTest):
    def setUp(self):
        super().setUp()
        # The protocol suite deliberately starts with a long PLANNING-only
        # phase.  This integration suite instead needs an immediately bound
        # trajectory so it can exercise router/controller isolation.
        with self.lock:
            self.planning_only = False
        self.integration_lock = threading.RLock()
        self.follow_commands = []
        self.velocities = []
        self.router_statuses = []
        rospy.Subscriber(
            "/scan_candidate_isolation/follow_command", FollowCommand,
            self.on_follow_command, queue_size=200)
        rospy.Subscriber(
            "/follow/test_cmd_vel", Twist,
            self.on_velocity, queue_size=200)
        rospy.Subscriber(
            "/scan_candidate_isolation/router_status", PlannerStatus,
            self.on_router_status, queue_size=200)

    def on_follow_command(self, message):
        with self.integration_lock:
            self.follow_commands.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_velocity(self, message):
        with self.integration_lock:
            self.velocities.append(
                (time.monotonic(), copy.deepcopy(message)))

    def on_router_status(self, message):
        with self.integration_lock:
            self.router_statuses.append(
                (time.monotonic(), copy.deepcopy(message)))

    def latest_integration(self, name):
        with self.integration_lock:
            events = getattr(self, name)
            return copy.deepcopy(events[-1][1]) if events else None

    def first_zero_velocity_after(self, started):
        with self.integration_lock:
            for received, message in self.velocities:
                if received >= started and self.twist_is_zero(message):
                    return received
        return None

    @staticmethod
    def follow_is_active(message):
        return bool(
            message is not None and message.has_target
            and message.mode in (
                FollowCommand.MODE_FOLLOW, FollowCommand.MODE_APPROACH)
            and message.target_state == FollowCommand.TARGET_TRACKED
            and all(abs(float(value)) < 100.0 for value in (
                message.vx, message.vy, message.wz))
            and math.hypot(float(message.vx), float(message.vy)) > EPSILON)

    @staticmethod
    def twist_is_zero(message):
        return bool(
            message is not None
            and abs(float(message.linear.x)) <= EPSILON
            and abs(float(message.linear.y)) <= EPSILON
            and abs(float(message.angular.z)) <= EPSILON)

    @staticmethod
    def twist_is_active(message):
        return bool(
            message is not None
            and math.hypot(
                float(message.linear.x), float(message.linear.y)) > EPSILON
            and abs(float(message.linear.x)) <= 0.25 + EPSILON
            and abs(float(message.linear.y)) <= 0.15 + EPSILON
            and abs(float(message.angular.z)) <= 0.60 + EPSILON)

    @staticmethod
    def graph_publishers():
        publishers, _subscribers, _services = rosgraph.Master(
            rospy.get_name()).getSystemState()
        return dict(publishers)

    def assert_graph_isolation(self):
        publishers = self.graph_publishers()
        self.assertEqual(
            publishers.get("/scan_candidate_isolation/command", []),
            ["/scan_trajectory_tracker_node"])
        self.assertEqual(
            publishers.get("/scan_candidate_isolation/follow_command", []),
            ["/planner_router_node"])
        self.assertEqual(
            publishers.get("/follow/test_cmd_vel", []),
            ["/follow_controller_node"])
        self.assertEqual(
            publishers.get(
                "/scan_candidate_isolation/execution_frozen", []),
            ["/scan_trajectory_tracker_node"])
        self.assertEqual(
            publishers.get(
                "/scan_candidate_isolation/authority_goal", []),
            ["/scan_authority_bridge_node"])
        for forbidden in (
                "/cmd_vel", "/follow/command",
                "/follow/scan/raw_cmd_vel",
                "/follow/planner/direct_p/command"):
            self.assertEqual(
                publishers.get(forbidden, []), [],
                "%s unexpectedly gained a publisher" % forbidden)

    def test_cancel_apply_binding_and_fail_closed_dropouts(self):
        self.wait_until(
            lambda: (self.goal_publisher.get_num_connections() >= 3
                     and self.odom_publisher.get_num_connections() >= 1
                     and self.status_publisher.get_num_connections() >= 2
                     and self.trajectory_publisher.get_num_connections() >= 1),
            5.0, "candidate/router nodes did not subscribe")
        self.wait_until(
            lambda: self.command_is_active(self.goal_generation), 5.0,
            "synthetic planner did not produce a bound candidate")
        self.wait_until(
            lambda: self.follow_is_active(
                self.latest_integration("follow_commands")),
            2.0, "router did not accept the goal-bound candidate")

        rospy.wait_for_service("/follow/set_armed", timeout=3.0)
        rospy.wait_for_service("/follow/set_emergency_stop", timeout=3.0)
        arm = rospy.ServiceProxy("/follow/set_armed", SetBool)
        estop = rospy.ServiceProxy("/follow/set_emergency_stop", SetBool)

        # The production controller remains disarmed despite a valid planner.
        self.wait_until(
            lambda: self.twist_is_zero(
                self.latest_integration("velocities")),
            1.0, "disarmed candidate controller was not stopped")
        self.assert_graph_isolation()

        self.assertTrue(arm(True).success)
        self.wait_until(
            lambda: self.twist_is_active(
                self.latest_integration("velocities")),
            2.0, "armed candidate did not reach isolated test_cmd_vel")

        # A restarted SCAN process legitimately resets its native trajectory
        # sequence inside a new planner_epoch. The tracker translates that to
        # its own monotonic sequence so the router can accept motion again.
        _before_sequence, tracker_sequence, restart_at = (
            self.assert_planner_restart_sequence_is_monotonic())
        self.wait_until(
            lambda: self.first_zero_velocity_after(restart_at) is not None,
            0.30, "planner restart did not zero test_cmd_vel")
        self.assertLessEqual(
            self.first_zero_velocity_after(restart_at) - restart_at, 0.25,
            "planner restart exceeded the test_cmd_vel revoke budget")
        self.wait_until(
            lambda: (
                self.latest_integration("router_statuses") is not None
                and self.latest_integration("router_statuses").active
                and int(self.latest_integration(
                    "router_statuses").accepted_trajectory_sequence)
                >= tracker_sequence),
            2.0, "router did not recover after planner epoch restart")
        self.wait_until(
            lambda: self.twist_is_active(
                self.latest_integration("velocities")),
            1.0, "isolated output did not recover after planner restart")
        self.assert_graph_isolation()

        # Emergency stop is still the final authority and clears armed.
        estop_at = time.monotonic()
        self.assertTrue(estop(True).success)
        self.wait_until(
            lambda: self.first_zero_velocity_after(estop_at) is not None,
            0.30, "emergency stop did not zero test_cmd_vel")
        self.assertLessEqual(
            self.first_zero_velocity_after(estop_at) - estop_at, 0.25,
            "emergency stop exceeded the test_cmd_vel revoke budget")
        self.assertTrue(estop(False).success)
        time.sleep(0.15)
        self.assertTrue(self.twist_is_zero(
            self.latest_integration("velocities")),
            "clearing emergency stop silently re-armed the controller")
        self.assertTrue(arm(True).success)
        self.wait_until(
            lambda: self.twist_is_active(
                self.latest_integration("velocities")),
            2.0, "explicit re-arm did not restore isolated output")

        # Disarming from active motion is independently bounded; this is not
        # hidden behind the emergency-stop transition above.
        disarm_at = time.monotonic()
        self.assertTrue(arm(False).success)
        self.wait_until(
            lambda: self.first_zero_velocity_after(disarm_at) is not None,
            0.30, "active disarm did not zero test_cmd_vel")
        self.assertLessEqual(
            self.first_zero_velocity_after(disarm_at) - disarm_at, 0.25,
            "active disarm exceeded the test_cmd_vel revoke budget")
        self.assertTrue(arm(True).success)
        self.wait_until(
            lambda: self.twist_is_active(
                self.latest_integration("velocities")),
            2.0, "re-arm after disarm did not restore isolated output")

        # Stop only the fake patched-planner heartbeat. The trajectory and
        # goal still exist, but neither may independently renew authority.
        with self.lock:
            self.respond_enabled = False
        dropout_at = time.monotonic()
        self.wait_until(
            lambda: self.command_is_stopped(self.latest_command()),
            0.35, "candidate did not revoke on planner heartbeat dropout")
        self.wait_until(
            lambda: self.first_zero_velocity_after(dropout_at) is not None,
            0.35, "planner dropout did not zero test_cmd_vel")
        stopped_at = self.first_zero_velocity_after(dropout_at)
        self.assertIsNotNone(stopped_at)
        self.assertLessEqual(stopped_at - dropout_at, 0.25)
        status = self.latest_integration("router_statuses")
        self.assertIsNotNone(status)
        self.assertFalse(status.active)
        self.assert_graph_isolation()

        # Recover once so tracker death is tested from active motion rather
        # than being hidden behind the preceding planner-status dropout.
        with self.lock:
            self.respond_enabled = True
        self.wait_until(
            lambda: self.command_is_active(self.goal_generation),
            3.0, "candidate did not recover after planner heartbeat resumed")
        self.wait_until(
            lambda: self.twist_is_active(
                self.latest_integration("velocities")),
            1.0, "isolated output did not recover before tracker kill")
        self.assert_graph_isolation()

        killed_at = time.monotonic()
        killed, failed = rosnode.kill_nodes(
            ["/scan_trajectory_tracker_node"])
        self.assertIn("/scan_trajectory_tracker_node", killed)
        self.assertFalse(failed)
        self.wait_until(
            lambda: self.first_zero_velocity_after(killed_at) is not None,
            0.5, "tracker death did not stop the isolated output")
        stopped_at = self.first_zero_velocity_after(killed_at)
        self.assertIsNotNone(stopped_at)
        self.assertLessEqual(
            stopped_at - killed_at, 0.25,
            "tracker death exceeded the 0.25 s stop budget")
        self.wait_until(
            lambda: not self.graph_publishers().get(
                "/scan_candidate_isolation/command", []),
            0.5, "tracker command publisher remained after shutdown")
        self.wait_until(
            lambda: not self.graph_publishers().get(
                "/scan_candidate_isolation/execution_frozen", []),
            0.5, "execution_frozen did not become publisher-less")
        self.assertTrue(self.twist_is_zero(
            self.latest_integration("velocities")))

        # execution_frozen is only a planner/tracker coordination hint. A
        # third-party true heartbeat cannot replace a PlannerCommand lease.
        spoof = rospy.Publisher(
            "/scan_candidate_isolation/execution_frozen", Bool,
            queue_size=1)
        self.wait_until(
            lambda: spoof.get_num_connections() >= 1,
            0.5, "frozen spoof did not connect to the synthetic graph")
        spoof_until = time.monotonic() + 0.35
        while time.monotonic() < spoof_until and not rospy.is_shutdown():
            spoof.publish(Bool(data=True))
            time.sleep(0.02)
        self.assertTrue(self.twist_is_zero(
            self.latest_integration("velocities")),
            "execution_frozen alone renewed motion authority")
        self.assertTrue(arm(False).success)


if __name__ == "__main__":
    rospy.init_node("scan_candidate_isolation_test")
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_candidate_isolation",
        ScanCandidateIsolationTest)
