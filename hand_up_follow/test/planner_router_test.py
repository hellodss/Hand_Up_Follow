#!/usr/bin/env python3
"""Black-box safety contract for the planner backend router."""

import threading
import time
import unittest

import rospy
import rostest

from hand_up_follow.msg import FollowCommand, PlannerCommand, PlannerStatus


EPSILON = 1.0e-6


class PlannerRouterTest(unittest.TestCase):
    def setUp(self):
        self.lock = threading.RLock()
        self.commands = []
        self.statuses = []

        self.publisher = rospy.Publisher(
            "/follow/planner/direct_p/command", PlannerCommand, queue_size=10)
        rospy.Subscriber(
            "/follow/command", FollowCommand, self.on_command, queue_size=100)
        rospy.Subscriber(
            "/follow/planner/status", PlannerStatus, self.on_status,
            queue_size=100)

    def on_command(self, message):
        with self.lock:
            self.commands.append((time.monotonic(), message))
            if len(self.commands) > 2000:
                del self.commands[:1000]

    def on_status(self, message):
        with self.lock:
            self.statuses.append((time.monotonic(), message))
            if len(self.statuses) > 2000:
                del self.statuses[:1000]

    @staticmethod
    def wait_until(predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.005)
        if not predicate():
            raise AssertionError(message)

    def latest_command(self):
        with self.lock:
            return self.commands[-1][1] if self.commands else None

    def latest_status(self):
        with self.lock:
            return self.statuses[-1][1] if self.statuses else None

    def command_events_since(self, started):
        with self.lock:
            return [event for event in self.commands if event[0] >= started]

    @staticmethod
    def is_zero(message):
        return (message is not None
                and not message.has_target
                and abs(message.vx) <= EPSILON
                and abs(message.vy) <= EPSILON
                and abs(message.wz) <= EPSILON)

    @staticmethod
    def status_text(message):
        if message is None:
            return ""
        values = []
        for field in message.__slots__:
            value = getattr(message, field)
            if isinstance(value, str):
                values.append(value)
        return " ".join(values).lower()

    def status_mentions(self, *needles):
        text = self.status_text(self.latest_status())
        return any(needle in text for needle in needles)

    @staticmethod
    def make_command(generation, backend="direct_p", stamp=None,
                     vx=0.31, vy=0.0, wz=-0.27, valid=True):
        command = PlannerCommand()
        command.header.stamp = stamp if stamp is not None else rospy.Time.now()
        command.header.frame_id = "base_link"
        command.backend = backend
        command.goal_generation = generation
        command.valid = valid
        command.mode = PlannerCommand.MODE_APPROACH
        command.has_target = True
        command.target_state = PlannerCommand.TARGET_TRACKED
        command.vx = vx
        command.vy = vy
        command.wz = wz
        command.target_cx = 0.40
        command.target_h = 0.65
        command.detail = "planner_router_rostest"
        return command

    def publish_repeated(self, message, count=5, period=0.01,
                         refresh_stamp=False):
        for _ in range(count):
            if refresh_stamp:
                message.header.stamp = rospy.Time.now()
            self.publisher.publish(message)
            rospy.sleep(period)

    def wait_for_motion(self, vx, wz, label):
        def matches():
            command = self.latest_command()
            return (command is not None
                    and command.mode == FollowCommand.MODE_APPROACH
                    and command.has_target
                    and command.target_state == FollowCommand.TARGET_TRACKED
                    and abs(command.vx - vx) <= EPSILON
                    and abs(command.vy) <= EPSILON
                    and abs(command.wz - wz) <= EPSILON
                    and abs(command.target_cx - 0.40) <= EPSILON
                    and abs(command.target_h - 0.65) <= EPSILON)

        self.wait_until(matches, 1.0, "%s was not routed" % label)

    def require_zero_after(self, started, label):
        self.wait_until(
            lambda: any(self.is_zero(message)
                        for _, message in self.command_events_since(started)),
            1.0, "%s did not produce a fail-closed command" % label)

        # A rejected sample must not leave a previously accepted command
        # latched until its timeout expires.
        barrier = time.monotonic()
        rospy.sleep(0.08)
        events = self.command_events_since(barrier)
        self.assertGreaterEqual(
            len(events), 2, "%s did not maintain router output" % label)
        nonzero = [message for _, message in events if not self.is_zero(message)]
        self.assertFalse(nonzero, "%s republished an unsafe command" % label)

    def require_rejection(self, message, reason_tokens, label):
        started = time.monotonic()
        self.publish_repeated(message)
        self.require_zero_after(started, label)
        self.wait_until(
            lambda: self.status_mentions(*reason_tokens),
            1.0, "%s status did not explain rejection (status=%r)" %
            (label, self.latest_status()))
        status = self.latest_status()
        self.assertFalse(status.command_valid,
                         "%s status marked command valid" % label)
        self.assertFalse(status.active,
                         "%s status remained active" % label)
        self.assertIn(
            status.state,
            (PlannerStatus.STATE_STALE, PlannerStatus.STATE_REJECTED),
            "%s status did not enter a safe rejection state" % label)

    def require_stopped(self, message, reason_tokens, label):
        started = time.monotonic()
        self.publish_repeated(message)
        self.require_zero_after(started, label)
        terminal = self.latest_command()
        self.assertTrue(
            self.is_zero(terminal),
            "%s terminal heartbeat was not sanitized" % label)
        self.assertEqual(
            terminal.mode, message.mode,
            "%s terminal heartbeat lost behavior mode" % label)
        self.assertEqual(
            terminal.target_state, message.target_state,
            "%s terminal heartbeat lost target state" % label)
        self.wait_until(
            lambda: (self.latest_status() is not None
                     and self.latest_status().state
                     == PlannerStatus.STATE_STOPPED
                     and self.status_mentions(*reason_tokens)),
            1.0, "%s was not diagnosed as stopped" % label)
        status = self.latest_status()
        self.assertFalse(status.active,
                         "%s status remained active" % label)
        self.assertFalse(status.command_valid,
                         "%s status marked command valid" % label)

    def test_router_safety_contract(self):
        self.wait_until(
            lambda: self.publisher.get_num_connections() > 0,
            3.0, "router did not subscribe to the direct_p command topic")
        self.wait_until(
            lambda: self.latest_command() is not None,
            2.0, "router did not publish an initial command")
        self.wait_until(
            lambda: self.latest_status() is not None,
            2.0, "router did not publish planner status")

        # Startup is fail-closed even before any backend command arrives.
        self.assertTrue(self.is_zero(self.latest_command()),
                        "router must start with an idle zero command")
        self.assertEqual(self.latest_command().mode, FollowCommand.MODE_IDLE)
        self.assertEqual(
            self.latest_command().target_state, FollowCommand.TARGET_NONE)
        self.assertTrue(
            self.status_mentions(
                "waiting", "no_input", "no input", "no_command", "startup"),
            "startup status must diagnose missing input: %r" %
            self.latest_status())
        status = self.latest_status()
        self.assertEqual(status.active_backend, "direct_p")
        self.assertEqual(status.shadow_backend, "none")
        self.assertEqual(status.state, PlannerStatus.STATE_WAITING)
        self.assertFalse(status.active)
        self.assertFalse(status.command_fresh)
        self.assertFalse(status.command_valid)
        self.assertEqual(status.expected_goal_generation, 0)
        self.assertEqual(
            status.authority_mode, PlannerStatus.AUTHORITY_BOOTSTRAP)
        self.assertTrue(status.authority_ready)
        self.assertFalse(status.goal_fresh)

        # A fresh command from the active backend is passed through without
        # changing its behavior metadata or planar velocity.
        accepted = self.make_command(0)
        self.publish_repeated(accepted, refresh_stamp=True)
        self.wait_for_motion(accepted.vx, accepted.wz, "fresh active command")
        self.wait_until(
            lambda: (self.latest_status() is not None
                     and self.latest_status().state
                     == PlannerStatus.STATE_ACTIVE),
            1.0, "status did not report an active planner command")
        status = self.latest_status()
        self.assertEqual(status.active_backend, "direct_p")
        self.assertEqual(status.selected_backend, "direct_p")
        self.assertEqual(status.accepted_goal_generation, 0)
        self.assertEqual(status.state, PlannerStatus.STATE_ACTIVE)
        self.assertTrue(status.active)
        self.assertTrue(status.command_fresh)
        self.assertTrue(status.command_valid)

        # The payload backend is authoritative too: publishing a command on
        # the active topic cannot impersonate another backend.
        self.require_rejection(
            self.make_command(0, backend="scan_planner"),
            ("inactive", "backend", "mismatch"), "inactive backend")

        invalid = self.make_command(0, valid=False)
        invalid.detail = ""
        self.require_stopped(
            invalid, ("invalid",), "planner invalid command")

        no_target = self.make_command(0)
        no_target.has_target = False
        no_target.target_state = PlannerCommand.TARGET_NONE
        self.require_stopped(
            no_target, ("target",), "valid command without a target")

        stale = rospy.Time.now() - rospy.Duration(1.0)
        self.require_rejection(
            self.make_command(0, stamp=stale),
            ("stale", "expired", "old"), "stale source stamp")

        self.require_rejection(
            self.make_command(0, stamp=rospy.Time(0)),
            ("zero", "stamp"), "zero source stamp")

        wrong_frame = self.make_command(0)
        wrong_frame.header.frame_id = "base_footprint"
        self.require_rejection(
            wrong_frame, ("frame", "mismatch"), "wrong command frame")

        self.require_rejection(
            self.make_command(0, vx=float("nan")),
            ("finite", "nan", "invalid"), "NaN velocity")
        self.require_rejection(
            self.make_command(0, wz=float("inf")),
            ("finite", "inf", "invalid"), "infinite velocity")

        # FollowCommand now represents lateral velocity, but direct_p keeps the
        # fail-closed default until a profile explicitly enables vy.
        self.require_rejection(
            self.make_command(0, vy=0.10),
            ("lateral", "vy", "unsupported"), "unsupported lateral velocity")

        nonzero_bootstrap = self.make_command(0)
        nonzero_bootstrap.backend_epoch = 10
        self.require_rejection(
            nonzero_bootstrap,
            ("bootstrap", "authority", "nonzero"),
            "nonzero bootstrap authority field")

        self.require_rejection(
            self.make_command(1),
            ("generation", "mismatch", "unexpected"),
            "goal generation mismatch")

        # Keep this inside command_timeout so the old cache-on-reject bug
        # would become active as ROS time catches up during the zero window.
        future = rospy.Time.now() + rospy.Duration(0.12)
        self.require_rejection(
            self.make_command(0, stamp=future),
            ("future", "stamp", "clock"), "future source stamp")

        # Finally verify the accepted command itself expires. No stale planner
        # heartbeat may keep the robot moving.
        final_command = self.make_command(0)
        self.publish_repeated(final_command, refresh_stamp=True)
        self.wait_for_motion(
            final_command.vx, final_command.wz, "pre-timeout command")
        stopped_at = time.monotonic()
        self.require_zero_after(stopped_at, "command timeout")
        self.wait_until(
            lambda: self.status_mentions("stale", "timeout", "expired"),
            1.0, "timeout status was not diagnostic")
        status = self.latest_status()
        self.assertEqual(status.state, PlannerStatus.STATE_STALE)
        self.assertTrue(status.command_age >= 0.20)
        self.assertFalse(status.active)
        self.assertFalse(status.command_fresh)
        self.assertFalse(status.command_valid)


if __name__ == "__main__":
    rospy.init_node("planner_router_test")
    rostest.rosrun("hand_up_follow", "planner_router", PlannerRouterTest)
