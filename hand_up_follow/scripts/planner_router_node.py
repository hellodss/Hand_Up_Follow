#!/usr/bin/env python3
"""Fail-closed arbitration boundary between planner backends and control."""

import math
import threading
import time

import rospy

from hand_up_follow.msg import FollowCommand, PlannerCommand, PlannerStatus


class PlannerRouterNode:
    MOTION_MODES = (PlannerCommand.MODE_FOLLOW, PlannerCommand.MODE_APPROACH)
    TARGET_STATES = (
        PlannerCommand.TARGET_NONE,
        PlannerCommand.TARGET_TRACKED,
        PlannerCommand.TARGET_COASTING,
    )
    MODES = (
        PlannerCommand.MODE_IDLE,
        PlannerCommand.MODE_FOLLOW,
        PlannerCommand.MODE_APPROACH,
        PlannerCommand.MODE_HOLD,
        PlannerCommand.MODE_ACTION,
    )

    def __init__(self):
        self.active_backend = str(
            rospy.get_param("~planner_backend", "direct_p")).strip()
        self.shadow_backend = str(
            rospy.get_param("~planner_shadow_backend", "none")).strip()
        self.expected_generation = int(
            rospy.get_param("~planner_expected_goal_generation", 0))
        self.command_timeout = float(
            rospy.get_param("~planner_command_timeout", 0.5))
        self.future_tolerance = float(
            rospy.get_param("~planner_future_stamp_tolerance", 0.1))
        self.command_frame = str(
            rospy.get_param("~planner_command_frame", "base_link")).strip()
        self.rate_hz = float(rospy.get_param("~planner_rate", 25.0))
        self.status_rate_hz = float(
            rospy.get_param("~planner_status_rate", 10.0))
        self.vy_epsilon = float(
            rospy.get_param("~planner_vy_epsilon", 1e-4))
        self._validate_configuration()
        if (rospy.resolve_name("follow/planner/active_command")
                == rospy.resolve_name("follow/command")):
            raise rospy.ROSInitException(
                "planner input and routed command output must be different topics")

        self.command = None
        self.command_received_mono = None
        self.last_status_publish_mono = 0.0
        self.shutdown_requested = False
        self.stop_event = threading.Event()
        self.lock = threading.RLock()

        self.command_publisher = rospy.Publisher(
            "follow/command", FollowCommand, queue_size=1)
        self.status_publisher = rospy.Publisher(
            "follow/planner/status", PlannerStatus, queue_size=1, latch=True)
        self.command_subscriber = rospy.Subscriber(
            "follow/planner/active_command", PlannerCommand,
            self.on_command, queue_size=1)
        self.worker = threading.Thread(
            target=self.run_wall_timer, name="planner_router_wall_timer",
            daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.worker.start()
        rospy.loginfo(
            "Planner router active_backend=%s shadow_backend=%s "
            "generation=%u timeout=%.3fs",
            self.active_backend, self.shadow_backend,
            self.expected_generation, self.command_timeout)

    def _validate_configuration(self):
        if not self.active_backend or self.active_backend == "none":
            raise rospy.ROSInitException(
                "planner_backend must name one active backend")
        if self.shadow_backend != "none":
            raise rospy.ROSInitException(
                "shadow planners are reserved for a later phase; "
                "planner_shadow_backend must currently be none")
        if self.active_backend == "direct_p" and self.expected_generation != 0:
            raise rospy.ROSInitException(
                "direct_p requires planner_expected_goal_generation == 0")
        if not self.command_frame:
            raise rospy.ROSInitException("planner_command_frame must not be empty")
        if not 0 <= self.expected_generation <= 0xFFFFFFFFFFFFFFFF:
            raise rospy.ROSInitException(
                "planner_expected_goal_generation must be uint64")
        numeric = (
            ("planner_command_timeout", self.command_timeout, False),
            ("planner_future_stamp_tolerance", self.future_tolerance, True),
            ("planner_rate", self.rate_hz, False),
            ("planner_status_rate", self.status_rate_hz, False),
            ("planner_vy_epsilon", self.vy_epsilon, True),
        )
        for name, value, allow_zero in numeric:
            if (not math.isfinite(value)
                    or value < 0.0
                    or (not allow_zero and value == 0.0)):
                raise rospy.ROSInitException("%s has an invalid value" % name)

    def on_command(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            self.command = message
            self.command_received_mono = time.monotonic()

    @staticmethod
    def stopped_command(message=None):
        output = FollowCommand()
        if message is not None:
            # Preserve diagnostic metadata while revoking motion authority.
            # The controller still rejects unknown enums because has_target is
            # always false on this path.
            output.mode = message.mode
            output.target_state = message.target_state
            output.target_cx = message.target_cx
            output.target_h = message.target_h
        output.has_target = False
        output.vx = 0.0
        output.wz = 0.0
        return output

    def evaluate(self, now_ros, now_mono, message, received_mono):
        status = PlannerStatus()
        status.header.stamp = now_ros
        status.active_backend = self.active_backend
        status.shadow_backend = self.shadow_backend
        status.expected_goal_generation = self.expected_generation
        status.state = PlannerStatus.STATE_WAITING
        status.command_age = -1.0
        status.source_age = -1.0

        if message is None or received_mono is None:
            status.detail = "no_command"
            return self.stopped_command(), status

        status.selected_backend = message.backend
        status.command_age = max(0.0, now_mono - received_mono)
        if status.command_age > self.command_timeout:
            status.state = PlannerStatus.STATE_STALE
            status.detail = "command_stale"
            return self.stopped_command(message), status

        if message.header.stamp == rospy.Time(0):
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "zero_source_stamp"
            return self.stopped_command(message), status
        status.source_age = (now_ros - message.header.stamp).to_sec()
        if status.source_age < -self.future_tolerance:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "future_source_stamp"
            return self.stopped_command(message), status
        if status.source_age > self.command_timeout:
            status.state = PlannerStatus.STATE_STALE
            status.detail = "source_stamp_stale"
            return self.stopped_command(message), status
        status.command_fresh = True

        if message.header.frame_id != self.command_frame:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "command_frame_mismatch"
            return self.stopped_command(message), status
        if message.backend != self.active_backend:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "backend_mismatch"
            return self.stopped_command(message), status
        if message.goal_generation != self.expected_generation:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "goal_generation_mismatch"
            return self.stopped_command(message), status
        status.accepted_goal_generation = message.goal_generation
        if message.mode not in self.MODES:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "invalid_mode"
            return self.stopped_command(message), status
        if message.target_state not in self.TARGET_STATES:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "invalid_target_state"
            return self.stopped_command(message), status
        velocities = (float(message.vx), float(message.vy), float(message.wz))
        if not all(math.isfinite(value) for value in velocities):
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "nonfinite_velocity"
            return self.stopped_command(message), status
        if abs(message.vy) > self.vy_epsilon:
            status.state = PlannerStatus.STATE_REJECTED
            status.detail = "unsupported_vy"
            return self.stopped_command(message), status
        if not message.valid:
            status.state = PlannerStatus.STATE_STOPPED
            status.detail = message.detail or "planner_invalid"
            return self.stopped_command(message), status

        status.command_valid = True
        if message.mode not in self.MOTION_MODES:
            status.state = PlannerStatus.STATE_STOPPED
            status.detail = message.detail or "mode_stop"
            return self.stopped_command(message), status
        if not message.has_target or message.target_state == PlannerCommand.TARGET_NONE:
            status.command_valid = False
            status.state = PlannerStatus.STATE_STOPPED
            status.detail = "no_target"
            return self.stopped_command(message), status

        output = FollowCommand()
        output.mode = message.mode
        output.has_target = True
        output.target_state = message.target_state
        output.vx = message.vx
        output.wz = message.wz
        output.target_cx = message.target_cx
        output.target_h = message.target_h
        status.state = PlannerStatus.STATE_ACTIVE
        status.active = True
        status.detail = message.detail or "active"
        return output, status

    def on_timer(self, _event):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            message = self.command
            received_mono = self.command_received_mono
            output, status = self.evaluate(
                now_ros, now_mono, message, received_mono)
            self.command_publisher.publish(output)
            if (now_mono - self.last_status_publish_mono
                    >= 1.0 / self.status_rate_hz):
                self.status_publisher.publish(status)
                self.last_status_publish_mono = now_mono

    def run_wall_timer(self):
        period = 1.0 / self.rate_hz
        next_tick = time.monotonic()
        while not self.stop_event.is_set() and not rospy.is_shutdown():
            self.on_timer(None)
            next_tick += period
            wait_time = max(0.0, next_tick - time.monotonic())
            if self.stop_event.wait(wait_time):
                break
            if wait_time == 0.0:
                next_tick = time.monotonic()

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.stop_event.set()
        if (self.worker.is_alive()
                and threading.current_thread() is not self.worker):
            self.worker.join(timeout=1.0)
        with self.lock:
            try:
                self.command_publisher.publish(FollowCommand())
            except rospy.ROSException:
                if not rospy.is_shutdown():
                    raise


def main():
    rospy.init_node("planner_router_node")
    PlannerRouterNode()
    rospy.spin()


if __name__ == "__main__":
    main()
