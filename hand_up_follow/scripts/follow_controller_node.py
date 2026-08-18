#!/usr/bin/env python3
import math
import secrets
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBoolResponse

from hand_up_follow.msg import FollowCommand, SafetyState


MAX_RATE_HZ = 200.0
MAX_COMMAND_TIMEOUT = 1.0
MAX_ENGINEERING_LINEAR_SPEED = 2.0
MAX_ENGINEERING_ANGULAR_SPEED = 4.0
MAX_ENGINEERING_LINEAR_ACCEL = 20.0
MAX_ENGINEERING_ANGULAR_ACCEL = 40.0
MAX_SLEW_DT = 0.1


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class FollowControllerNode:
    def __init__(self):
        self.rate_hz = float(rospy.get_param("~rate", 25.0))
        self.alpha = float(rospy.get_param("~smooth_alpha", 0.2))
        self.max_vx = float(rospy.get_param("~max_vx", 0.4))
        self.max_vy = float(rospy.get_param("~max_vy", 0.0))
        self.max_wz = float(rospy.get_param("~max_wz", 0.96))
        self.command_timeout = float(rospy.get_param("~command_timeout", 0.5))
        self.max_accel_vx = float(rospy.get_param("~max_accel_vx", 0.8))
        self.max_accel_vy = float(rospy.get_param("~max_accel_vy", 0.8))
        self.max_accel_wz = float(rospy.get_param("~max_accel_wz", 2.0))
        self._validate_configuration()
        self.alpha = clamp(self.alpha, 0.0, 1.0)
        self.armed = bool(rospy.get_param("~armed_on_start", False))
        self.emergency_stop = False
        # Randomized process epoch + monotonic state generation. Heartbeats keep
        # the same value; restart or any armed/estop change produces a new token.
        self.safety_revision = secrets.randbelow(4294967295) + 1
        self.command = None
        self.command_time = rospy.Time(0)
        self.command_received_mono = None
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_update_mono = time.monotonic()
        self.shutdown_requested = False
        self.watchdog_stop_event = threading.Event()
        self.lock = threading.RLock()
        self.publisher = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        self.armed_publisher = rospy.Publisher("follow/armed", Bool, queue_size=1, latch=True)
        self.estop_publisher = rospy.Publisher("follow/emergency_stop", Bool, queue_size=1, latch=True)
        self.safety_publisher = rospy.Publisher(
            "follow/safety_state", SafetyState, queue_size=1, latch=True)
        self.command_subscriber = rospy.Subscriber(
            "follow/command", FollowCommand, self.on_command, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(self.rate_hz, 1.0)), self.on_timer)
        self.arm_service = rospy.Service("follow/set_armed", SetBool, self.set_armed)
        self.estop_service = rospy.Service("follow/set_emergency_stop", SetBool, self.set_emergency_stop)
        self.watchdog_thread = threading.Thread(
            target=self.run_wall_safety_watchdog,
            name="follow_controller_wall_watchdog", daemon=True)
        rospy.on_shutdown(self.stop)
        self.publish_safety_state()
        self.watchdog_thread.start()
        rospy.loginfo("Follow controller started at %.1f Hz; command timeout %.2f s; armed=%s",
                      self.rate_hz, self.command_timeout, self.armed)

    def _validate_configuration(self):
        if (not math.isfinite(self.rate_hz)
                or not 0.0 < self.rate_hz <= MAX_RATE_HZ):
            raise rospy.ROSInitException(
                "rate must be finite and in (0, %.1f]" % MAX_RATE_HZ)
        if not math.isfinite(self.alpha) or not 0.0 <= self.alpha <= 1.0:
            raise rospy.ROSInitException(
                "smooth_alpha must be finite and in [0, 1]")
        velocity_limits = (
            ("max_vx", self.max_vx, MAX_ENGINEERING_LINEAR_SPEED),
            ("max_vy", self.max_vy, MAX_ENGINEERING_LINEAR_SPEED),
            ("max_wz", self.max_wz, MAX_ENGINEERING_ANGULAR_SPEED),
        )
        for name, value, engineering_limit in velocity_limits:
            if (not math.isfinite(value)
                    or not 0.0 <= value <= engineering_limit):
                raise rospy.ROSInitException(
                    "%s must be finite and in [0, %.1f]" %
                    (name, engineering_limit))
        acceleration_limits = (
            ("max_accel_vx", self.max_accel_vx,
             MAX_ENGINEERING_LINEAR_ACCEL),
            ("max_accel_vy", self.max_accel_vy,
             MAX_ENGINEERING_LINEAR_ACCEL),
            ("max_accel_wz", self.max_accel_wz,
             MAX_ENGINEERING_ANGULAR_ACCEL),
        )
        for name, value, engineering_limit in acceleration_limits:
            if (not math.isfinite(value)
                    or not 0.0 < value <= engineering_limit):
                raise rospy.ROSInitException(
                    "%s must be finite and in (0, %.1f]" %
                    (name, engineering_limit))
        if (not math.isfinite(self.command_timeout)
                or not 0.0 < self.command_timeout <= MAX_COMMAND_TIMEOUT):
            raise rospy.ROSInitException(
                "command_timeout must be finite and in (0, %.1f]" %
                MAX_COMMAND_TIMEOUT)

    def set_armed(self, request):
        with self.lock:
            if request.data and self.emergency_stop:
                return SetBoolResponse(False, "clear emergency stop before arming")
            changed = self.armed != request.data
            self.armed = request.data
            if not self.armed:
                self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
            if changed:
                self.last_update_mono = time.monotonic()
                self.safety_revision = (self.safety_revision % 4294967295) + 1
            self._publish_safety_state_locked()
            if not request.data:
                self.publish(0.0, 0.0, 0.0)
        return SetBoolResponse(True, "controller armed" if request.data else "controller disarmed")

    def set_emergency_stop(self, request):
        with self.lock:
            previous_armed = self.armed
            previous_emergency_stop = self.emergency_stop
            self.emergency_stop = request.data
            if request.data:
                self.armed = False
                self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
            if (self.armed != previous_armed
                    or self.emergency_stop != previous_emergency_stop):
                self.last_update_mono = time.monotonic()
                self.safety_revision = (self.safety_revision % 4294967295) + 1
            self._publish_safety_state_locked()
            if request.data:
                self.publish(0.0, 0.0, 0.0)
        return SetBoolResponse(True, "emergency stop active" if request.data else "emergency stop cleared")

    def publish_safety_state(self):
        with self.lock:
            self._publish_safety_state_locked()

    def _publish_safety_state_locked(self, stamp=None):
        stamp = rospy.Time.now() if stamp is None else stamp
        safety = SafetyState()
        safety.header.stamp = stamp
        safety.revision = self.safety_revision
        safety.armed = self.armed
        safety.emergency_stop = self.emergency_stop
        self.safety_publisher.publish(safety)
        self.armed_publisher.publish(Bool(self.armed))
        self.estop_publisher.publish(Bool(self.emergency_stop))

    def on_command(self, message):
        with self.lock:
            if self.shutdown_requested:
                return
            self.command = message
            self.command_time = rospy.Time.now()
            self.command_received_mono = time.monotonic()
            if not self._command_authorized_locked(
                    message, self.command_received_mono):
                self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
                self.last_update_mono = self.command_received_mono
                self.publish(0.0, 0.0, 0.0)

    def _command_authorized_locked(self, command, now_mono):
        if command is None or self.command_received_mono is None:
            return False
        receipt_age = now_mono - self.command_received_mono
        target_vx = float(command.vx)
        target_vy = float(command.vy)
        target_wz = float(command.wz)
        return (self.armed and not self.emergency_stop
                and 0.0 <= receipt_age <= self.command_timeout
                and math.isfinite(target_vx)
                and math.isfinite(target_vy)
                and math.isfinite(target_wz)
                and command.has_target
                and command.target_state != FollowCommand.TARGET_NONE
                and command.mode in (
                    FollowCommand.MODE_FOLLOW, FollowCommand.MODE_APPROACH))

    def run_wall_safety_watchdog(self):
        period = min(0.05, max(0.01, self.command_timeout / 4.0))
        while (not self.watchdog_stop_event.wait(period)
               and not rospy.is_shutdown()):
            with self.lock:
                if self.shutdown_requested:
                    return
                if not self._command_authorized_locked(
                        self.command, time.monotonic()):
                    self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
                    self.last_update_mono = time.monotonic()
                    self.publish(0.0, 0.0, 0.0)

    def on_timer(self, _event):
        now = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            command = self.command
            command_age = (now - self.command_time).to_sec()
            receipt_age = (float("inf") if self.command_received_mono is None
                           else now_mono - self.command_received_mono)
            raw_dt = max(0.0, now_mono - self.last_update_mono)
            self.last_update_mono = now_mono
            target_vx = float(command.vx) if command is not None else 0.0
            target_vy = float(command.vy) if command is not None else 0.0
            target_wz = float(command.wz) if command is not None else 0.0
            command_is_finite = all(math.isfinite(value) for value in (
                target_vx, target_vy, target_wz))
            safe = (self.armed and not self.emergency_stop
                    and command is not None
                    and 0.0 <= command_age <= self.command_timeout
                    and 0.0 <= receipt_age <= self.command_timeout
                    and command_is_finite
                    and command.has_target
                    and command.target_state != FollowCommand.TARGET_NONE
                    and command.mode in (
                        FollowCommand.MODE_FOLLOW, FollowCommand.MODE_APPROACH))
            if not safe:
                # Safety stops bypass filters: stale, future-dated and invalid
                # commands must never leave a residual velocity on the robot.
                self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
                self.publish(0.0, 0.0, 0.0)
            else:
                target_vx = clamp(target_vx, -self.max_vx, self.max_vx)
                target_vy = clamp(target_vy, -self.max_vy, self.max_vy)
                target_wz = clamp(target_wz, -self.max_wz, self.max_wz)
                # Slew budget is wall-time only. ROS Timer can deliver a burst
                # of catch-up callbacks after a /clock jump; granting a nominal
                # period to every callback would multiply the acceleration
                # allowance without real time passing.
                dt = clamp(raw_dt, 0.0, MAX_SLEW_DT)
                filtered_vx = self.alpha * target_vx + (1.0 - self.alpha) * self.vx
                filtered_vy = self.alpha * target_vy + (1.0 - self.alpha) * self.vy
                filtered_wz = self.alpha * target_wz + (1.0 - self.alpha) * self.wz
                self.vx += clamp(
                    filtered_vx - self.vx, -self.max_accel_vx * dt, self.max_accel_vx * dt)
                self.vy += clamp(
                    filtered_vy - self.vy, -self.max_accel_vy * dt, self.max_accel_vy * dt)
                self.wz += clamp(
                    filtered_wz - self.wz, -self.max_accel_wz * dt, self.max_accel_wz * dt)
                self.publish(self.vx, self.vy, self.wz)
            self._publish_safety_state_locked(now)

    def publish(self, vx, vy, wz):
        message = Twist()
        message.linear.x = vx
        message.linear.y = vy
        message.angular.z = wz
        self.publisher.publish(message)

    def stop(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.watchdog_stop_event.set()
        self.timer.shutdown()
        if (self.watchdog_thread.is_alive()
                and threading.current_thread() is not self.watchdog_thread):
            self.watchdog_thread.join(timeout=1.0)
        with self.lock:
            if self.armed:
                self.armed = False
                self.safety_revision = (self.safety_revision % 4294967295) + 1
            self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
            self.last_update_mono = time.monotonic()
            self.publish(0.0, 0.0, 0.0)
            self._publish_safety_state_locked()


def main():
    rospy.init_node("follow_controller_node")
    FollowControllerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
