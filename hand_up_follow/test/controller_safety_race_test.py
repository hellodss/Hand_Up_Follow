#!/usr/bin/env python3
import math
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from hand_up_follow.msg import FollowCommand, SafetyState


ZERO_EPSILON = 1.0e-6


class ControllerSafetyRaceTest:
    def __init__(self):
        self.lock = threading.RLock()
        self.command = self.make_command(0.30, 0.18, 0.20)
        self.velocity_events = []
        self.safety_events = []

        self.command_publisher = rospy.Publisher(
            "follow/command", FollowCommand, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=200)
        rospy.Subscriber(
            "follow/safety_state", SafetyState, self.on_safety, queue_size=20)
        self.publish_timer = rospy.Timer(rospy.Duration(0.005), self.publish_command)

    @staticmethod
    def make_command(vx, vy, wz):
        command = FollowCommand()
        command.mode = FollowCommand.MODE_FOLLOW
        command.has_target = True
        command.target_state = FollowCommand.TARGET_TRACKED
        command.vx = vx
        command.vy = vy
        command.wz = wz
        return command

    def set_command(self, vx, vy, wz):
        with self.lock:
            self.command = self.make_command(vx, vy, wz)

    def publish_command(self, _event):
        with self.lock:
            command = self.command
        self.command_publisher.publish(command)

    def on_velocity(self, message):
        received = time.monotonic()
        with self.lock:
            self.velocity_events.append(
                (received, float(message.linear.x),
                 float(message.linear.y), float(message.angular.z)))
            if len(self.velocity_events) > 4000:
                del self.velocity_events[:2000]

    def on_safety(self, message):
        received = time.monotonic()
        with self.lock:
            self.safety_events.append((received, message))
            if len(self.safety_events) > 1000:
                del self.safety_events[:500]

    @staticmethod
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    @staticmethod
    def wait_until(predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.005)
        if not predicate():
            raise AssertionError(message)

    def latest_safety(self):
        with self.lock:
            return self.safety_events[-1][1] if self.safety_events else None

    def safety_count(self):
        with self.lock:
            return len(self.safety_events)

    def velocity_since(self, started):
        with self.lock:
            return [event for event in self.velocity_events if event[0] >= started]

    def wait_for_safety(self, revision, armed, emergency_stop, label):
        def matches():
            state = self.latest_safety()
            return (state is not None and state.revision > revision
                    and state.armed == armed
                    and state.emergency_stop == emergency_stop)

        self.wait_until(matches, 1.0, "%s safety state was not published" % label)
        return self.latest_safety()

    def wait_for_motion(self, started, label):
        self.wait_until(
            lambda: any(
                abs(vx) > ZERO_EPSILON
                and abs(vy) > ZERO_EPSILON
                and abs(wz) > ZERO_EPSILON
                for _, vx, vy, wz in self.velocity_since(started)),
            1.0,
            "%s did not produce motion" % label)

    def require_zero_window(self, started, duration, label):
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            events = self.velocity_since(started)
            nonzero = [event for event in events
                       if (abs(event[1]) > ZERO_EPSILON
                           or abs(event[2]) > ZERO_EPSILON
                           or abs(event[3]) > ZERO_EPSILON)]
            if nonzero:
                raise AssertionError(
                    "%s published nonzero cmd_vel: %r" % (label, nonzero[0]))
            rospy.sleep(0.005)

        events = self.velocity_since(started)
        self.require(len(events) >= 10, "%s did not keep publishing cmd_vel" % label)
        self.require(time.monotonic() - started >= duration,
                     "%s observation window was too short" % label)

    def wait_for_zero_barrier(self, started, label):
        def first_zero():
            for event in self.velocity_since(started):
                if (abs(event[1]) <= ZERO_EPSILON
                        and abs(event[2]) <= ZERO_EPSILON
                        and abs(event[3]) <= ZERO_EPSILON):
                    return event[0]
            return None

        deadline = time.monotonic() + 1.0
        barrier = first_zero()
        while barrier is None and time.monotonic() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.005)
            barrier = first_zero()
        self.require(barrier is not None, "%s did not publish a zero velocity" % label)
        return barrier

    def run(self):
        self.wait_until(
            lambda: self.command_publisher.get_num_connections() > 0,
            3.0,
            "controller did not subscribe to follow/command")
        rospy.wait_for_service("follow/set_armed", timeout=3.0)
        rospy.wait_for_service("follow/set_emergency_stop", timeout=3.0)
        arm = rospy.ServiceProxy("follow/set_armed", SetBool)
        estop = rospy.ServiceProxy("follow/set_emergency_stop", SetBool)

        # SafetyState is both a latched state snapshot and a live heartbeat.
        initial_count = self.safety_count()
        self.wait_until(
            lambda: self.safety_count() >= initial_count + 5,
            1.0,
            "SafetyState heartbeat is not active")
        with self.lock:
            heartbeat = [message for _, message in self.safety_events[-5:]]
        self.require(all(not state.armed and not state.emergency_stop for state in heartbeat),
                     "controller must start disarmed without emergency stop")
        self.require(all(state.revision == heartbeat[0].revision for state in heartbeat),
                     "SafetyState revision must change only when safety state changes")
        self.require(heartbeat[0].revision != 0,
                     "SafetyState process generation must be nonzero")
        self.require(all(heartbeat[index].header.stamp < heartbeat[index + 1].header.stamp
                         for index in range(len(heartbeat) - 1)),
                     "SafetyState heartbeat stamps must increase")
        self.require((rospy.Time.now() - heartbeat[-1].header.stamp).to_sec() < 0.2,
                     "SafetyState heartbeat is stale")
        revision = heartbeat[-1].revision

        armed_at = time.monotonic()
        self.require(arm(True).success, "arming failed")
        state = self.wait_for_safety(revision, True, False, "armed")
        revision = state.revision
        self.wait_for_motion(armed_at, "armed controller")

        # Commands continue at 200 Hz throughout this call. Once the service
        # returns, every observed output must already be zero.
        self.require(arm(False).success, "disarming failed")
        disarmed_at = time.monotonic()
        state = self.wait_for_safety(revision, False, False, "disarmed")
        revision = state.revision
        self.require_zero_window(disarmed_at, 0.35, "disarmed controller")

        rearmed_at = time.monotonic()
        self.require(arm(True).success, "re-arming failed")
        state = self.wait_for_safety(revision, True, False, "re-armed")
        revision = state.revision
        self.wait_for_motion(rearmed_at, "re-armed controller")

        self.require(estop(True).success, "setting emergency stop failed")
        estopped_at = time.monotonic()
        state = self.wait_for_safety(revision, False, True, "emergency-stopped")
        revision = state.revision
        self.require_zero_window(estopped_at, 0.35, "emergency-stopped controller")

        self.require(estop(False).success, "clearing emergency stop failed")
        cleared_at = time.monotonic()
        state = self.wait_for_safety(revision, False, False, "cleared emergency stop")
        revision = state.revision
        self.require(not state.armed, "clearing emergency stop must not re-arm the controller")
        self.require_zero_window(cleared_at, 0.35, "cleared but disarmed controller")

        # Invalid floating-point input is tested while armed, so zero output
        # cannot be attributed to the disarmed state.
        finite_at = time.monotonic()
        self.require(arm(True).success, "arming for invalid-number tests failed")
        state = self.wait_for_safety(revision, True, False, "invalid-number test armed")
        self.wait_for_motion(finite_at, "invalid-number test setup")

        nan_at = time.monotonic()
        self.set_command(float("nan"), 0.18, 0.20)
        nan_zero = self.wait_for_zero_barrier(nan_at, "NaN command")
        self.require_zero_window(nan_zero, 0.30, "NaN command")

        finite_at = time.monotonic()
        self.set_command(0.30, 0.18, 0.20)
        self.wait_for_motion(finite_at, "finite command after NaN")

        nan_vy_at = time.monotonic()
        self.set_command(0.30, float("nan"), 0.20)
        nan_vy_zero = self.wait_for_zero_barrier(
            nan_vy_at, "NaN lateral command")
        self.require_zero_window(
            nan_vy_zero, 0.30, "NaN lateral command")

        finite_at = time.monotonic()
        self.set_command(0.30, 0.18, 0.20)
        self.wait_for_motion(finite_at, "finite command after lateral NaN")

        inf_at = time.monotonic()
        self.set_command(0.30, 0.18, float("inf"))
        inf_zero = self.wait_for_zero_barrier(inf_at, "Inf command")
        self.require_zero_window(inf_zero, 0.30, "Inf command")

        self.require(all(math.isfinite(value)
                         for _, vx, vy, wz in self.velocity_since(inf_zero)
                         for value in (vx, vy, wz)),
                     "controller propagated a non-finite cmd_vel")


class ControllerSafetyRaceTestCase(unittest.TestCase):
    def test_controller_safety_race(self):
        test = ControllerSafetyRaceTest()
        try:
            test.run()
        finally:
            test.publish_timer.shutdown()
        rospy.loginfo("controller safety race regression test passed")


if __name__ == "__main__":
    rospy.init_node("controller_safety_race_test")
    rostest.rosrun(
        "hand_up_follow", "controller_safety_race", ControllerSafetyRaceTestCase)
