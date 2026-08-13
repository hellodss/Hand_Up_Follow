#!/usr/bin/env python3
import threading

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBoolResponse

from go2_follow.msg import FollowCommand


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class FollowControllerNode:
    def __init__(self):
        self.rate_hz = float(rospy.get_param("~rate", 25.0))
        self.alpha = clamp(float(rospy.get_param("~smooth_alpha", 0.2)), 0.0, 1.0)
        self.max_vx = float(rospy.get_param("~max_vx", 0.4))
        self.max_wz = float(rospy.get_param("~max_wz", 0.96))
        self.command_timeout = float(rospy.get_param("~command_timeout", 0.5))
        self.max_accel_vx = float(rospy.get_param("~max_accel_vx", 0.8))
        self.max_accel_wz = float(rospy.get_param("~max_accel_wz", 2.0))
        self.armed = bool(rospy.get_param("~armed_on_start", False))
        self.emergency_stop = False
        self.command = None
        self.command_time = rospy.Time(0)
        self.vx = 0.0
        self.wz = 0.0
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("cmd_vel", Twist, queue_size=1)
        self.armed_publisher = rospy.Publisher("follow/armed", Bool, queue_size=1, latch=True)
        self.estop_publisher = rospy.Publisher("follow/emergency_stop", Bool, queue_size=1, latch=True)
        self.command_subscriber = rospy.Subscriber(
            "follow/command", FollowCommand, self.on_command, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / max(self.rate_hz, 1.0)), self.on_timer)
        self.arm_service = rospy.Service("follow/set_armed", SetBool, self.set_armed)
        self.estop_service = rospy.Service("follow/set_emergency_stop", SetBool, self.set_emergency_stop)
        rospy.on_shutdown(self.stop)
        self.publish_safety_state()
        rospy.loginfo("Follow controller started at %.1f Hz; command timeout %.2f s; armed=%s",
                      self.rate_hz, self.command_timeout, self.armed)

    def set_armed(self, request):
        with self.lock:
            if request.data and self.emergency_stop:
                return SetBoolResponse(False, "clear emergency stop before arming")
            self.armed = request.data
            if not self.armed:
                self.vx, self.wz = 0.0, 0.0
        self.publish_safety_state()
        if not request.data:
            self.publish(0.0, 0.0)
        return SetBoolResponse(True, "controller armed" if request.data else "controller disarmed")

    def set_emergency_stop(self, request):
        with self.lock:
            self.emergency_stop = request.data
            if request.data:
                self.armed = False
                self.vx, self.wz = 0.0, 0.0
        self.publish_safety_state()
        if request.data:
            self.publish(0.0, 0.0)
        return SetBoolResponse(True, "emergency stop active" if request.data else "emergency stop cleared")

    def publish_safety_state(self):
        self.armed_publisher.publish(Bool(self.armed))
        self.estop_publisher.publish(Bool(self.emergency_stop))

    def on_command(self, message):
        with self.lock:
            self.command = message
            self.command_time = rospy.Time.now()

    def on_timer(self, event):
        now = rospy.Time.now()
        with self.lock:
            command = self.command
            command_age = (now - self.command_time).to_sec()
            armed = self.armed
            emergency_stop = self.emergency_stop

        safe = (armed and not emergency_stop
                and command is not None and command_age <= self.command_timeout
                and command.has_target
                and command.target_state != FollowCommand.TARGET_NONE
                and command.mode in (FollowCommand.MODE_FOLLOW, FollowCommand.MODE_APPROACH))
        if not safe:
            # Safety stops bypass filters: stale commands and confirmed target loss
            # must never leave a residual velocity on the robot.
            self.vx, self.wz = 0.0, 0.0
            self.publish(0.0, 0.0)
            return
        else:
            target_vx, target_wz = float(command.vx), float(command.wz)

        target_vx = clamp(target_vx, -self.max_vx, self.max_vx)
        target_wz = clamp(target_wz, -self.max_wz, self.max_wz)
        nominal_dt = 1.0 / max(self.rate_hz, 1.0)
        dt = nominal_dt if event.last_real is None else max(
            (event.current_real - event.last_real).to_sec(), nominal_dt)
        filtered_vx = self.alpha * target_vx + (1.0 - self.alpha) * self.vx
        filtered_wz = self.alpha * target_wz + (1.0 - self.alpha) * self.wz
        self.vx += clamp(filtered_vx - self.vx, -self.max_accel_vx * dt, self.max_accel_vx * dt)
        self.wz += clamp(filtered_wz - self.wz, -self.max_accel_wz * dt, self.max_accel_wz * dt)
        self.publish(self.vx, self.wz)

    def publish(self, vx, wz):
        message = Twist()
        message.linear.x = vx
        message.angular.z = wz
        self.publisher.publish(message)

    def stop(self):
        self.timer.shutdown()
        self.vx, self.wz = 0.0, 0.0
        for _ in range(3):
            self.publish(0.0, 0.0)
            rospy.sleep(0.02)


def main():
    rospy.init_node("follow_controller_node")
    FollowControllerNode()
    rospy.spin()


if __name__ == "__main__":
    main()
