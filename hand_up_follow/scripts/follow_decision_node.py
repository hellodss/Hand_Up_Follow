#!/usr/bin/env python3
import math
import threading
import time

import rospy

from hand_up_follow.msg import FollowCommand, SelectedTarget, TrackedTarget


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class FollowDecision:
    def __init__(self):
        self.desired_distance = float(rospy.get_param("~desired_distance", 1.2))
        self.distance_tolerance = float(rospy.get_param("~distance_tolerance", 0.15))
        self.heading_tolerance = float(rospy.get_param("~heading_tolerance", 0.10))
        self.k_distance = float(rospy.get_param("~k_distance", 0.8))
        self.k_heading = float(rospy.get_param("~k_heading", 1.2))
        self.max_vx = float(rospy.get_param("~max_vx", 0.4))
        self.max_wz = float(rospy.get_param("~max_wz", 0.96))
        self.lost_max_vx = float(rospy.get_param("~lost_max_vx", 0.10))
        self.lost_max_wz = float(rospy.get_param("~lost_max_wz", 0.30))
        self.lost_decay = float(rospy.get_param("~lost_velocity_decay", 0.85))
        self.follow_distance = float(rospy.get_param("~dead_band_d", 1.2))
        self.follow_distance_slowdown = max(float(rospy.get_param("~dist_slowdown", 1.0)), 1e-3)
        self.follow_heading_tolerance = float(rospy.get_param("~dead_band_o", 0.2))
        self.follow_heading_slowdown = max(float(rospy.get_param("~slowdown_angle", 1.0472)), 1e-3)
        self.max_vx_follow = float(rospy.get_param("~max_vx_follow", 0.9))
        self.max_wz_follow = float(rospy.get_param("~max_wz_follow", 0.96))
        self.input_timeout = float(rospy.get_param("~selected_target_timeout", 0.7))
        self.rate_hz = max(float(rospy.get_param("~decision_rate", 25.0)), 1.0)
        self.selected = None
        self.received_at = rospy.Time(0)
        self.coasting_since = None
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/command", FollowCommand, queue_size=1)
        rospy.Subscriber("follow/selected_target", SelectedTarget, self.on_target, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.stop)

    def on_target(self, message):
        with self.lock:
            previous_state = self.selected.target.state if self.selected is not None else TrackedTarget.STATE_NONE
            if message.target.state == TrackedTarget.STATE_COASTING and previous_state != TrackedTarget.STATE_COASTING:
                self.coasting_since = time.monotonic()
            elif message.target.state != TrackedTarget.STATE_COASTING:
                self.coasting_since = None
            self.selected = message
            self.received_at = rospy.Time.now()

    def on_timer(self, _event):
        now_ros = rospy.Time.now()
        now = time.monotonic()
        with self.lock:
            selected = self.selected
            age = (now_ros - self.received_at).to_sec()
            coast_start = self.coasting_since
        command = FollowCommand()
        if selected is None or age > self.input_timeout:
            self.publisher.publish(command)
            return
        target = selected.target
        command.mode = selected.mode
        command.target_state = target.state
        command.has_target = target.valid
        if not target.valid or selected.mode not in (
                SelectedTarget.MODE_FOLLOW, SelectedTarget.MODE_APPROACH):
            self.publisher.publish(command)
            return

        x, y = target.pose.position.x, target.pose.position.y
        distance = math.hypot(x, y)
        heading = math.atan2(y, x)
        control_profile = (selected.mode, target.source)
        if control_profile == (SelectedTarget.MODE_FOLLOW, TrackedTarget.SOURCE_UWB):
            distance_error = distance - self.follow_distance
            if distance_error > 0.0:
                scale = min(distance_error / self.follow_distance_slowdown, 1.0)
                command.vx = self.max_vx_follow * scale
            if abs(heading) > self.follow_heading_tolerance:
                scale = min((abs(heading) - self.follow_heading_tolerance) /
                            self.follow_heading_slowdown, 1.0)
                command.wz = math.copysign(self.max_wz_follow * scale, heading)
        elif control_profile in (
                (SelectedTarget.MODE_FOLLOW, TrackedTarget.SOURCE_VISUAL_RANGE),
                (SelectedTarget.MODE_APPROACH, TrackedTarget.SOURCE_VISUAL_RANGE)):
            distance_error = distance - self.desired_distance
            if abs(distance_error) > self.distance_tolerance:
                command.vx = clamp(self.k_distance * distance_error, -self.max_vx, self.max_vx)
            if abs(heading) > self.heading_tolerance:
                command.wz = clamp(self.k_heading * heading, -self.max_wz, self.max_wz)
        else:
            command.has_target = False
        if target.state == TrackedTarget.STATE_COASTING:
            coast_time = max(0.0, now - (coast_start or now))
            factor = math.pow(clamp(self.lost_decay, 0.0, 1.0), coast_time * self.rate_hz)
            command.vx = clamp(command.vx * factor, -self.lost_max_vx, self.lost_max_vx)
            command.wz = clamp(command.wz * factor, -self.lost_max_wz, self.lost_max_wz)
        self.publisher.publish(command)

    def stop(self):
        self.timer.shutdown()
        self.publisher.publish(FollowCommand())


def main():
    rospy.init_node("follow_decision_node")
    FollowDecision()
    rospy.spin()


if __name__ == "__main__":
    main()
