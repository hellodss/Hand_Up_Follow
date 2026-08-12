#!/usr/bin/env python3
import math
import threading
import time
import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from go2_follow.msg import FollowCommand, TargetObservation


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
        self.hold_seconds = float(rospy.get_param("~hold_seconds", 3.0))
        self.cooldown_seconds = float(rospy.get_param("~cooldown_seconds", 30.0))
        self.rate_hz = max(float(rospy.get_param("~decision_rate", 25.0)), 1.0)
        self.mode = FollowCommand.MODE_FOLLOW
        self.target_state = TargetObservation.TARGET_NONE
        self.pose = None
        self.valid = False
        self.hold_until = 0.0
        self.cooldown_until = 0.0
        self.coasting_since = None
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/command", FollowCommand, queue_size=1)
        rospy.Subscriber("follow/target_pose", PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber("follow/target_valid", Bool, self.on_valid, queue_size=1)
        rospy.Subscriber("follow/target_observation", TargetObservation, self.on_observation, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.stop)

    def on_pose(self, message):
        with self.lock:
            self.pose = message

    def on_valid(self, message):
        with self.lock:
            self.valid = message.data

    def on_observation(self, message):
        with self.lock:
            if message.state == TargetObservation.TARGET_COASTING and self.target_state != TargetObservation.TARGET_COASTING:
                self.coasting_since = time.monotonic()
            elif message.state != TargetObservation.TARGET_COASTING:
                self.coasting_since = None
            self.target_state = message.state

    def on_timer(self, _event):
        now = time.monotonic()
        with self.lock:
            command = FollowCommand()
            command.target_state = self.target_state
            usable = self.valid and self.pose is not None and self.target_state != TargetObservation.TARGET_NONE
            if self.mode == FollowCommand.MODE_HOLD:
                if now >= self.hold_until:
                    self.mode = FollowCommand.MODE_FOLLOW
                    self.cooldown_until = now + self.cooldown_seconds
                command.mode = self.mode
                command.has_target = usable
                self.publisher.publish(command)
                return
            if not usable or now < self.cooldown_until:
                self.mode = FollowCommand.MODE_FOLLOW
                command.mode = self.mode
                command.has_target = False
                self.publisher.publish(command)
                return
            x, y = self.pose.pose.position.x, self.pose.pose.position.y
            distance = math.hypot(x, y)
            heading = math.atan2(y, x)
            distance_error = distance - self.desired_distance
            self.mode = FollowCommand.MODE_APPROACH
            if abs(distance_error) <= self.distance_tolerance and abs(heading) <= self.heading_tolerance:
                self.mode = FollowCommand.MODE_HOLD
                self.hold_until = now + self.hold_seconds
            else:
                command.vx = clamp(self.k_distance * distance_error, -self.max_vx, self.max_vx)
                command.wz = clamp(self.k_heading * heading, -self.max_wz, self.max_wz)
                if self.target_state == TargetObservation.TARGET_COASTING:
                    coast_time = max(0.0, now - (self.coasting_since or now))
                    factor = math.pow(clamp(self.lost_decay, 0.0, 1.0), coast_time * self.rate_hz)
                    command.vx = clamp(command.vx * factor, -self.lost_max_vx, self.lost_max_vx)
                    command.wz = clamp(command.wz * factor, -self.lost_max_wz, self.lost_max_wz)
            command.mode = self.mode
            command.has_target = True
        self.publisher.publish(command)

    def stop(self):
        self.publisher.publish(FollowCommand())


def main():
    rospy.init_node("follow_decision_node")
    FollowDecision()
    rospy.spin()


if __name__ == "__main__":
    main()
