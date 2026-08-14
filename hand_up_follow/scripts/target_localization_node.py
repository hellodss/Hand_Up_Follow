#!/usr/bin/env python3
import math
import threading
import time
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from hand_up_follow.msg import RangeState, TargetObservation, TrackedTarget


class TargetLocalization:
    def __init__(self):
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.camera_frame = rospy.get_param("~camera_frame", "usb_cam")
        self.target_frame = rospy.get_param("~visual_target_frame", "visual_target")
        self.output_topic = rospy.get_param(
            "~output_topic", "follow/visual_target")
        self.range_timeout = float(rospy.get_param("~range_timeout", 0.5))
        self.observation_timeout = float(
            rospy.get_param("~target_hard_timeout", 0.7))
        self.max_sensor_skew = float(
            rospy.get_param("~range_observation_max_skew", 0.20))
        self.future_stamp_tolerance = float(
            rospy.get_param("~future_stamp_tolerance", 0.10))
        numeric_parameters = (
            self.range_timeout,
            self.observation_timeout,
            self.max_sensor_skew,
            self.future_stamp_tolerance,
        )
        if (not all(math.isfinite(value) for value in numeric_parameters)
                or self.range_timeout <= 0.0
                or self.observation_timeout <= 0.0
                or self.max_sensor_skew < 0.0
                or self.future_stamp_tolerance < 0.0):
            raise rospy.ROSInitException(
                "localization timeouts/skew must be finite and non-negative")
        self.observation = None
        self.range_state = None
        self.range_received_mono = None
        self.lock = threading.Lock()
        self.target_pub = rospy.Publisher(
            self.output_topic, TrackedTarget, queue_size=1)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber("follow/target_observation", TargetObservation, self.on_observation, queue_size=1)
        rospy.Subscriber("follow/range", RangeState, self.on_range, queue_size=1)

    def on_range(self, message):
        valid = (
            message.available
            and message.header.stamp != rospy.Time(0)
            and message.header.frame_id == self.base_frame
            and math.isfinite(float(message.range))
            and float(message.range) > 0.0
            and math.isfinite(float(message.variance))
            and float(message.variance) >= 0.0
        )
        with self.lock:
            self.range_state = message if valid else None
            self.range_received_mono = time.monotonic() if valid else None

    def on_observation(self, observation):
        now = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            state = self.range_state
            range_received_mono = self.range_received_mono
        observation_age = (
            (now - observation.header.stamp).to_sec()
            if observation.header.stamp != rospy.Time(0) else float("inf"))
        range_age = (
            (now - state.header.stamp).to_sec()
            if state is not None and state.header.stamp != rospy.Time(0)
            else float("inf"))
        range_valid = (
            state is not None
            and range_received_mono is not None
            and 0.0 <= now_mono - range_received_mono <= self.range_timeout
            and -self.future_stamp_tolerance <= range_age <= self.range_timeout
        )
        observation_valid = (
            observation.header.frame_id == self.camera_frame
            and -self.future_stamp_tolerance
            <= observation_age <= self.observation_timeout
            and math.isfinite(float(observation.bearing))
            and math.isfinite(float(observation.confidence))
            and 0.0 <= float(observation.confidence) <= 1.0
        )
        sensor_skew_valid = (
            range_valid and observation_valid
            and abs((observation.header.stamp - state.header.stamp).to_sec())
            <= self.max_sensor_skew
        )
        target = TrackedTarget()
        target.header.stamp = (
            min(observation.header.stamp, state.header.stamp)
            if sensor_skew_valid else observation.header.stamp)
        target.header.frame_id = self.base_frame
        target.track_id = observation.track_id
        target.state = observation.state
        target.source = TrackedTarget.SOURCE_VISUAL_RANGE
        target.valid = (
            observation.state != TargetObservation.TARGET_NONE
            and sensor_skew_valid)
        target.confidence = observation.confidence
        target.position_variance = float(state.variance) if range_valid else float("inf")
        target.pose.orientation.w = 1.0
        valid = target.valid
        if not valid:
            self.target_pub.publish(target)
            return
        distance, bearing = float(state.range), float(observation.bearing)
        x, y = distance * math.cos(bearing), distance * math.sin(bearing)
        target.pose.position.x, target.pose.position.y = x, y
        target.pose.orientation.w = 1.0
        self.target_pub.publish(target)
        transform = TransformStamped()
        transform.header = target.header
        transform.child_frame_id = self.target_frame
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(transform)


def main():
    rospy.init_node("target_localization_node")
    TargetLocalization()
    rospy.spin()


if __name__ == "__main__":
    main()
