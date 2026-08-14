#!/usr/bin/env python3
import math
import threading

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped

from hand_up_follow.msg import TrackedTarget, UwbState


class UwbTargetAdapter:
    def __init__(self):
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.owner_frame = rospy.get_param("~owner_target_frame", "owner_target")
        self.timeout = float(rospy.get_param("~uwb_timeout", 0.5))
        self.rate_hz = max(float(rospy.get_param("~uwb_adapter_rate", 20.0)), 1.0)
        self.orientation_sign = float(rospy.get_param("~uwb_orientation_sign", 1.0))
        self.position_variance = float(rospy.get_param("~uwb_position_variance", 0.25))
        self.state = None
        self.received_at = rospy.Time(0)
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/owner_target", TrackedTarget, queue_size=1)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber("uwb/state", UwbState, self.on_uwb, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("UWB target adapter started; orientation_sign=%.1f", self.orientation_sign)

    def on_uwb(self, state):
        with self.lock:
            self.state = state
            self.received_at = rospy.Time.now()

    def on_timer(self, _event):
        now = rospy.Time.now()
        with self.lock:
            state = self.state
            age = (now - self.received_at).to_sec()
        target = TrackedTarget()
        target.header.stamp = now
        target.header.frame_id = self.base_frame
        target.track_id = 1
        target.source = TrackedTarget.SOURCE_UWB
        target.position_variance = self.position_variance
        target.valid = state is not None and state.available and age <= self.timeout
        target.state = TrackedTarget.STATE_TRACKED if target.valid else TrackedTarget.STATE_NONE
        if not target.valid:
            self.publisher.publish(target)
            return

        distance = max(0.0, float(state.distance_est))
        bearing = self.orientation_sign * float(state.orientation_est)
        target.pose.position.x = distance * math.cos(bearing)
        target.pose.position.y = distance * math.sin(bearing)
        target.pose.orientation.w = 1.0
        target.confidence = 1.0
        self.publisher.publish(target)

        transform = TransformStamped()
        transform.header = target.header
        transform.child_frame_id = self.owner_frame
        transform.transform.translation.x = target.pose.position.x
        transform.transform.translation.y = target.pose.position.y
        transform.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(transform)

    def shutdown(self):
        self.timer.shutdown()


def main():
    rospy.init_node("uwb_target_adapter_node")
    UwbTargetAdapter()
    rospy.spin()


if __name__ == "__main__":
    main()
