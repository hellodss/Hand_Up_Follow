#!/usr/bin/env python3
import math
import threading

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped

from go2_follow.msg import SelectedTarget, TrackedTarget


class BehaviorManager:
    def __init__(self):
        self.policy = rospy.get_param("~behavior_policy", "visual_range")
        if self.policy != "visual_range":
            raise rospy.ROSInitException("unsupported behavior_policy: %s" % self.policy)
        self.desired_distance = float(rospy.get_param("~desired_distance", 1.2))
        self.distance_tolerance = float(rospy.get_param("~distance_tolerance", 0.15))
        self.heading_tolerance = float(rospy.get_param("~heading_tolerance", 0.10))
        self.target_timeout = float(rospy.get_param("~selected_target_timeout", 0.7))
        self.rate_hz = max(float(rospy.get_param("~behavior_rate", 25.0)), 1.0)
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.selected_frame = rospy.get_param("~selected_target_frame", "selected_target")
        self.target = None
        self.received_at = rospy.Time(0)
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/selected_target", SelectedTarget, queue_size=1)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber("follow/visual_target", TrackedTarget, self.on_visual_target, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.loginfo("Behavior manager started with policy '%s'", self.policy)

    def on_visual_target(self, target):
        with self.lock:
            self.target = target
            self.received_at = rospy.Time.now()

    def on_timer(self, _event):
        now = rospy.Time.now()
        with self.lock:
            target = self.target
            age = (now - self.received_at).to_sec()
        selected = SelectedTarget()
        selected.header.stamp = now
        selected.header.frame_id = self.base_frame
        selected.policy = self.policy
        selected.mode = SelectedTarget.MODE_FOLLOW
        if target is None or age > self.target_timeout or not target.valid:
            selected.target.header = selected.header
            selected.target.state = TrackedTarget.STATE_NONE
            selected.target.source = TrackedTarget.SOURCE_VISUAL_RANGE
            selected.target.valid = False
            self.publisher.publish(selected)
            return

        selected.target = target
        x, y = target.pose.position.x, target.pose.position.y
        distance_error = math.hypot(x, y) - self.desired_distance
        heading = math.atan2(y, x)
        if abs(distance_error) <= self.distance_tolerance and abs(heading) <= self.heading_tolerance:
            selected.mode = SelectedTarget.MODE_HOLD
        else:
            selected.mode = SelectedTarget.MODE_APPROACH
        self.publisher.publish(selected)

        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = target.header.frame_id or self.base_frame
        transform.child_frame_id = self.selected_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = target.pose.position.z
        transform.transform.rotation = target.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rospy.init_node("behavior_manager_node")
    BehaviorManager()
    rospy.spin()


if __name__ == "__main__":
    main()
