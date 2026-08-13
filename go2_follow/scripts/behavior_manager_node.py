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
        if self.policy not in ("visual_range", "uwb_primary"):
            raise rospy.ROSInitException("unsupported behavior_policy: %s" % self.policy)
        self.desired_distance = float(rospy.get_param("~desired_distance", 1.2))
        self.distance_tolerance = float(rospy.get_param("~distance_tolerance", 0.15))
        self.heading_tolerance = float(rospy.get_param("~heading_tolerance", 0.10))
        self.target_timeout = float(rospy.get_param("~selected_target_timeout", 0.7))
        self.visual_acquire_time = float(rospy.get_param("~visual_acquire_time", 0.20))
        self.visual_release_timeout = float(rospy.get_param("~visual_release_timeout", 0.70))
        self.rate_hz = max(float(rospy.get_param("~behavior_rate", 25.0)), 1.0)
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.selected_frame = rospy.get_param("~selected_target_frame", "selected_target")
        self.visual_target = None
        self.visual_received_at = rospy.Time(0)
        self.visual_valid_since = rospy.Time(0)
        self.visual_last_valid_at = rospy.Time(0)
        self.owner_target = None
        self.owner_received_at = rospy.Time(0)
        self.using_visual = False
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/selected_target", SelectedTarget, queue_size=1)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber("follow/visual_target", TrackedTarget, self.on_visual_target, queue_size=1)
        rospy.Subscriber("follow/owner_target", TrackedTarget, self.on_owner_target, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("Behavior manager started with policy '%s'", self.policy)

    def on_visual_target(self, target):
        now = rospy.Time.now()
        with self.lock:
            was_valid = (self.visual_target is not None and self.visual_target.valid
                         and (now - self.visual_received_at).to_sec() <= self.target_timeout)
            self.visual_target = target
            self.visual_received_at = now
            if target.valid:
                self.visual_last_valid_at = now
                if not was_valid:
                    self.visual_valid_since = now
            else:
                self.visual_valid_since = rospy.Time(0)

    def on_owner_target(self, target):
        with self.lock:
            self.owner_target = target
            self.owner_received_at = rospy.Time.now()

    def is_fresh_valid(self, target, received_at, now):
        return target is not None and target.valid and (now - received_at).to_sec() <= self.target_timeout

    def choose_target(self, now):
        visual_valid = self.is_fresh_valid(self.visual_target, self.visual_received_at, now)
        owner_valid = self.is_fresh_valid(self.owner_target, self.owner_received_at, now)
        if self.policy == "visual_range":
            return (self.visual_target, SelectedTarget.MODE_FOLLOW) if visual_valid else (None, SelectedTarget.MODE_IDLE)

        if self.using_visual:
            release_age = (now - self.visual_last_valid_at).to_sec()
            if not visual_valid and release_age > self.visual_release_timeout:
                self.using_visual = False
        elif visual_valid and self.visual_valid_since != rospy.Time(0):
            if (now - self.visual_valid_since).to_sec() >= self.visual_acquire_time:
                self.using_visual = True

        if self.using_visual and visual_valid:
            return self.visual_target, SelectedTarget.MODE_APPROACH
        if owner_valid:
            return self.owner_target, SelectedTarget.MODE_FOLLOW
        return None, SelectedTarget.MODE_IDLE

    def on_timer(self, _event):
        now = rospy.Time.now()
        with self.lock:
            target, mode = self.choose_target(now)
        selected = SelectedTarget()
        selected.header.stamp = now
        selected.header.frame_id = self.base_frame
        selected.policy = self.policy
        selected.mode = mode
        if target is None:
            selected.target.header = selected.header
            selected.target.state = TrackedTarget.STATE_NONE
            selected.target.source = TrackedTarget.SOURCE_UNKNOWN
            selected.target.valid = False
            self.publisher.publish(selected)
            return

        selected.target = target
        x, y = target.pose.position.x, target.pose.position.y
        if mode == SelectedTarget.MODE_APPROACH:
            distance_error = math.hypot(x, y) - self.desired_distance
            heading = math.atan2(y, x)
            if abs(distance_error) <= self.distance_tolerance and abs(heading) <= self.heading_tolerance:
                selected.mode = SelectedTarget.MODE_HOLD
        self.publisher.publish(selected)
        self.publish_transform(target, now)

    def publish_transform(self, target, now):
        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = target.header.frame_id or self.base_frame
        transform.child_frame_id = self.selected_frame
        transform.transform.translation.x = target.pose.position.x
        transform.transform.translation.y = target.pose.position.y
        transform.transform.translation.z = target.pose.position.z
        transform.transform.rotation = target.pose.orientation
        self.broadcaster.sendTransform(transform)

    def shutdown(self):
        self.timer.shutdown()


def main():
    rospy.init_node("behavior_manager_node")
    BehaviorManager()
    rospy.spin()


if __name__ == "__main__":
    main()
