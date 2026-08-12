#!/usr/bin/env python3
import math
import threading
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Bool
from go2_follow.msg import RangeState, TargetObservation


class TargetLocalization:
    def __init__(self):
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.target_frame = rospy.get_param("~target_frame", "follow_target")
        self.range_timeout = float(rospy.get_param("~range_timeout", 0.5))
        self.observation = None
        self.range_state = None
        self.range_stamp = rospy.Time(0)
        self.lock = threading.Lock()
        self.pose_pub = rospy.Publisher("follow/target_pose", PoseStamped, queue_size=1)
        self.valid_pub = rospy.Publisher("follow/target_valid", Bool, queue_size=1, latch=True)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber("follow/target_observation", TargetObservation, self.on_observation, queue_size=1)
        rospy.Subscriber("follow/range", RangeState, self.on_range, queue_size=1)

    def on_range(self, message):
        with self.lock:
            self.range_state = message
            self.range_stamp = rospy.Time.now()

    def on_observation(self, observation):
        now = rospy.Time.now()
        with self.lock:
            state = self.range_state
            range_valid = state is not None and state.available and (now - self.range_stamp).to_sec() <= self.range_timeout
        valid = observation.state != TargetObservation.TARGET_NONE and range_valid
        self.valid_pub.publish(Bool(valid))
        if not valid:
            return
        distance, bearing = float(state.range), float(observation.bearing)
        x, y = distance * math.cos(bearing), distance * math.sin(bearing)
        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = self.base_frame
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)
        transform = TransformStamped()
        transform.header = pose.header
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
