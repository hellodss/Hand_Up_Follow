#!/usr/bin/env python3
"""Publish deterministic synthetic inputs for the isolated Stage-3B demo.

This node owns no target or motion authority.  It deliberately publishes no
``RangeState``, ``PlannerGoal``, ``PlannerCommand`` or ``Twist``: the demo
launch routes its observation through the existing core range/localization/
behavior/goal-manager chain before SCAN sees a goal.
"""

import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

from hand_up_follow.msg import TargetObservation


MAX_RATE_HZ = 100.0
MAX_POINT_SAMPLES = 10000


def finite(*values):
    return all(math.isfinite(float(value)) for value in values)


def sample_axis(center, half_extent, count):
    if count == 1:
        return [center]
    return [
        center - half_extent + 2.0 * half_extent * index / (count - 1)
        for index in range(count)
    ]


class ScanShadowDemoInputs:
    def __init__(self):
        self.publish_rate = float(rospy.get_param("~publish_rate", 20.0))
        self.planning_frame = str(
            rospy.get_param("~planning_frame", "odom")).strip()
        self.base_frame = str(
            rospy.get_param("~base_frame", "base_link")).strip()
        self.sensor_frame = str(
            rospy.get_param("~sensor_frame", "lidar")).strip()
        self.camera_frame = str(
            rospy.get_param("~camera_frame", "usb_cam")).strip()

        self.base_z = float(rospy.get_param("~base_z", 0.40))
        self.sensor_offset_x = float(
            rospy.get_param("~sensor_offset_x", 0.0))
        self.sensor_offset_y = float(
            rospy.get_param("~sensor_offset_y", 0.0))
        self.sensor_offset_z = float(
            rospy.get_param("~sensor_offset_z", 0.0))

        self.target_bearing = float(
            rospy.get_param("~target_bearing", 0.0))
        self.target_confidence = float(
            rospy.get_param("~target_confidence", 1.0))
        self.target_track_id = int(
            rospy.get_param("~target_track_id", 1))
        self.target_center_x = float(
            rospy.get_param("~target_center_x", 320.0))
        self.target_box_height = float(
            rospy.get_param("~target_box_height", 240.0))

        obstacle_center_x = float(
            rospy.get_param("~obstacle_center_x", 1.0))
        obstacle_center_y = float(
            rospy.get_param("~obstacle_center_y", 0.20))
        obstacle_center_z = float(
            rospy.get_param("~obstacle_center_z", 0.0))
        obstacle_half_x = float(
            rospy.get_param("~obstacle_half_extent_x", 0.06))
        obstacle_half_y = float(
            rospy.get_param("~obstacle_half_extent_y", 0.10))
        obstacle_half_z = float(
            rospy.get_param("~obstacle_half_extent_z", 0.20))
        obstacle_samples_x = int(
            rospy.get_param("~obstacle_samples_x", 3))
        obstacle_samples_y = int(
            rospy.get_param("~obstacle_samples_y", 5))
        obstacle_samples_z = int(
            rospy.get_param("~obstacle_samples_z", 5))

        self.odom_topic = str(rospy.get_param(
            "~odom_topic", "/follow/scan/demo/odom")).strip()
        self.sensor_pose_topic = str(rospy.get_param(
            "~sensor_pose_topic",
            "/follow/scan/demo/sensor_pose")).strip()
        self.cloud_topic = str(rospy.get_param(
            "~cloud_topic", "/follow/scan/demo/cloud")).strip()
        self.observation_topic = str(rospy.get_param(
            "~target_observation_topic",
            "/follow/scan/demo/target_observation")).strip()

        self._validate(
            obstacle_center_x, obstacle_center_y, obstacle_center_z,
            obstacle_half_x, obstacle_half_y, obstacle_half_z,
            obstacle_samples_x, obstacle_samples_y, obstacle_samples_z)
        self.obstacle_points = [
            (x_value, y_value, z_value)
            for x_value in sample_axis(
                obstacle_center_x, obstacle_half_x, obstacle_samples_x)
            for y_value in sample_axis(
                obstacle_center_y, obstacle_half_y, obstacle_samples_y)
            for z_value in sample_axis(
                obstacle_center_z, obstacle_half_z, obstacle_samples_z)
        ]

        self.odom_publisher = rospy.Publisher(
            self.odom_topic, Odometry, queue_size=10)
        self.sensor_pose_publisher = rospy.Publisher(
            self.sensor_pose_topic, Odometry, queue_size=10)
        self.cloud_publisher = rospy.Publisher(
            self.cloud_topic, PointCloud2, queue_size=10)
        self.observation_publisher = rospy.Publisher(
            self.observation_topic, TargetObservation, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        rospy.logwarn(
            "Stage-3B synthetic demo inputs only: obstacle=(%.2f, %.2f, "
            "%.2f) in %s, bearing=%.3f rad; no range, goal or velocity is "
            "published by this node",
            obstacle_center_x, obstacle_center_y, obstacle_center_z,
            self.sensor_frame, self.target_bearing)

    def _validate(self, center_x, center_y, center_z, half_x, half_y,
                  half_z, samples_x, samples_y, samples_z):
        if not 2.0 <= self.publish_rate <= MAX_RATE_HZ:
            raise rospy.ROSInitException(
                "publish_rate must be in [2, %.0f] Hz" % MAX_RATE_HZ)
        if self.planning_frame != "odom":
            raise rospy.ROSInitException(
                "Stage-3B demo planning_frame must be odom")
        frames = (
            self.planning_frame, self.base_frame,
            self.sensor_frame, self.camera_frame)
        if any(not frame for frame in frames):
            raise rospy.ROSInitException("demo frame names must not be empty")
        if len({self.planning_frame, self.base_frame, self.sensor_frame}) != 3:
            raise rospy.ROSInitException(
                "planning, base and sensor frames must be distinct")
        if any(not topic for topic in (
                self.odom_topic, self.sensor_pose_topic,
                self.cloud_topic, self.observation_topic)):
            raise rospy.ROSInitException("demo topic names must not be empty")
        numeric = (
            self.base_z,
            self.sensor_offset_x, self.sensor_offset_y, self.sensor_offset_z,
            self.target_bearing, self.target_confidence,
            self.target_center_x, self.target_box_height,
            center_x, center_y, center_z, half_x, half_y, half_z)
        if not finite(*numeric):
            raise rospy.ROSInitException("demo numeric parameters must be finite")
        if abs(self.target_bearing) > math.pi:
            raise rospy.ROSInitException("target_bearing must be within pi")
        if not 0.0 <= self.target_confidence <= 1.0:
            raise rospy.ROSInitException(
                "target_confidence must be in [0, 1]")
        if self.target_track_id <= 0:
            raise rospy.ROSInitException("target_track_id must be positive")
        if self.target_box_height <= 0.0:
            raise rospy.ROSInitException("target_box_height must be positive")
        if center_x <= 0.0 or center_y <= 0.0:
            raise rospy.ROSInitException(
                "demo obstacle must remain left-front (+x, +y)")
        if any(value <= 0.0 or value > 1.0
               for value in (half_x, half_y, half_z)):
            raise rospy.ROSInitException(
                "obstacle half extents must be in (0, 1] metres")
        counts = (samples_x, samples_y, samples_z)
        if any(count < 1 or count > 100 for count in counts):
            raise rospy.ROSInitException(
                "obstacle sample counts must be in [1, 100]")
        if samples_x * samples_y * samples_z > MAX_POINT_SAMPLES:
            raise rospy.ROSInitException("obstacle point count is too large")

    @staticmethod
    def _identity_transform(stamp, parent, child, x, y, z):
        message = TransformStamped()
        message.header.stamp = stamp
        message.header.frame_id = parent
        message.child_frame_id = child
        message.transform.translation.x = x
        message.transform.translation.y = y
        message.transform.translation.z = z
        message.transform.rotation.w = 1.0
        return message

    @staticmethod
    def _odom(stamp, parent, child, x, y, z):
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = parent
        message.child_frame_id = child
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.position.z = z
        message.pose.pose.orientation.w = 1.0
        return message

    def publish_once(self):
        stamp = rospy.Time.now()
        base_transform = self._identity_transform(
            stamp, self.planning_frame, self.base_frame,
            0.0, 0.0, self.base_z)
        sensor_transform = self._identity_transform(
            stamp, self.base_frame, self.sensor_frame,
            self.sensor_offset_x,
            self.sensor_offset_y,
            self.sensor_offset_z)

        odom = self._odom(
            stamp, self.planning_frame, self.base_frame,
            0.0, 0.0, self.base_z)
        sensor_pose = self._odom(
            stamp, self.planning_frame, self.sensor_frame,
            self.sensor_offset_x,
            self.sensor_offset_y,
            self.base_z + self.sensor_offset_z)

        cloud_header = Header(stamp=stamp, frame_id=self.sensor_frame)
        cloud = point_cloud2.create_cloud_xyz32(
            cloud_header, self.obstacle_points)

        observation = TargetObservation()
        observation.header.stamp = stamp
        observation.header.frame_id = self.camera_frame
        observation.track_id = self.target_track_id
        observation.state = TargetObservation.TARGET_TRACKED
        observation.bearing = self.target_bearing
        observation.confidence = self.target_confidence
        observation.center_x = self.target_center_x
        observation.box_height = self.target_box_height

        # Publish the exact-stamp TF first.  The downstream goal manager then
        # verifies its odometry against this same timestamp before issuing a
        # PlannerGoal.
        self.tf_broadcaster.sendTransform(
            [base_transform, sensor_transform])
        self.odom_publisher.publish(odom)
        self.sensor_pose_publisher.publish(sensor_pose)
        self.cloud_publisher.publish(cloud)
        self.observation_publisher.publish(observation)

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            self.publish_once()
            rate.sleep()


def main():
    rospy.init_node("scan_shadow_demo_inputs_node")
    ScanShadowDemoInputs().run()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
