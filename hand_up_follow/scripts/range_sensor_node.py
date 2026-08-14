#!/usr/bin/env python3
import rospy
from hand_up_follow.msg import RangeState


def main():
    rospy.init_node("range_sensor_node")
    rate_hz = max(float(rospy.get_param("~range_rate", 10.0)), 0.1)
    source = rospy.get_param("~range_source", "constant")
    distance = float(rospy.get_param("~constant_range", 1.2))
    variance = float(rospy.get_param("~range_variance", 0.25))
    base_frame = str(rospy.get_param("~base_frame", "base_link")).strip()
    if not base_frame:
        raise rospy.ROSInitException("base_frame must not be empty")
    publisher = rospy.Publisher("follow/range", RangeState, queue_size=1)
    rate = rospy.Rate(rate_hz)
    rospy.logwarn("Range source '%s' uses test value %.2f m; do not use for real motion", source, distance)
    while not rospy.is_shutdown():
        message = RangeState()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = base_frame
        message.range = distance
        message.variance = variance
        message.available = source == "constant"
        message.source = source
        publisher.publish(message)
        rate.sleep()


if __name__ == "__main__":
    main()
