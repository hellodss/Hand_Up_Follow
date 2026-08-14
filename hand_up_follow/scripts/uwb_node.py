#!/usr/bin/env python3
import rospy

from hand_up_follow.msg import UwbState


def main():
    rospy.init_node("uwb_node")
    rate_hz = float(rospy.get_param("~rate", 10.0))
    publisher = rospy.Publisher("uwb/state", UwbState, queue_size=1)
    rate = rospy.Rate(max(rate_hz, 0.1))
    rospy.loginfo("UWB placeholder started; available=false")
    while not rospy.is_shutdown():
        publisher.publish(UwbState(0.0, 0.0, 0, False))
        rate.sleep()


if __name__ == "__main__":
    main()
