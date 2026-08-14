#!/usr/bin/env python3
"""Production-node E2E test for gesture lock through cmd_vel."""

import copy
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from yolo_msgs.msg import Detection, DetectionArray, KeyPoint2D

from hand_up_follow.msg import (
    FollowCommand,
    RangeState,
    SelectedTarget,
    TargetObservation,
    TargetSession,
    TrackedTarget,
)


ZERO_EPSILON = 1.0e-6


class TargetLockPipelineHarness:
    FRAME_PERIOD = 0.02
    CAMERA_FRAME = "usb_cam"
    BASE_FRAME = "base_link"

    def __init__(self):
        self.lock = threading.RLock()
        self.history = {
            "session": [],
            "observation": [],
            "candidate": [],
            "visual": [],
            "selected": [],
            "command": [],
            "velocity": [],
            "armed": [],
        }
        self.last_fresh_stamp = rospy.Time(0)

        self.tracking_pub = rospy.Publisher(
            "/yolo/tracking", DetectionArray, queue_size=20)
        self.range_pub = rospy.Publisher(
            "/follow/range", RangeState, queue_size=20)

        rospy.Subscriber(
            "/follow/target_session", TargetSession,
            lambda message: self.record("session", message), queue_size=300)
        rospy.Subscriber(
            "/follow/target_observation", TargetObservation,
            lambda message: self.record("observation", message), queue_size=300)
        rospy.Subscriber(
            "/follow/visual_candidate", TrackedTarget,
            lambda message: self.record("candidate", message), queue_size=300)
        rospy.Subscriber(
            "/follow/visual_target", TrackedTarget,
            lambda message: self.record("visual", message), queue_size=300)
        rospy.Subscriber(
            "/follow/selected_target", SelectedTarget,
            lambda message: self.record("selected", message), queue_size=300)
        rospy.Subscriber(
            "/follow/command", FollowCommand,
            lambda message: self.record("command", message), queue_size=300)
        rospy.Subscriber(
            "/cmd_vel", Twist,
            lambda message: self.record("velocity", message), queue_size=300)
        rospy.Subscriber(
            "/follow/armed", Bool,
            lambda message: self.record("armed", message), queue_size=50)

    def record(self, topic, message):
        with self.lock:
            events = self.history[topic]
            events.append((time.monotonic(), copy.deepcopy(message)))
            if len(events) > 6000:
                del events[:3000]

    @staticmethod
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    @staticmethod
    def wait_until(predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.01)
        if not predicate():
            raise AssertionError(message)

    def snapshot(self, topic, after=0.0):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.history[topic]
                    if received >= after]

    def latest(self, topic):
        events = self.snapshot(topic)
        return events[-1][1] if events else None

    def matches(self, topic, predicate, after=0.0):
        return [(received, message)
                for received, message in self.snapshot(topic, after)
                if predicate(message)]

    def wait_event(self, topic, predicate, timeout, label, after=0.0):
        self.wait_until(
            lambda: bool(self.matches(topic, predicate, after)), timeout,
            "%s; recent=%s" % (label, self.describe(topic)))
        return self.matches(topic, predicate, after)[-1]

    def describe(self, topic):
        events = self.snapshot(topic)[-10:]
        if topic == "session":
            return [(m.revision, m.session_id, m.state_name, m.active,
                     m.tracker_id, m.detection_header.frame_id,
                     m.detection_header.stamp.to_sec(), m.detail)
                    for _, m in events]
        if topic == "observation":
            return [(m.track_id, m.state, m.header.frame_id,
                     m.header.stamp.to_sec(), m.confidence)
                    for _, m in events]
        if topic in ("candidate", "visual"):
            return [(m.track_id, m.state, m.valid, m.header.frame_id,
                     m.header.stamp.to_sec()) for _, m in events]
        if topic == "selected":
            return [(m.mode, m.target.track_id, m.target.state,
                     m.target.valid, m.target.header.stamp.to_sec())
                    for _, m in events]
        if topic == "command":
            return [(m.mode, m.has_target, m.target_state, m.vx, m.wz)
                    for _, m in events]
        if topic == "velocity":
            return [(m.linear.x, m.angular.z) for _, m in events]
        if topic == "armed":
            return [m.data for _, m in events]
        return events

    def fresh_stamp(self):
        stamp = rospy.Time.now()
        if stamp <= self.last_fresh_stamp:
            stamp = self.last_fresh_stamp + rospy.Duration(0, 1)
        self.last_fresh_stamp = stamp
        return stamp

    @staticmethod
    def keypoint(keypoint_id, x, y, score=0.95):
        message = KeyPoint2D()
        message.id = keypoint_id
        message.point.x = x
        message.point.y = y
        message.score = score
        return message

    @classmethod
    def detection(cls, tracker_id, gesture="none", center_x=420.0):
        detection = Detection()
        detection.class_id = 0
        detection.class_name = "person"
        detection.score = 0.96
        detection.id = tracker_id
        detection.bbox.center.position.x = center_x
        detection.bbox.center.position.y = 250.0
        detection.bbox.size.x = 160.0
        detection.bbox.size.y = 320.0

        left_up = gesture in ("left", "both")
        right_up = gesture in ("right", "both")
        shoulder_y = 220.0
        detection.keypoints.data = [
            cls.keypoint(6, center_x - 35.0, shoulder_y),
            cls.keypoint(8, center_x - 50.0,
                         165.0 if left_up else 275.0),
            cls.keypoint(10, center_x - 60.0,
                         90.0 if left_up else 340.0),
            cls.keypoint(7, center_x + 35.0, shoulder_y),
            cls.keypoint(9, center_x + 50.0,
                         165.0 if right_up else 275.0),
            cls.keypoint(11, center_x + 60.0,
                         90.0 if right_up else 340.0),
        ]
        return detection

    def publish_range(self, stamp, distance=2.0):
        message = RangeState()
        message.header.stamp = stamp
        message.header.frame_id = self.BASE_FRAME
        message.range = distance
        message.variance = 0.04
        message.available = True
        message.source = "rostest"
        self.range_pub.publish(message)

    def publish_detection(self, detections, stamp, frame_id=None):
        message = DetectionArray()
        message.header.stamp = stamp
        message.header.frame_id = (
            self.CAMERA_FRAME if frame_id is None else frame_id)
        message.detections = detections
        self.tracking_pub.publish(message)

    def publish_valid_once(self, detections):
        stamp = self.fresh_stamp()
        self.publish_range(stamp)
        rospy.sleep(0.002)
        self.publish_detection(detections, stamp)
        return stamp

    def publish_valid_for(self, duration, detections):
        started = time.monotonic()
        deadline = started + duration
        stamps = []
        while time.monotonic() < deadline and not rospy.is_shutdown():
            current = detections() if callable(detections) else detections
            stamps.append(self.publish_valid_once(current))
            rospy.sleep(self.FRAME_PERIOD)
        return started, stamps

    def publish_invalid_for(self, duration, detections, mode, anchor):
        started = time.monotonic()
        deadline = started + duration
        invalid_stamps = []
        while time.monotonic() < deadline and not rospy.is_shutdown():
            range_stamp = self.fresh_stamp()
            self.publish_range(range_stamp)
            if mode == "wrong_frame":
                detection_stamp = range_stamp
                frame_id = "wrong_camera"
            elif mode == "zero":
                detection_stamp = rospy.Time(0)
                frame_id = self.CAMERA_FRAME
            elif mode == "stale":
                detection_stamp = rospy.Time.now() - rospy.Duration(2.0)
                frame_id = self.CAMERA_FRAME
            elif mode == "future":
                detection_stamp = rospy.Time.now() + rospy.Duration(2.0)
                frame_id = self.CAMERA_FRAME
            elif mode == "rollback":
                detection_stamp = anchor - rospy.Duration(0, 1000000)
                frame_id = self.CAMERA_FRAME
            else:
                raise AssertionError("unknown invalid-frame mode: %s" % mode)
            invalid_stamps.append(detection_stamp)
            self.publish_detection(detections, detection_stamp, frame_id)
            rospy.sleep(self.FRAME_PERIOD)
        return started, invalid_stamps

    def wait_session_header(self, stamp, timeout=0.5):
        return self.wait_event(
            "session",
            lambda message: (message.detection_header.stamp == stamp
                             and message.detection_header.frame_id
                             == self.CAMERA_FRAME),
            timeout, "session did not retain accepted detection source stamp")

    def require_controller_zero(self, started, duration, label):
        deadline = max(time.monotonic(), started + duration)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.01)
        events = self.snapshot("velocity", started)
        self.require(len(events) >= 3,
                     "%s did not publish enough cmd_vel samples" % label)
        nonzero = [(received, message.linear.x, message.angular.z)
                   for received, message in events
                   if (abs(message.linear.x) > ZERO_EPSILON
                       or abs(message.angular.z) > ZERO_EPSILON)]
        self.require(not nonzero,
                     "%s published nonzero cmd_vel: %r" %
                     (label, nonzero[:3]))

    def wait_zero_velocity(self, after, timeout, label):
        return self.wait_event(
            "velocity",
            lambda message: (abs(message.linear.x) <= ZERO_EPSILON
                             and abs(message.angular.z) <= ZERO_EPSILON),
            timeout, label, after)

    def test_invalid_headers_before_lock(self, tracker_id, anchor):
        invalid_modes = (
            "wrong_frame", "zero", "stale", "future", "rollback")
        for mode in invalid_modes:
            started, _ = self.publish_invalid_for(
                0.17, [self.detection(tracker_id, "left")], mode, anchor)
            rospy.sleep(0.03)
            active = self.matches(
                "session", lambda message: message.active, started)
            self.require(not active,
                         "%s DetectionArray created a target lock: %s" %
                         (mode, self.describe("session")))
            latest = self.latest("session")
            self.require(latest is not None
                         and latest.detection_header.stamp == anchor
                         and latest.detection_header.frame_id
                         == self.CAMERA_FRAME,
                         "%s DetectionArray refreshed the session header" % mode)

    def test_invalid_headers_do_not_refresh(self, tracker_id, session_id,
                                            anchor):
        started_all = time.monotonic()
        invalid_stamp_keys = set()
        for mode in (
                "wrong_frame", "zero", "stale", "future", "rollback"):
            _, stamps = self.publish_invalid_for(
                0.07, [self.detection(tracker_id, "none")], mode, anchor)
            invalid_stamp_keys.update((stamp.secs, stamp.nsecs)
                                      for stamp in stamps)
            latest = self.latest("session")
            self.require(latest is not None
                         and latest.session_id == session_id
                         and latest.detection_header.stamp == anchor,
                         "%s DetectionArray refreshed locked authority" % mode)

        self.wait_event(
            "session",
            lambda message: (message.session_id == session_id
                             and message.state == TargetSession.STATE_COASTING),
            0.5, "invalid arrays refreshed the target last-seen watchdog",
            started_all)
        tracked_invalid = [
            message for _, message in self.snapshot("observation", started_all)
            if (message.state == TargetObservation.TARGET_TRACKED
                and (message.header.stamp.secs,
                     message.header.stamp.nsecs) in invalid_stamp_keys)
        ]
        self.require(not tracked_invalid,
                     "tracker accepted an invalid DetectionArray source stamp")

    def verify_exact_pipeline(self, tracker_id, session_id):
        marker_started = time.monotonic()
        marker = self.publish_valid_once(
            [self.detection(tracker_id, "none")])
        self.wait_session_header(marker)

        _, observation = self.wait_event(
            "observation",
            lambda message: (message.track_id == session_id
                             and message.state
                             == TargetObservation.TARGET_TRACKED
                             and message.header.stamp == marker
                             and message.header.frame_id == self.CAMERA_FRAME),
            0.5, "session id/source stamp did not reach TargetObservation",
            marker_started)
        self.require(observation.confidence > 0.9,
                     "TargetObservation lost detector confidence")

        for topic in ("candidate", "visual"):
            _, target = self.wait_event(
                topic,
                lambda message: (message.track_id == session_id
                                 and message.valid
                                 and message.state == TrackedTarget.STATE_TRACKED
                                 and message.header.stamp == marker
                                 and message.header.frame_id == self.BASE_FRAME),
                0.5, "session id/source stamp did not reach %s" % topic,
                marker_started)
            self.require(target.source == TrackedTarget.SOURCE_VISUAL_RANGE,
                         "%s changed visual target source" % topic)
            self.require(target.pose.position.x > 1.8
                         and target.pose.position.y < -0.1,
                         "%s did not preserve range+bearing geometry" % topic)

        _, selected = self.wait_event(
            "selected",
            lambda message: (message.mode == SelectedTarget.MODE_FOLLOW
                             and message.target.track_id == session_id
                             and message.target.valid
                             and message.target.header.stamp == marker),
            0.6, "session id/source stamp did not reach selected_target",
            marker_started)
        self.require(selected.target.source
                     == TrackedTarget.SOURCE_VISUAL_RANGE,
                     "selected_target changed target source")

        self.wait_event(
            "command",
            lambda message: (message.mode == FollowCommand.MODE_FOLLOW
                             and message.has_target
                             and message.target_state
                             == FollowCommand.TARGET_TRACKED
                             and (abs(message.vx) > 1.0e-3
                                  or abs(message.wz) > 1.0e-3)),
            0.6, "authorized selected_target did not produce a follow command",
            marker_started)
        return marker

    def verify_unlock_barrier(self, tracker_id, session_id):
        first_unlock_sent = time.monotonic()
        unlock_stamp = self.publish_valid_once(
            [self.detection(tracker_id, "both")])
        pending_at, pending = self.wait_event(
            "session",
            lambda message: (
                message.session_id == session_id
                and message.state == TargetSession.STATE_UNLOCK_PENDING
                and message.detection_header.stamp == unlock_stamp),
            0.5, "first two-hand frame did not enter UNLOCK_PENDING",
            first_unlock_sent)
        self.require(pending.active,
                     "UNLOCK_PENDING unexpectedly ended the lifecycle early")

        invalid_at, invalid = self.wait_event(
            "visual", lambda message: not message.valid,
            0.3, "UNLOCK_PENDING retained motion authority", pending_at)
        self.require(invalid.state == TrackedTarget.STATE_NONE,
                     "UNLOCK_PENDING output retained a target state")
        self.require(invalid_at - pending_at <= 0.12,
                     "UNLOCK_PENDING did not revoke visual_target immediately")

        command_at, _ = self.wait_event(
            "command",
            lambda message: not message.has_target,
            0.3, "UNLOCK_PENDING did not invalidate follow/command",
            invalid_at)
        zero_at, _ = self.wait_zero_velocity(
            command_at, 0.3, "UNLOCK_PENDING did not stop cmd_vel")
        self.require(zero_at - pending_at <= 0.25,
                     "UNLOCK_PENDING zero-velocity barrier was too late")
        self.require_controller_zero(
            zero_at, 0.12, "UNLOCK_PENDING zero-velocity window")

        release_started, _ = self.publish_valid_for(
            0.40, [self.detection(tracker_id, "both")])
        released_at, _ = self.wait_event(
            "session",
            lambda message: (message.session_id == session_id
                             and message.state == TargetSession.STATE_RELEASED
                             and not message.active),
            0.6, "sustained two-hand gesture did not release session",
            release_started)
        self.require_controller_zero(
            zero_at, max(0.12, released_at - zero_at),
            "unlock/release motion barrier")
        self.wait_event(
            "session",
            lambda message: (message.state == TargetSession.STATE_IDLE
                             and not message.active
                             and message.session_id == 0),
            0.6, "released session did not return to IDLE", released_at)

    def run(self):
        self.wait_until(
            lambda: (self.tracking_pub.get_num_connections() >= 2
                     and self.range_pub.get_num_connections() >= 1),
            5.0, "production perception nodes did not subscribe")
        self.wait_until(
            lambda: (self.latest("armed") is not None
                     and not self.latest("armed").data),
            3.0, "controller did not start disarmed")
        self.wait_event(
            "session",
            lambda message: (message.state == TargetSession.STATE_IDLE
                             and not message.active),
            2.0, "target session manager did not start IDLE")

        tracker_id = "epoch-7f3a:opaque/person-19"
        initial_started, initial_stamps = self.publish_valid_for(
            0.24, [self.detection(tracker_id, "none")])
        anchor = initial_stamps[-1]
        self.wait_session_header(anchor)
        self.require(not self.latest("session").active,
                     "neutral pose unexpectedly acquired a target")
        self.wait_event(
            "command", lambda message: not message.has_target,
            0.5, "neutral unowned detection reached follow/command",
            initial_started)
        self.require_controller_zero(
            initial_started, 0.20,
            "neutral target while controller is disarmed")

        self.test_invalid_headers_before_lock(tracker_id, anchor)

        # A valid fresh single-hand sequence is the only operation that opens
        # the target authority. Opaque ByteTrack IDs are never parsed.
        lock_started, _ = self.publish_valid_for(
            0.24, [self.detection(tracker_id, "left")])
        _, locked = self.wait_event(
            "session",
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.active
                             and message.session_id != 0
                             and message.tracker_id == tracker_id),
            0.8, "fresh one-hand gesture did not lock opaque tracker id",
            lock_started)
        session_id = int(locked.session_id)

        self.verify_exact_pipeline(tracker_id, session_id)
        self.require(not self.latest("armed").data,
                     "gesture lock implicitly armed the controller")
        disarmed_tracking, _ = self.publish_valid_for(
            0.20, [self.detection(tracker_id, "none")])
        self.require_controller_zero(
            disarmed_tracking, 0.18,
            "authorized target while controller remains disarmed")

        # Invalid headers cannot refresh either the session authority or the
        # tracker's source stamp. Their cumulative duration deliberately crosses
        # the session grace window, proving the last-seen watchdog was untouched.
        anchor = self.publish_valid_once(
            [self.detection(tracker_id, "none")])
        self.wait_session_header(anchor)
        self.test_invalid_headers_do_not_refresh(
            tracker_id, session_id, anchor)
        recover_started, _ = self.publish_valid_for(
            0.16, [self.detection(tracker_id, "none")])
        self.wait_event(
            "session",
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.session_id == session_id),
            0.5, "fresh source did not recover the same session",
            recover_started)
        self.verify_exact_pipeline(tracker_id, session_id)

        # Demonstrate that the downstream command can move only after explicit
        # controller arming; the gesture manager never calls this service.
        rospy.wait_for_service("/follow/set_armed", timeout=3.0)
        arm = rospy.ServiceProxy("/follow/set_armed", SetBool)
        self.require(arm(True).success, "controller arm request failed")
        armed_tracking, _ = self.publish_valid_for(
            0.36, [self.detection(tracker_id, "none")])
        self.wait_event(
            "velocity",
            lambda message: (abs(message.linear.x) > 1.0e-3
                             or abs(message.angular.z) > 1.0e-3),
            0.6, "armed authorized pipeline did not move", armed_tracking)

        self.verify_unlock_barrier(tracker_id, session_id)

        # The controller stays armed to make this a meaningful fail-closed
        # assertion: a newly visible bystander with no lock gesture cannot be
        # selected automatically and cannot restart motion.
        bystander_id = "epoch-other:bystander-3"
        bystander_started, _ = self.publish_valid_for(
            0.32, [self.detection(bystander_id, "none", center_x=250.0)])
        self.require(
            not self.matches("session", lambda message: message.active,
                             bystander_started),
            "bystander was automatically authorized after target release")
        self.wait_event(
            "visual", lambda message: not message.valid,
            0.4, "bystander produced an authorized visual_target",
            bystander_started)
        self.wait_event(
            "selected",
            lambda message: (message.mode == SelectedTarget.MODE_IDLE
                             and not message.target.valid),
            0.4, "bystander reached selected_target", bystander_started)
        self.wait_event(
            "command", lambda message: not message.has_target,
            0.4, "bystander reached follow/command", bystander_started)
        self.require_controller_zero(
            bystander_started, 0.30,
            "armed controller after unowned bystander appears")

        self.require(arm(False).success, "controller cleanup disarm failed")


class TargetLockPipelineTestCase(unittest.TestCase):
    def test_target_lock_pipeline(self):
        TargetLockPipelineHarness().run()
        rospy.loginfo("target-lock production pipeline rostest passed")


if __name__ == "__main__":
    rospy.init_node("target_lock_pipeline_test")
    rostest.rosrun(
        "hand_up_follow", "target_lock_pipeline", TargetLockPipelineTestCase)
