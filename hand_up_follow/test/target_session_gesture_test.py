#!/usr/bin/env python3
"""Black-box rostest for gesture-authorized target sessions."""

import copy
import threading
import time
import unittest

import rosnode
import rospy
import rostest

from hand_up_follow.msg import TargetSession, TrackedTarget
from hand_up_follow.srv import ReleaseTargetSession
from yolo_msgs.msg import Detection, DetectionArray, KeyPoint2D


class TargetSessionGestureHarness:
    FRAME_PERIOD = 0.02

    def __init__(self):
        self.lock = threading.RLock()
        self.sessions = []
        self.visual_targets = []
        self.last_tracking_stamp = rospy.Time(0)
        self.tracking_pub = rospy.Publisher(
            "/yolo/tracking", DetectionArray, queue_size=10)
        self.candidate_pub = rospy.Publisher(
            "/follow/visual_candidate", TrackedTarget, queue_size=10)
        rospy.Subscriber(
            "/follow/target_session", TargetSession, self.on_session,
            queue_size=200)
        rospy.Subscriber(
            "/follow/visual_target", TrackedTarget, self.on_visual_target,
            queue_size=200)

    def on_session(self, message):
        with self.lock:
            self.sessions.append((time.monotonic(), copy.deepcopy(message)))
            if len(self.sessions) > 5000:
                del self.sessions[:2500]

    def on_visual_target(self, message):
        with self.lock:
            self.visual_targets.append(
                (time.monotonic(), copy.deepcopy(message)))
            if len(self.visual_targets) > 5000:
                del self.visual_targets[:2500]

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

    def session_snapshot(self):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.sessions]

    def visual_snapshot(self):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.visual_targets]

    def latest_session(self):
        messages = self.session_snapshot()
        return messages[-1][1] if messages else None

    def session_matches(self, predicate, after=0.0):
        return [(received, message)
                for received, message in self.session_snapshot()
                if received >= after and predicate(message)]

    def target_matches(self, predicate, after=0.0):
        return [(received, message)
                for received, message in self.visual_snapshot()
                if received >= after and predicate(message)]

    def wait_for_session(self, predicate, timeout, label, after=0.0):
        self.wait_until(
            lambda: bool(self.session_matches(predicate, after)), timeout,
            "%s; recent sessions=%s" % (label, self.describe_sessions()))
        return self.session_matches(predicate, after)[-1]

    def wait_for_target(self, predicate, timeout, label, after=0.0):
        self.wait_until(
            lambda: bool(self.target_matches(predicate, after)), timeout,
            "%s; recent visual targets=%s" % (
                label, self.describe_visual_targets()))
        return self.target_matches(predicate, after)[-1]

    def describe_sessions(self):
        return [
            (message.manager_epoch, message.revision, message.session_id, message.state_name,
             message.active, message.tracker_id,
             message.candidate_tracker_id, message.gesture,
             message.gesture_frames, message.detail)
            for _, message in self.session_snapshot()[-12:]
        ]

    def describe_visual_targets(self):
        return [
            (message.track_id, message.state, message.valid,
             message.pose.position.x, message.pose.position.y)
            for _, message in self.visual_snapshot()[-12:]
        ]

    @staticmethod
    def make_keypoint(keypoint_id, x, y, score=0.95):
        point = KeyPoint2D()
        point.id = keypoint_id
        point.point.x = x
        point.point.y = y
        point.score = score
        return point

    @classmethod
    def make_detection(cls, tracker_id, gesture="none", center_x=320.0,
                       class_name="person", detection_score=0.96,
                       pose_mode="complete", low_keypoint=False,
                       width=160.0, height=320.0):
        """Build a 1-based COCO shoulder/elbow/wrist pose.

        Image y increases downwards.  Raised wrists are well above both the
        shoulder and elbow; lowered wrists are well below them.  Requiring the
        opposite arm to be observable is tested with pose_mode="left_only".
        """
        detection = Detection()
        detection.class_id = 0
        detection.class_name = class_name
        detection.score = detection_score
        detection.id = tracker_id
        detection.bbox.center.position.x = center_x
        detection.bbox.center.position.y = 250.0
        detection.bbox.size.x = width
        detection.bbox.size.y = height

        left_raised = gesture in ("left", "both")
        right_raised = gesture in ("right", "both")
        shoulder_y = 220.0
        left_elbow_y = 165.0 if left_raised else 275.0
        left_wrist_y = 90.0 if left_raised else 340.0
        right_elbow_y = 165.0 if right_raised else 275.0
        right_wrist_y = 90.0 if right_raised else 340.0

        points = [
            cls.make_keypoint(6, center_x - 35.0, shoulder_y),
            cls.make_keypoint(8, center_x - 50.0, left_elbow_y),
            cls.make_keypoint(
                10, center_x - 60.0, left_wrist_y,
                0.20 if low_keypoint else 0.95),
            cls.make_keypoint(7, center_x + 35.0, shoulder_y),
            cls.make_keypoint(9, center_x + 50.0, right_elbow_y),
            cls.make_keypoint(11, center_x + 60.0, right_wrist_y),
        ]
        if pose_mode == "none":
            points = []
        elif pose_mode == "left_only":
            points = points[:3]
        detection.keypoints.data = points
        return detection

    def make_candidate(self, session_id, valid=True, x=1.8, y=0.15,
                       source_stamp=None):
        target = TrackedTarget()
        target.header.stamp = (
            source_stamp if source_stamp is not None
            else self.last_tracking_stamp
            if self.last_tracking_stamp != rospy.Time(0) else rospy.Time.now())
        target.header.frame_id = "base_link"
        target.track_id = session_id
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.orientation.w = 1.0
        target.state = (TrackedTarget.STATE_TRACKED if valid
                        else TrackedTarget.STATE_NONE)
        target.source = TrackedTarget.SOURCE_VISUAL_RANGE
        target.valid = valid
        target.confidence = 0.93 if valid else 0.0
        target.position_variance = 0.04
        return target

    def publish_tracking_once(self, detections, stamp=None):
        message = DetectionArray()
        message.header.stamp = rospy.Time.now() if stamp is None else stamp
        message.header.frame_id = "camera_link"
        message.detections = detections
        self.tracking_pub.publish(message)
        self.last_tracking_stamp = message.header.stamp
        return message.header.stamp

    def publish_tracking_for(self, duration, detections, stamp_factory=None,
                             candidate_session=None,
                             candidate_x=1.8, candidate_y=0.15):
        started = time.monotonic()
        deadline = started + duration
        last_stamp = None
        while time.monotonic() < deadline and not rospy.is_shutdown():
            current = detections() if callable(detections) else detections
            stamp = stamp_factory() if stamp_factory is not None else None
            last_stamp = self.publish_tracking_once(current, stamp)
            if candidate_session is not None:
                self.candidate_pub.publish(
                    self.make_candidate(
                        candidate_session, valid=True,
                        x=candidate_x, y=candidate_y))
            rospy.sleep(self.FRAME_PERIOD)
        return started, last_stamp

    def publish_candidate_for(self, duration, session_id, valid=True,
                              x=1.8, y=0.15, source_stamp=None):
        started = time.monotonic()
        deadline = started + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.candidate_pub.publish(
                self.make_candidate(
                    session_id, valid=valid, x=x, y=y,
                    source_stamp=source_stamp))
            rospy.sleep(self.FRAME_PERIOD)
        return started

    def clear_tracking(self, duration=0.11):
        return self.publish_tracking_for(duration, [])

    def require_no_active_session(self, after, label):
        active = self.session_matches(lambda message: message.active, after)
        self.require(not active, "%s unexpectedly created a session: %s" % (
            label, self.describe_sessions()))

    def wait_for_idle(self, timeout=1.0, after=0.0):
        return self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_IDLE
                             and not message.active
                             and message.session_id == 0),
            timeout, "session manager did not return to IDLE", after)

    def lock_target(self, tracker_id, gesture="left"):
        started, _ = self.publish_tracking_for(
            0.24, [self.make_detection(tracker_id, gesture)])
        _, locked = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.active
                             and message.tracker_id == tracker_id
                             and message.session_id != 0),
            1.0, "gesture did not lock tracker %r" % tracker_id, started)
        return locked

    def authorize_locked_candidate(self, locked, label, x=1.8, y=0.15):
        """Publish a candidate only after its exact detection is authoritative.

        DetectionArray and TrackedTarget are separate ROS topics.  Publishing
        both back-to-back can legitimately deliver the candidate first; the
        manager must reject that unbound message.  Waiting for the exact
        detection_header ACK tests the production contract without relying on
        callback scheduling order.
        """
        session_id = int(locked.session_id)
        detection_started, source_stamp = self.publish_tracking_for(
            0.10, [self.make_detection(locked.tracker_id, "none")])
        self.wait_for_session(
            lambda message: (
                message.state == TargetSession.STATE_LOCKED
                and message.active
                and message.session_id == session_id
                and message.tracker_id == locked.tracker_id
                and message.detection_header.stamp == source_stamp),
            0.5, "%s detection was not acknowledged" % label,
            detection_started)
        candidate_started = self.publish_candidate_for(
            0.12, session_id, x=x, y=y, source_stamp=source_stamp)
        return self.wait_for_target(
            lambda target: (
                target.valid
                and target.track_id == session_id
                and target.state == TrackedTarget.STATE_TRACKED),
            0.5, "%s candidate was not authorized" % label,
            candidate_started)

    def exercise_invalid_inputs(self):
        cases = [
            ("empty ByteTrack id",
             [self.make_detection("", "left")], None),
            ("wrong class",
             [self.make_detection("dog-1", "left", class_name="dog")], None),
            ("low detection confidence",
             [self.make_detection(
                 "low-detection", "left", detection_score=0.10)], None),
            ("missing opposite arm",
             [self.make_detection(
                 "partial-pose", "left", pose_mode="left_only")], None),
            ("low-score raised wrist",
             [self.make_detection(
                 "weak-pose", "left", low_keypoint=True)], None),
            ("non-finite bounding box",
             [self.make_detection(
                 "nan-box", "left", center_x=float("nan"))], None),
            ("stale tracking header",
             [self.make_detection("stale", "left")],
             lambda: rospy.Time.now() - rospy.Duration(2.0)),
            ("future tracking header",
             [self.make_detection("future", "left")],
             lambda: rospy.Time.now() + rospy.Duration(2.0)),
        ]
        for label, detections, stamp_factory in cases:
            started, _ = self.publish_tracking_for(
                0.20, detections, stamp_factory=stamp_factory)
            self.require_no_active_session(started, label)
            self.clear_tracking()

        # A recently stamped but older-than-last message is not stale by age;
        # it must still be rejected as out of order.
        anchor = rospy.Time.now()
        self.publish_tracking_once(
            [self.make_detection("ordered", "none")], anchor)
        self.wait_for_session(
            lambda message: message.detection_header.stamp == anchor,
            0.5, "ordered anchor frame was not accepted")
        started, _ = self.publish_tracking_for(
            0.20, [self.make_detection("ordered", "left")],
            stamp_factory=lambda: anchor - rospy.Duration(0.01))
        self.require_no_active_session(started, "out-of-order tracking header")
        self.clear_tracking()

    def exercise_gesture_selection(self):
        # Both hands have no acquire meaning while idle.
        started, _ = self.publish_tracking_for(
            0.22, [self.make_detection("both-idle", "both")])
        self.require_no_active_session(started, "both hands while IDLE")
        self.clear_tracking()

        # Alternating valid hands must continually reset the debounce token.
        flip = {"left": True}

        def alternating():
            gesture = "left" if flip["left"] else "right"
            flip["left"] = not flip["left"]
            return [self.make_detection("alternating", gesture)]

        started, _ = self.publish_tracking_for(0.34, alternating)
        self.require_no_active_session(started, "alternating one-hand gesture")
        self.clear_tracking()

        # Two equally valid one-hand candidates are deliberately ambiguous.
        started, _ = self.publish_tracking_for(
            0.22,
            [self.make_detection("candidate-a", "left", center_x=230.0),
             self.make_detection("candidate-b", "right", center_x=430.0)])
        self.require_no_active_session(started, "two-person ambiguity")
        self.require(
            bool(self.session_matches(
                lambda message: (
                    message.gesture == TargetSession.GESTURE_AMBIGUOUS),
                started)),
            "two one-hand candidates were not reported as AMBIGUOUS")
        self.clear_tracking()

        # A short gesture may enter LOCK_PENDING, but cannot yet authorize a
        # target.  A subsequent sustained gesture completes the same contract.
        started, _ = self.publish_tracking_for(
            0.07, [self.make_detection("opaque-alpha/7", "left")])
        self.require_no_active_session(started, "sub-threshold one-hand gesture")
        self.require(
            bool(self.session_matches(
                lambda message: message.state == TargetSession.STATE_LOCK_PENDING,
                started)),
            "valid short gesture never entered LOCK_PENDING")
        return self.lock_target("opaque-alpha/7", "left")

    def exercise_locked_session(self, locked):
        session_id = int(locked.session_id)

        # Keep the source alive before anchoring the revision.  On a loaded
        # Jetson a subscriber callback can briefly trail the test publisher;
        # if that legitimately crosses the grace threshold, first observe the
        # recovery edge and then verify that steady repeated frames do not
        # mutate the lifecycle token.
        warmup_started, warmup_stamp = self.publish_tracking_for(
            0.12, [self.make_detection(locked.tracker_id, "left")])
        _, stable = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.session_id == session_id
                             and message.detection_header.stamp
                             == warmup_stamp),
            0.5, "locked session did not stabilize before heartbeat check",
            warmup_started)
        revision = int(stable.revision)

        # Heartbeats refresh timestamps without changing the lifecycle token.
        started, source_stamp = self.publish_tracking_for(
            0.16, [self.make_detection(locked.tracker_id, "left")])
        heartbeats = self.session_matches(
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.session_id == session_id), started)
        self.require(len(heartbeats) >= 4,
                     "LOCKED state did not publish a fixed-rate heartbeat")
        self.require(all(message.revision == revision
                         for _, message in heartbeats),
                     "repeated pose frames changed the lifecycle revision: "
                     "expected=%d observed=%s recent=%s" % (
                         revision,
                         [message.revision for _, message in heartbeats],
                         self.describe_sessions()))
        stamps = [message.header.stamp for _, message in heartbeats]
        self.require(max(stamps) > min(stamps)
                     and len(set((stamp.secs, stamp.nsecs)
                                 for stamp in stamps)) >= 3,
                     "session heartbeat did not refresh its publication stamp")
        self.require((rospy.Time.now() - max(stamps)).to_sec() < 0.20,
                     "session heartbeat publication stamp is stale")
        self.wait_for_session(
            lambda message: message.detection_header.stamp == source_stamp,
            0.5, "detection_header did not retain the last accepted source stamp",
            started)

        # The manager is a fail-closed gate for localized candidates.
        mismatch = (session_id % 4294967295) + 1
        if mismatch == session_id:
            mismatch = 1
        mismatch_started, mismatch_stamp = self.publish_tracking_for(
            0.10, [self.make_detection(locked.tracker_id, "none")])
        self.wait_for_session(
            lambda message: (
                message.state == TargetSession.STATE_LOCKED
                and message.session_id == session_id
                and message.detection_header.stamp == mismatch_stamp),
            0.5, "mismatch detection was not acknowledged", mismatch_started)
        mismatch_candidate_started = self.publish_candidate_for(
            0.10, mismatch, source_stamp=mismatch_stamp)
        rospy.sleep(0.05)
        self.require(
            not self.target_matches(
                lambda target: target.valid and target.track_id == mismatch,
                mismatch_candidate_started),
            "mismatched session candidate gained visual authority")

        _, authorized = self.authorize_locked_candidate(
            locked, "matching", x=1.75, y=-0.12)
        self.require(abs(authorized.pose.position.x - 1.75) < 1.0e-5
                     and abs(authorized.pose.position.y + 0.12) < 1.0e-5,
                     "authorized candidate geometry was not preserved")

        # A short target absence coasts but does not mint a new session.
        self.publish_tracking_for(
            0.08, [self.make_detection(locked.tracker_id, "none")])
        coast_started, _ = self.publish_tracking_for(0.32, [])
        self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_COASTING
                             and message.active
                             and message.session_id == session_id),
            0.5, "short target loss did not enter COASTING", coast_started)
        recover_started, _ = self.publish_tracking_for(
            0.12, [self.make_detection(locked.tracker_id, "none")])
        _, recovered = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.active
                             and message.session_id == session_id),
            0.5, "same tracker did not recover the existing session",
            recover_started)
        self.require(recovered.tracker_id == locked.tracker_id,
                     "coasting recovery changed tracker identity")

        # Losing pose alone disables gesture recognition, not authorization of
        # a still-present ByteTrack target.
        pose_started, _ = self.publish_tracking_for(
            0.14,
            [self.make_detection(
                locked.tracker_id, "none", pose_mode="none")])
        _, no_pose = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_LOCKED
                             and message.active
                             and message.session_id == session_id
                             and message.detection_present
                             and not message.pose_valid),
            0.5, "pose loss incorrectly dropped the locked detection",
            pose_started)
        self.require(no_pose.gesture == TargetSession.GESTURE_NONE,
                     "missing keypoints produced a gesture")

        # Bystanders cannot steal or release authority, even with a valid
        # two-hand pose sustained beyond the unlock debounce interval.
        bystander_started, _ = self.publish_tracking_for(
            0.22,
            [self.make_detection(locked.tracker_id, "none", center_x=320.0),
             self.make_detection("bystander", "both", center_x=500.0)])
        self.require(
            not self.session_matches(
                lambda message: (message.state == TargetSession.STATE_RELEASED
                                 or not message.active),
                bystander_started),
            "bystander gesture released the authoritative target")
        latest = self.latest_session()
        self.require(latest.active and latest.session_id == session_id
                     and latest.tracker_id == locked.tracker_id,
                     "bystander stole the authoritative session")
        return session_id

    def exercise_jump_and_relock(self, tracker_id, old_session_id):
        # ByteTrack ID reuse plus an impossible spatial discontinuity must not
        # silently transfer authorization to another physical person.
        jump_started, _ = self.publish_tracking_for(
            0.08,
            [self.make_detection(tracker_id, "none", center_x=1600.0)])
        _, released = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_RELEASED
                             and not message.active
                             and message.session_id == old_session_id),
            0.7, "abnormal same-ID bounding-box jump did not release",
            jump_started)
        self.require(released.detail,
                     "abnormal jump release did not include a diagnostic detail")
        self.wait_for_idle(after=jump_started)

        relocked = self.lock_target(tracker_id, "right")
        self.require(relocked.session_id != old_session_id,
                     "re-lock reused a prior target_session id")
        return relocked

    def exercise_gesture_unlock(self, locked):
        session_id = int(locked.session_id)
        self.authorize_locked_candidate(locked, "unlock setup")

        unlock_started, _ = self.publish_tracking_for(
            0.24,
            [self.make_detection(locked.tracker_id, "both")],
            candidate_session=session_id)
        released_at, released = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_RELEASED
                             and not message.active
                             and message.session_id == session_id),
            0.7, "locked person's two-hand gesture did not release",
            unlock_started)
        self.require(
            bool(self.session_matches(
                lambda message: (
                    message.state == TargetSession.STATE_UNLOCK_PENDING
                    and message.active
                    and message.session_id == session_id),
                unlock_started)),
            "two-hand gesture never entered UNLOCK_PENDING; "
            "release_detail=%r recent=%s" % (
                released.detail, self.describe_sessions()))
        self.require(
            bool(self.target_matches(
                lambda target: not target.valid,
                unlock_started)) and any(
                    received <= released_at + 0.05
                    for received, target in self.target_matches(
                        lambda target: not target.valid,
                        unlock_started)),
            "UNLOCK_PENDING did not revoke motion before release completed")
        self.wait_until(
            lambda: bool(self.target_matches(
                lambda target: not target.valid, released_at)),
            0.4, "unlock did not revoke visual_target")
        invalid_at, invalid = self.target_matches(
            lambda target: not target.valid, released_at)[0]
        self.require(invalid_at - released_at <= 0.15,
                     "visual_target revocation was not immediate")
        self.require(invalid.state == TrackedTarget.STATE_NONE,
                     "revoked visual_target retained a movable target state")
        self.wait_for_idle(after=unlock_started)

    def exercise_release_service(self):
        locked = self.lock_target("service-target", "left")
        rospy.wait_for_service("/follow/target/release", timeout=2.0)
        release = rospy.ServiceProxy(
            "/follow/target/release", ReleaseTargetSession)

        wrong_id = (int(locked.session_id) % 4294967295) + 1
        if wrong_id == locked.session_id:
            wrong_id = 1
        rejected = release(wrong_id, "stale client")
        self.require(not rejected.success,
                     "release accepted a stale/wrong session token")
        latest = self.latest_session()
        self.require(latest.active and latest.session_id == locked.session_id,
                     "wrong release token changed authority")

        released_at = time.monotonic()
        accepted = release(locked.session_id, "operator test")
        self.require(accepted.success,
                     "release rejected the exact active session token")
        _, terminal = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_RELEASED
                             and not message.active
                             and message.session_id == locked.session_id),
            0.5, "successful release did not publish RELEASED", released_at)
        self.require(terminal.revision == accepted.revision,
                     "service response and terminal state revisions disagree")

        repeated = release(locked.session_id, "operator retry")
        self.require(repeated.success and repeated.revision == accepted.revision,
                     "identical release retry was not idempotent")
        self.wait_for_idle(after=released_at)

    def exercise_hard_loss(self):
        locked = self.lock_target("hard-loss-target", "right")
        session_id = int(locked.session_id)
        self.authorize_locked_candidate(locked, "hard-loss setup")

        loss_started, _ = self.publish_tracking_for(0.75, [])
        self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_COASTING
                             and message.active
                             and message.session_id == session_id),
            0.5, "hard loss skipped COASTING", loss_started)
        released_at, _ = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_RELEASED
                             and not message.active
                             and message.session_id == session_id),
            0.5, "hard target loss did not release authority", loss_started)
        self.wait_for_target(
            lambda target: not target.valid,
            0.3, "hard loss did not revoke visual_target", released_at)
        self.wait_for_idle(after=loss_started)

    def exercise_restart(self):
        locked = self.lock_target("restart-target", "left")
        old_session_id = int(locked.session_id)
        old_manager_epoch = int(locked.manager_epoch)
        self.publish_candidate_for(0.08, old_session_id)

        successful, failed = rosnode.kill_nodes(
            ["/target_session_manager_node"])
        self.require("/target_session_manager_node" in successful and not failed,
                     "could not restart target_session_manager_node: %r" %
                     ((successful, failed),))
        killed_at = time.monotonic()
        _, initial = self.wait_for_session(
            lambda message: (message.state == TargetSession.STATE_IDLE
                             and not message.active
                             and message.session_id == 0
                             and message.manager_epoch != old_manager_epoch
                             and not message.tracker_id),
            3.0, "respawn restored stale target authority", killed_at)
        self.wait_until(
            lambda: (self.tracking_pub.get_num_connections() > 0
                     and self.candidate_pub.get_num_connections() > 0),
            3.0, "publishers did not reconnect to respawned manager")
        candidate_at = self.publish_candidate_for(0.12, old_session_id)
        self.wait_for_target(
            lambda target: not target.valid,
            0.5, "old session candidate survived manager restart", candidate_at)
        self.require_no_active_session(killed_at,
                                       "manager restart without a gesture")

    def run(self):
        self.wait_until(
            lambda: (self.tracking_pub.get_num_connections() > 0
                     and self.candidate_pub.get_num_connections() > 0),
            5.0, "target session manager did not subscribe to both inputs")
        self.wait_until(lambda: len(self.session_snapshot()) >= 5, 2.0,
                        "target session heartbeat did not start")

        initial = [message for _, message in self.session_snapshot()[-5:]]
        self.require(all(message.state == TargetSession.STATE_IDLE
                         and not message.active and message.session_id == 0
                         for message in initial),
                     "manager did not start fail-closed in IDLE")
        self.require(all(message.revision == initial[0].revision
                         for message in initial),
                     "IDLE heartbeat changed lifecycle revision")

        # A candidate is never self-authorizing.
        candidate_at = self.publish_candidate_for(0.12, 12345)
        self.wait_for_target(
            lambda target: not target.valid,
            0.5, "visual_candidate passed through before target lock",
            candidate_at)

        self.exercise_invalid_inputs()
        locked = self.exercise_gesture_selection()
        first_session_id = self.exercise_locked_session(locked)
        relocked = self.exercise_jump_and_relock(
            locked.tracker_id, first_session_id)
        self.exercise_gesture_unlock(relocked)
        self.exercise_release_service()
        self.exercise_hard_loss()
        self.exercise_restart()


class TargetSessionGestureTestCase(unittest.TestCase):
    def test_target_session_gesture(self):
        TargetSessionGestureHarness().run()
        rospy.loginfo("target-session gesture authority rostest passed")


if __name__ == "__main__":
    rospy.init_node("target_session_gesture_test")
    rostest.rosrun(
        "hand_up_follow", "target_session_gesture",
        TargetSessionGestureTestCase)
