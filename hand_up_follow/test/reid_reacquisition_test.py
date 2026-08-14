#!/usr/bin/env python3
"""Black-box ReID reacquisition and stop-barrier regression test."""

import copy
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Header
from std_srvs.srv import SetBool
from yolo_msgs.msg import Detection, DetectionArray, KeyPoint2D

from hand_up_follow.msg import (
    FollowCommand,
    RangeState,
    ReidCandidate,
    ReidResult,
    SelectedTarget,
    TargetObservation,
    TargetSession,
    TrackedTarget,
)


ZERO_EPSILON = 1.0e-6


class ReidReacquisitionHarness:
    CAMERA_FRAME = "usb_cam"
    BASE_FRAME = "base_link"
    FRAME_PERIOD = 0.025

    def __init__(self):
        self.lock = threading.RLock()
        self.history = {name: [] for name in (
            "session", "observation", "candidate", "visual", "selected",
            "command", "velocity", "armed", "uwb_selected")}
        self.last_stamp = rospy.Time(0)
        self.frame_sequence = 0

        self.tracking_pub = rospy.Publisher(
            "/yolo/tracking", DetectionArray, queue_size=30)
        self.image_pub = rospy.Publisher(
            "/usb_cam/image_raw", Image, queue_size=5)
        self.range_pub = rospy.Publisher(
            "/follow/range", RangeState, queue_size=30)
        self.reid_pub = rospy.Publisher(
            "/follow/reid_result", ReidResult, queue_size=30)
        self.candidate_pub = rospy.Publisher(
            "/follow/visual_candidate", TrackedTarget, queue_size=10)
        self.owner_pub = rospy.Publisher(
            "/reid_uwb_gate/follow/owner_target",
            TrackedTarget, queue_size=10)
        self.gate_session_pub = rospy.Publisher(
            "/reid_uwb_gate/session_input", TargetSession, queue_size=10)

        rospy.Subscriber(
            "/follow/target_session", TargetSession,
            lambda message: self.record("session", message), queue_size=1000)
        rospy.Subscriber(
            "/follow/target_observation", TargetObservation,
            lambda message: self.record("observation", message),
            queue_size=1000)
        rospy.Subscriber(
            "/follow/visual_candidate", TrackedTarget,
            lambda message: self.record("candidate", message), queue_size=1000)
        rospy.Subscriber(
            "/follow/visual_target", TrackedTarget,
            lambda message: self.record("visual", message), queue_size=1000)
        rospy.Subscriber(
            "/follow/selected_target", SelectedTarget,
            lambda message: self.record("selected", message), queue_size=1000)
        rospy.Subscriber(
            "/follow/command", FollowCommand,
            lambda message: self.record("command", message), queue_size=1000)
        rospy.Subscriber(
            "/follow/test_cmd_vel", Twist,
            lambda message: self.record("velocity", message), queue_size=1000)
        rospy.Subscriber(
            "/follow/armed", Bool,
            lambda message: self.record("armed", message), queue_size=100)
        rospy.Subscriber(
            "/reid_uwb_gate/follow/selected_target", SelectedTarget,
            lambda message: self.record("uwb_selected", message),
            queue_size=1000)

    def record(self, name, message):
        with self.lock:
            events = self.history[name]
            events.append((time.monotonic(), copy.deepcopy(message)))
            if len(events) > 8000:
                del events[:4000]

    def snapshot(self, name, after=0.0):
        with self.lock:
            return [(received, copy.deepcopy(message))
                    for received, message in self.history[name]
                    if received >= after]

    def latest(self, name):
        # This test records high-rate heartbeats for nearly a minute.  Copying
        # the entire history just to read its tail eventually adds hundreds of
        # milliseconds and can itself violate the protocol timing being
        # tested.
        with self.lock:
            events = self.history[name]
            return copy.deepcopy(events[-1][1]) if events else None

    def matching(self, name, predicate, after=0.0):
        # Filter first and deep-copy only matches.  Predicates are read-only,
        # and the RLock keeps the underlying ROS callback history stable.
        with self.lock:
            return [
                (received, copy.deepcopy(message))
                for received, message in self.history[name]
                if received >= after and predicate(message)
            ]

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
            rospy.sleep(0.008)
        if not predicate():
            raise AssertionError(message)

    def wait_event(self, name, predicate, timeout, label, after=0.0):
        self.wait_until(
            lambda: bool(self.matching(name, predicate, after)), timeout,
            "%s; recent=%s" % (label, self.describe(name)))
        return self.matching(name, predicate, after)[-1]

    def describe(self, name):
        events = self.snapshot(name)[-12:]
        if name == "session":
            return [(m.revision, m.session_id, m.state_name, m.tracker_id,
                     m.reid_epoch, m.reid_gallery_revision,
                     m.reid_candidate_tracker_id, m.reid_candidate_frames,
                     m.detail) for _, m in events]
        if name == "observation":
            return [(m.track_id, m.state, m.header.frame_id,
                     m.header.stamp.to_sec()) for _, m in events]
        if name in ("candidate", "visual"):
            return [(m.track_id, m.valid, m.state,
                     m.header.stamp.to_sec()) for _, m in events]
        if name in ("selected", "uwb_selected"):
            return [(m.mode, m.target.track_id, m.target.valid,
                     m.target.source) for _, m in events]
        if name == "command":
            return [(m.mode, m.has_target, m.vx, m.wz) for _, m in events]
        if name == "velocity":
            return [(m.linear.x, m.angular.z) for _, m in events]
        if name == "armed":
            return [m.data for _, m in events]
        return events

    def describe_session_transitions(self):
        transitions = []
        previous = None
        for _received, message in self.snapshot("session"):
            key = (message.revision, message.session_id, message.state,
                   message.tracker_id, message.detail)
            if key != previous:
                transitions.append(key)
                previous = key
        return transitions[-40:]

    def fresh_stamp(self):
        # Test publishers run from both the scenario thread and bounded
        # backend/keeper workers.  Serialize their shared source clock so two
        # topics can never be assigned equal or decreasing stamps.
        with self.lock:
            stamp = rospy.Time.now()
            if stamp <= self.last_stamp:
                stamp = self.last_stamp + rospy.Duration(0, 1)
            self.last_stamp = stamp
            return stamp

    @staticmethod
    def keypoint(keypoint_id, x, y, score=0.95):
        point = KeyPoint2D()
        point.id = keypoint_id
        point.point.x = x
        point.point.y = y
        point.score = score
        return point

    @classmethod
    def detection(cls, tracker_id, gesture="none", center_x=420.0):
        detection = Detection()
        detection.class_id = 0
        detection.class_name = "person"
        detection.score = 0.96
        detection.id = tracker_id
        detection.bbox.center.position.x = center_x
        detection.bbox.center.position.y = 250.0
        detection.bbox.size.x = 150.0
        detection.bbox.size.y = 310.0
        left_up = gesture in ("left", "both")
        right_up = gesture in ("right", "both")
        shoulder_y = 220.0
        detection.keypoints.data = [
            cls.keypoint(6, center_x - 35.0, shoulder_y),
            cls.keypoint(8, center_x - 48.0, 165.0 if left_up else 275.0),
            cls.keypoint(10, center_x - 58.0, 90.0 if left_up else 340.0),
            cls.keypoint(7, center_x + 35.0, shoulder_y),
            cls.keypoint(9, center_x + 48.0, 165.0 if right_up else 275.0),
            cls.keypoint(11, center_x + 58.0, 90.0 if right_up else 340.0),
        ]
        return detection

    def publish_image(self, header):
        image = Image()
        image.header = copy.deepcopy(header)
        image.height = 1
        image.width = 1
        image.encoding = "mono8"
        image.is_bigendian = 0
        image.step = 1
        image.data = b"\x00"
        self.image_pub.publish(image)

    def publish_range(self, stamp, distance=2.0):
        message = RangeState()
        message.header.stamp = stamp
        message.header.frame_id = self.BASE_FRAME
        message.range = distance
        message.variance = 0.04
        message.available = True
        message.source = "rostest"
        self.range_pub.publish(message)

    def publish_frame(self, detections, stamp=None, frame_id=None,
                      publish_range=True):
        header = Header()
        # rospy assigns Header.seq from each publisher's own counter during
        # serialization.  Image and DetectionArray are emitted in lockstep;
        # mirror that counter in the retained source Header so exact ACK and
        # forged-seq assertions compare against the actual wire identity.
        with self.lock:
            self.frame_sequence += 1
            header.seq = self.frame_sequence
        header.stamp = stamp if stamp is not None else self.fresh_stamp()
        header.frame_id = self.CAMERA_FRAME if frame_id is None else frame_id
        if publish_range:
            self.publish_range(header.stamp)
        self.publish_image(header)
        message = DetectionArray()
        message.header = copy.deepcopy(header)
        message.detections = detections
        self.tracking_pub.publish(message)
        return header

    def publish_for(self, duration, detections):
        started = time.monotonic()
        last_header = None
        while time.monotonic() - started < duration and not rospy.is_shutdown():
            current = detections() if callable(detections) else detections
            last_header = self.publish_frame(current)
            rospy.sleep(self.FRAME_PERIOD)
        return started, last_header

    @staticmethod
    def reid_candidate(tracker_id, similarity, quality):
        candidate = ReidCandidate()
        candidate.tracker_id = tracker_id
        candidate.similarity = similarity
        candidate.quality = quality
        return candidate

    def publish_reid(self, session, detection_header, candidates=(),
                     reid_epoch=701, gallery_revision=11,
                     model="rostest-reid-v1", manager_epoch=None,
                     session_id=None, session_revision=None,
                     enrolled_tracker_id=None, healthy=True,
                     gallery_ready=True, gallery_size=1,
                     result_stamp=None):
        result = ReidResult()
        result.header.stamp = (
            result_stamp if result_stamp is not None else self.fresh_stamp())
        result.header.frame_id = self.CAMERA_FRAME
        result.detection_header = copy.deepcopy(detection_header)
        result.reid_epoch = reid_epoch
        result.manager_epoch = (
            session.manager_epoch if manager_epoch is None else manager_epoch)
        result.session_id = (
            session.session_id if session_id is None else session_id)
        result.session_revision = (
            session.revision if session_revision is None else session_revision)
        result.gallery_revision = gallery_revision
        result.enrolled_tracker_id = (
            session.tracker_id
            if enrolled_tracker_id is None else enrolled_tracker_id)
        result.model_fingerprint = model
        result.healthy = healthy
        result.gallery_ready = gallery_ready
        result.gallery_size = gallery_size
        result.candidates = list(candidates)
        result.detail = "rostest"
        self.reid_pub.publish(result)
        return result

    def wait_session(self, state, after=0.0, timeout=1.0, predicate=None,
                     label=None):
        return self.wait_event(
            "session",
            lambda message: (message.state == state
                             and (predicate is None or predicate(message))),
            timeout, label or "session did not reach state %d" % state, after)

    def wait_detection_header(self, header, after=0.0, timeout=0.35):
        return self.wait_event(
            "session",
            lambda message: (
                message.detection_header.seq == header.seq
                and message.detection_header.frame_id == header.frame_id
                and message.detection_header.stamp == header.stamp),
            timeout, "manager did not accept source detection header", after)

    def wait_idle(self, after=0.0):
        return self.wait_session(
            TargetSession.STATE_IDLE, after, 0.8,
            lambda message: not message.active and message.session_id == 0,
            "manager did not return to IDLE")

    def lock_target(self, tracker_id):
        self.wait_idle()
        started = time.monotonic()
        gesture_stop = threading.Event()

        def publish_lock_gesture():
            while not gesture_stop.is_set() and not rospy.is_shutdown():
                self.publish_frame([self.detection(tracker_id, "left")])
                gesture_stop.wait(self.FRAME_PERIOD)

        publisher = threading.Thread(
            target=publish_lock_gesture,
            name="target_lock_gesture_publisher")
        publisher.daemon = True
        publisher.start()
        try:
            _, locked = self.wait_session(
                TargetSession.STATE_LOCKED, started, 1.5,
                lambda message: (message.active
                                 and message.session_id != 0
                                 and message.tracker_id == tracker_id),
                "one-hand gesture did not lock target")
            return locked
        finally:
            gesture_stop.set()
            publisher.join(timeout=0.5)

    def establish_gallery(self, session, epoch=701, gallery=11,
                          model="rostest-reid-v1"):
        started = time.monotonic()
        deadline = started + 2.0

        def gallery_ready(message):
            return (message.session_id == session.session_id
                    and message.state == TargetSession.STATE_LOCKED
                    and message.tracker_id == session.tracker_id
                    and message.reid_gallery_ready
                    and message.reid_epoch == epoch
                    and message.reid_gallery_revision == gallery
                    and message.reid_model_fingerprint == model)

        # Keep the source cadence independent of result ACK latency, just like
        # a real camera/backend pair.  The front-end consumes only manager
        # snapshots that prove an exact source frame was accepted while the
        # same session/tracker was LOCKED, then binds a fresh result to that
        # snapshot's revision.  No old result is rewritten or replayed.
        keeper_stop = threading.Event()

        def publish_enrollment_frames():
            while not keeper_stop.is_set() and not rospy.is_shutdown():
                self.publish_frame(
                    [self.detection(session.tracker_id, "none")])
                keeper_stop.wait(self.FRAME_PERIOD)

        keeper = threading.Thread(
            target=publish_enrollment_frames,
            name="reid_gallery_enrollment_publisher")
        keeper.daemon = True
        keeper.start()
        last_source_nsec = 0
        try:
            while time.monotonic() < deadline and not rospy.is_shutdown():
                ready_events = self.matching(
                    "session", gallery_ready, started)
                if ready_events:
                    return ready_events[-1][1]

                accepted = self.matching(
                    "session",
                    lambda message: (
                        message.session_id == session.session_id
                        and message.active
                        and message.state == TargetSession.STATE_LOCKED
                        and message.tracker_id == session.tracker_id
                        and message.detection_header.stamp != rospy.Time(0)
                        and message.detection_header.stamp.to_nsec()
                        > last_source_nsec),
                    started)
                if accepted:
                    current = accepted[-1][1]
                    last_source_nsec = (
                        current.detection_header.stamp.to_nsec())
                    self.publish_reid(
                        current, current.detection_header,
                        reid_epoch=epoch, gallery_revision=gallery,
                        model=model,
                        enrolled_tracker_id=session.tracker_id)
                rospy.sleep(0.008)
        finally:
            keeper_stop.set()
            keeper.join(timeout=0.5)

        ready_events = self.matching("session", gallery_ready, started)
        if ready_events:
            return ready_events[-1][1]
        raise AssertionError(
            "healthy gallery was not reflected in TargetSession; recent=%s" %
            self.describe("session"))

    def enter_reidentifying(self, session, epoch=701, gallery=11,
                            model="rostest-reid-v1"):
        started = time.monotonic()
        deadline = started + 1.5
        baseline_source_nsec = session.detection_header.stamp.to_nsec()
        keeper_stop = threading.Event()

        def publish_empty_frames():
            while not keeper_stop.is_set() and not rospy.is_shutdown():
                self.publish_frame([], publish_range=False)
                keeper_stop.wait(self.FRAME_PERIOD)

        # Empty detections advance the accepted source-frame domain without
        # refreshing the bound target.  The main thread below observes the
        # manager's exact ACK revision for each frame and binds a fresh gallery
        # heartbeat to that snapshot.  This mirrors an asynchronous camera and
        # ReID backend; no result is rewritten after a state transition.
        keeper = threading.Thread(
            target=publish_empty_frames,
            name="reid_loss_detection_publisher")
        keeper.daemon = True
        keeper.start()
        sent_authority_keys = set()
        try:
            while time.monotonic() < deadline and not rospy.is_shutdown():
                for received, current in self.snapshot("session", started):
                    if (current.manager_epoch != session.manager_epoch
                            or current.session_id != session.session_id):
                        continue
                    if current.state == TargetSession.STATE_REIDENTIFYING:
                        return received, current
                    if current.state == TargetSession.STATE_RELEASED:
                        raise AssertionError(
                            "session released before REIDENTIFYING: %s" %
                            self.describe("session"))
                    if current.state not in (
                            TargetSession.STATE_LOCKED,
                            TargetSession.STATE_COASTING):
                        continue
                    source = current.detection_header
                    if (not current.active
                            or current.tracker_id != session.tracker_id
                            or source.frame_id != self.CAMERA_FRAME
                            or source.stamp == rospy.Time(0)
                            or source.stamp.to_nsec()
                            <= baseline_source_nsec):
                        continue
                    authority_key = (
                        int(current.revision), int(source.stamp.to_nsec()))
                    if authority_key in sent_authority_keys:
                        continue
                    sent_authority_keys.add(authority_key)
                    self.publish_reid(
                        current, source, reid_epoch=epoch,
                        gallery_revision=gallery, model=model,
                        enrolled_tracker_id=session.tracker_id)
                rospy.sleep(0.005)
        finally:
            keeper_stop.set()
            keeper.join(timeout=0.5)
        raise AssertionError(
            "hard loss did not enter REIDENTIFYING; recent=%s" %
            self.describe("session"))

    def heartbeat(self, session, detections=(), candidates=(), epoch=701,
                  gallery=11, model="rostest-reid-v1",
                  enrolled_tracker_id=None, **overrides):
        frame_at = time.monotonic()
        header = self.publish_frame(list(detections))
        self.wait_detection_header(header, frame_at)
        current = self.latest("session")
        if current is not None and current.session_id == session.session_id:
            session = current
        result = self.publish_reid(
            session, header, candidates=candidates, reid_epoch=epoch,
            gallery_revision=gallery, model=model,
            enrolled_tracker_id=(enrolled_tracker_id
                                  if enrolled_tracker_id is not None
                                  else session.tracker_id), **overrides)
        rospy.sleep(0.018)
        return header, result, self.latest("session")

    def require_no_relink(self, session_id, old_tracker_id, after, label):
        relinked = self.matching(
            "session",
            lambda message: (message.session_id == session_id
                             and message.state == TargetSession.STATE_LOCKED
                             and message.tracker_id != old_tracker_id), after)
        self.require(not relinked, "%s unexpectedly rebound target: %s" %
                     (label, self.describe("session")))

    def require_zero_velocity(self, after, duration, label):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.01)
        events = self.snapshot("velocity", after)
        self.require(len(events) >= 2, "%s had too few velocity samples" % label)
        moving = [(m.linear.x, m.angular.z) for _, m in events
                  if (abs(m.linear.x) > ZERO_EPSILON
                      or abs(m.angular.z) > ZERO_EPSILON)]
        self.require(not moving, "%s produced motion: %r" % (label, moving[:4]))

    def require_uwb_idle(self, after, duration, label):
        deadline = after + duration
        while time.monotonic() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.01)
        events = self.snapshot("uwb_selected", after)
        self.require(len(events) >= 2,
                     "%s had too few UWB behavior samples" % label)
        escaped = [(message.mode, message.target.valid)
                   for _, message in events
                   if (message.mode != SelectedTarget.MODE_IDLE
                       or message.target.valid)]
        self.require(not escaped,
                     "%s escaped stop latch: %r" % (label, escaped[:4]))

    def owner_target(self):
        message = TrackedTarget()
        message.header.stamp = self.fresh_stamp()
        message.header.frame_id = self.BASE_FRAME
        message.track_id = 999
        message.pose.position.x = 2.0
        message.pose.orientation.w = 1.0
        message.state = TrackedTarget.STATE_TRACKED
        message.source = TrackedTarget.SOURCE_UWB
        message.valid = True
        message.confidence = 0.95
        message.position_variance = 0.04
        return message

    def publish_owner_for(self, duration):
        started = time.monotonic()
        while time.monotonic() - started < duration and not rospy.is_shutdown():
            self.owner_pub.publish(self.owner_target())
            rospy.sleep(self.FRAME_PERIOD)
        return started

    def verify_no_gallery_release(self):
        locked = self.lock_target("nogallery:old")
        started, _ = self.publish_for(0.48, [])
        _, released = self.wait_session(
            TargetSession.STATE_RELEASED, started, 0.8,
            lambda message: (message.session_id == locked.session_id
                             and not message.active),
            "hard loss without a gallery did not retain phase-1 release behavior")
        self.require("hard_timeout" in released.detail,
                     "no-gallery release reason was unexpected: %s" % released.detail)
        self.require(not self.matching(
            "session",
            lambda message: (message.session_id == locked.session_id
                             and message.state
                             == TargetSession.STATE_REIDENTIFYING), started),
            "no-gallery session entered REIDENTIFYING")
        self.wait_idle(started)

    def verify_invalid_protocol_and_success(self):
        old_id = "tracker-epoch-a:person-17"
        new_id = "tracker-epoch-a:person-93"
        decoy_id = "tracker-epoch-a:person-22"
        session = self.lock_target(old_id)
        ready = self.establish_gallery(session)

        # A target/session lock never arms the controller implicitly.
        disarmed_at, _ = self.publish_for(
            0.16, [self.detection(old_id, "none")])
        self.require_zero_velocity(disarmed_at, 0.14, "disarmed locked target")
        rospy.wait_for_service("/follow/set_armed", timeout=3.0)
        arm = rospy.ServiceProxy("/follow/set_armed", SetBool)
        self.require(arm(True).success, "controller arm request failed")
        moving_at, _ = self.publish_for(
            0.28, [self.detection(old_id, "none")])
        self.wait_event(
            "velocity",
            lambda message: (abs(message.linear.x) > 1.0e-3
                             or abs(message.angular.z) > 1.0e-3),
            0.5, "armed locked target did not move", moving_at)
        old_pose = next((message for _, message in reversed(
            self.snapshot("visual")) if message.valid), None)
        self.require(old_pose is not None, "did not capture pre-loss visual pose")

        searching_at, searching = self.enter_reidentifying(ready)
        self.require(searching.session_id == ready.session_id,
                     "REIDENTIFYING minted a new session")
        self.wait_event(
            "visual", lambda message: not message.valid,
            0.3, "REIDENTIFYING did not invalidate visual target", searching_at)
        command_at, _ = self.wait_event(
            "command", lambda message: not message.has_target,
            0.3, "REIDENTIFYING retained a follow command", searching_at)
        zero_at, _ = self.wait_event(
            "velocity",
            lambda message: (abs(message.linear.x) <= ZERO_EPSILON
                             and abs(message.angular.z) <= ZERO_EPSILON),
            0.3, "REIDENTIFYING did not stop test_cmd_vel", command_at)
        self.require(zero_at - searching_at <= 0.25,
                     "REIDENTIFYING stop barrier was too late")
        self.require_zero_velocity(zero_at, 0.15,
                                   "armed REIDENTIFYING stop barrier")
        self.require(self.latest("armed") is not None
                     and self.latest("armed").data,
                     "REIDENTIFYING changed the independent armed latch")

        # UWB fallback is inhibited by the same identity-uncertain state.  Its
        # input is isolated from the real tracker so adversarial session
        # messages cannot disturb the visual pipeline.
        self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)
        gate_searching = copy.deepcopy(self.latest("session"))
        self.gate_session_pub.publish(gate_searching)
        rospy.sleep(0.04)
        owner_at = self.publish_owner_for(0.30)
        self.require_uwb_idle(
            owner_at, 0.28,
            "REIDENTIFYING/session-heartbeat-expiry UWB barrier")
        # The stop latch survives session-heartbeat expiry.  Neither an
        # equal-revision contradictory state nor another manager generation is
        # allowed to clear it.
        self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)
        equal_revision = copy.deepcopy(gate_searching)
        equal_revision.header.stamp = self.fresh_stamp()
        equal_revision.state = TargetSession.STATE_LOCKED
        equal_revision.state_name = "LOCKED"
        self.gate_session_pub.publish(equal_revision)
        equal_at = self.publish_owner_for(0.10)
        self.require_uwb_idle(
            equal_at, 0.09, "equal-revision conflict UWB barrier")

        cross_epoch = copy.deepcopy(equal_revision)
        cross_epoch.header.stamp = self.fresh_stamp()
        cross_epoch.manager_epoch = gate_searching.manager_epoch + 1
        cross_epoch.session_id = (
            gate_searching.session_id % 4294967295) + 1
        cross_epoch.revision = gate_searching.revision + 100
        self.gate_session_pub.publish(cross_epoch)
        cross_at = self.publish_owner_for(0.10)
        self.require_uwb_idle(
            cross_at, 0.09, "cross-epoch state UWB barrier")
        self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)

        invalid_cases = []
        candidates_good = [
            self.reid_candidate(new_id, 0.96, 0.90),
            self.reid_candidate(decoy_id, 0.70, 0.90),
        ]

        def invalid_result(label, detections, candidates, **overrides):
            case_at = time.monotonic()
            self.heartbeat(searching, detections, candidates, **overrides)
            rospy.sleep(0.025)
            self.require_no_relink(ready.session_id, old_id, case_at, label)
            invalid_cases.append(label)
            # Invalid envelopes deliberately do not refresh backend health.
            # Keep the search alive with a separate valid, empty result.
            self.heartbeat(
                searching, [], [], enrolled_tracker_id=old_id)

        invalid_result(
            "wrong manager epoch",
            [self.detection(new_id), self.detection(decoy_id, center_x=250.0)],
            candidates_good, manager_epoch=searching.manager_epoch + 1)
        invalid_result(
            "wrong session",
            [self.detection(new_id), self.detection(decoy_id, center_x=250.0)],
            candidates_good, session_id=(searching.session_id % 4294967295) + 1)
        invalid_result(
            "wrong revision",
            [self.detection(new_id), self.detection(decoy_id, center_x=250.0)],
            candidates_good, session_revision=searching.revision + 1)

        # The manager has cached this exact detection Header.  A ReID backend
        # must not be able to borrow that cache entry by keeping its stamp and
        # frame while changing only Header.seq.
        source_at = time.monotonic()
        cached_header = self.publish_frame(
            [self.detection(new_id),
             self.detection(decoy_id, center_x=250.0)])
        _, cached_session = self.wait_detection_header(
            cached_header, source_at)
        self.require(
            cached_session is not None
            and cached_session.detection_header == cached_header,
            "manager did not acknowledge the exact cached Header")
        forged_header = copy.deepcopy(cached_header)
        forged_header.seq += 1
        forged_frames = cached_session.reid_candidate_frames
        forged_at = time.monotonic()
        self.publish_reid(
            cached_session, forged_header, candidates=candidates_good,
            reid_epoch=701, gallery_revision=11,
            model="rostest-reid-v1", enrolled_tracker_id=old_id)
        rospy.sleep(0.035)
        forged_snapshot = self.latest("session")
        self.require(
            forged_snapshot is not None
            and forged_snapshot.state == TargetSession.STATE_REIDENTIFYING
            and forged_snapshot.tracker_id == old_id
            and forged_snapshot.reid_candidate_frames == forged_frames,
            "forged detection Header.seq advanced ReID confirmation")
        self.require_no_relink(
            ready.session_id, old_id, forged_at,
            "forged detection Header.seq")
        self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)

        # Wrong-frame, stale, and future arrays never enter the accepted-frame
        # cache and therefore cannot be identity evidence.
        invalid_headers = (
            ("wrong detection frame", self.fresh_stamp(), "wrong_camera"),
            ("stale detection", rospy.Time.now() - rospy.Duration(2.0),
             self.CAMERA_FRAME),
            ("future detection", rospy.Time.now() + rospy.Duration(2.0),
             self.CAMERA_FRAME),
        )
        for label, stamp, frame_id in invalid_headers:
            case_at = time.monotonic()
            bad_header = self.publish_frame(
                [self.detection(new_id)], stamp=stamp, frame_id=frame_id)
            rospy.sleep(0.008)
            current = self.latest("session")
            self.publish_reid(
                current, bad_header, candidates=candidates_good,
                reid_epoch=701, gallery_revision=11,
                model="rostest-reid-v1", enrolled_tracker_id=old_id)
            rospy.sleep(0.025)
            self.require_no_relink(ready.session_id, old_id, case_at, label)
            # Refresh only with a protocol-valid, candidate-free result.
            self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)

        # A rollback is tested independently with an exact, still-cached older
        # source frame, proving the monotonic watermark (rather than a missing
        # cache entry or malformed header) is what prevents reuse.
        older_header, _, _ = self.heartbeat(
            searching,
            [self.detection(new_id),
             self.detection(decoy_id, center_x=250.0)],
            [], enrolled_tracker_id=old_id)
        self.heartbeat(
            searching,
            [self.detection(new_id),
             self.detection(decoy_id, center_x=250.0)],
            [], enrolled_tracker_id=old_id)
        rollback_frames = self.latest("session").reid_candidate_frames
        rollback_at = time.monotonic()
        self.publish_reid(
            self.latest("session"), older_header,
            candidates=candidates_good, reid_epoch=701,
            gallery_revision=11, model="rostest-reid-v1",
            enrolled_tracker_id=old_id)
        rospy.sleep(0.035)
        self.require_no_relink(
            ready.session_id, old_id, rollback_at,
            "cached rollback detection")
        self.require(
            self.latest("session").reid_candidate_frames == rollback_frames,
            "cached rollback advanced ReID confirmation")
        self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)

        invalid_result(
            "candidate absent from exact frame",
            [self.detection(decoy_id, center_x=250.0)], candidates_good)
        invalid_result(
            "low similarity", [self.detection(new_id)],
            [self.reid_candidate(new_id, 0.79, 0.90)])
        invalid_result(
            "low quality", [self.detection(new_id)],
            [self.reid_candidate(new_id, 0.96, 0.20)])
        invalid_result(
            "low margin",
            [self.detection(new_id), self.detection(decoy_id, center_x=250.0)],
            [self.reid_candidate(new_id, 0.96, 0.90),
             self.reid_candidate(decoy_id, 0.91, 0.90)])

        # One good frame can update diagnostics but cannot grant authority.
        single_at = time.monotonic()
        single_header, _, _ = self.heartbeat(
            searching,
            [self.detection(new_id), self.detection(decoy_id, center_x=250.0)],
            candidates_good, enrolled_tracker_id=old_id)
        _, single = self.wait_event(
            "session",
            lambda message: (
                message.session_id == ready.session_id
                and message.state == TargetSession.STATE_REIDENTIFYING
                and message.tracker_id == old_id
                and message.reid_candidate_tracker_id == new_id
                and message.reid_candidate_frames == 1
                and message.detail == "reid_confirming_candidate"),
            0.5, "single-frame diagnostics were not published", single_at)
        self.require(
            single.state == TargetSession.STATE_REIDENTIFYING,
            "single ReID frame left search state: %s" %
            self.describe_session_transitions())
        self.require_no_relink(ready.session_id, old_id, single_at,
                               "single ReID frame")
        replayed_result_at = time.monotonic()
        self.publish_reid(
            self.latest("session"), single_header,
            candidates=candidates_good, reid_epoch=701,
            gallery_revision=11, model="rostest-reid-v1",
            enrolled_tracker_id=old_id)
        rospy.sleep(0.04)
        duplicate = self.latest("session")
        self.require(duplicate.state == TargetSession.STATE_REIDENTIFYING
                     and duplicate.reid_candidate_frames == 1,
                     "replayed ReID source frame advanced confirmation")
        self.require_no_relink(
            ready.session_id, old_id, replayed_result_at,
            "replayed ReID source frame")

        # Let that proposal exceed the test-only 0.80 s serialized-ACK gap
        # budget before starting a new, independent confirmation sequence.
        # Candidate-free backend heartbeats keep health fresh during the wait.
        gap_deadline = time.monotonic() + 0.90
        while time.monotonic() < gap_deadline:
            self.heartbeat(searching, [], [], enrolled_tracker_id=old_id)
        evidence_headers = []
        relink_started = time.monotonic()
        # Source time, not callback wall time, defines both confirmation
        # duration and candidate continuity.  Publish every frame with a fresh
        # real timestamp, after ROS time has advanced by at least 100 ms.  Five
        # frames therefore span >=400 ms.  Per-frame ACK serialization may make
        # a gap larger than 100 ms on Jetson, but it must remain within this
        # launch's explicit 800 ms test budget.  Do not synthesize stamps here:
        # this test shares one monotonic source watermark with all of the
        # adversarial envelope cases above.
        evidence_interval = 0.10
        relink_at = None
        relinked = None
        for expected_frames in (1, 2, 3, 4, 5):
            if expected_frames > 1:
                self.wait_until(
                    lambda: (
                        rospy.Time.now() - evidence_headers[-1].stamp
                    ).to_sec() >= evidence_interval,
                    0.3, "ROS time did not advance for ReID evidence")
            frame_at = time.monotonic()
            header = self.publish_frame(
                [self.detection(new_id),
                 self.detection(decoy_id, center_x=250.0)])
            self.wait_detection_header(header, frame_at)
            evidence_headers.append(header)
            result_at = time.monotonic()
            self.publish_reid(
                self.latest("session"), header,
                candidates=candidates_good, reid_epoch=701,
                gallery_revision=11, model="rostest-reid-v1",
                enrolled_tracker_id=old_id)
            if expected_frames < 5:
                self.wait_event(
                    "session",
                    lambda message, count=expected_frames: (
                        message.session_id == ready.session_id
                        and message.state
                        == TargetSession.STATE_REIDENTIFYING
                        and message.tracker_id == old_id
                        and message.reid_candidate_tracker_id == new_id
                        and message.reid_candidate_frames == count
                        and message.detail == "reid_confirming_candidate"),
                    0.6,
                    "ReID evidence frame %d was not acknowledged" %
                    expected_frames,
                    result_at)
                self.require_no_relink(
                    ready.session_id, old_id, relink_started,
                    "fewer than five independent frames")
            else:
                relink_at, relinked = self.wait_session(
                    TargetSession.STATE_LOCKED, result_at, 0.7,
                    lambda message: (
                        message.session_id == ready.session_id
                        and message.tracker_id == new_id),
                    "fifth independent ReID frame did not relink")

        source_duration = (
            evidence_headers[-1].stamp - evidence_headers[0].stamp).to_sec()
        source_gaps = [
            (evidence_headers[index].stamp
             - evidence_headers[index - 1].stamp).to_sec()
            for index in range(1, len(evidence_headers))]
        self.require(source_duration >= 0.30,
                     "ReID confirmation source duration was too short")
        self.require(all(0.0 < gap <= 0.80 for gap in source_gaps),
                     "ReID evidence violated candidate gap: %r" % source_gaps)
        self.require(relinked.manager_epoch == ready.manager_epoch,
                     "relink changed authority generation")
        self.require(relinked.session_id == ready.session_id,
                     "relink minted a new target session")

        # Feed the rebound identity immediately so the normal hard-loss
        # watchdog remains live while the stop barrier is checked.  First
        # clear localization's range cache and publish detections without a
        # valid range: the session stays LOCKED, but no valid target or motion
        # can be produced.  Valid, same-stamp range samples are enabled only
        # after the stale-candidate barrier has been proven.
        invalid_range = RangeState()
        invalid_range.header.stamp = self.fresh_stamp()
        invalid_range.header.frame_id = self.BASE_FRAME
        invalid_range.available = False
        invalid_range.source = "rostest_relink_barrier"
        self.range_pub.publish(invalid_range)

        keeper_at = time.monotonic()
        recovery_stop = threading.Event()
        recovery_range_enabled = threading.Event()

        def publish_rebound_frames():
            while not recovery_stop.is_set() and not rospy.is_shutdown():
                self.publish_frame(
                    [self.detection(new_id, "none")],
                    publish_range=recovery_range_enabled.is_set())
                recovery_stop.wait(self.FRAME_PERIOD)

        recovery_thread = threading.Thread(
            target=publish_rebound_frames,
            name="reid_rebound_frame_publisher")
        recovery_thread.daemon = True
        recovery_thread.start()
        try:
            # The manager must accept the rebound ID and remain in the same
            # authority generation before any localization evidence is used.
            self.wait_event(
                "session",
                lambda message: (
                    message.session_id == ready.session_id
                    and message.state == TargetSession.STATE_LOCKED
                    and message.tracker_id == new_id
                    and message.detection_header.stamp
                    > evidence_headers[-1].stamp),
                1.5, "manager did not accept a rebound keeper detection",
                keeper_at)
            self.wait_event(
                "candidate",
                lambda message: (
                    message.track_id == ready.session_id
                    and not message.valid
                    and message.header.stamp > evidence_headers[-1].stamp),
                1.5, "invalid range did not close rebound localization",
                keeper_at)

            # Replaying the old, still well-formed pose after relink must not
            # cross the ReID source-stamp barrier.  Equality is explicitly not
            # newer than the accepted ReID evidence.
            replay = copy.deepcopy(old_pose)
            replay.header.stamp = evidence_headers[-1].stamp
            replay.track_id = ready.session_id
            self.candidate_pub.publish(replay)
            self.require_zero_velocity(
                relink_at, 0.10, "post-relink pre-localization barrier")
            self.require(
                not self.matching(
                    "visual", lambda message: message.valid, relink_at),
                "old visual candidate crossed the relink stop barrier")

            # Enable real localization only after the zero-speed barrier.
            fresh_at = time.monotonic()
            recovery_range_enabled.set()
            _, observation = self.wait_event(
                "observation",
                lambda message: (
                    message.track_id == ready.session_id
                    and message.state == TargetObservation.TARGET_TRACKED
                    and message.header.frame_id == self.CAMERA_FRAME
                    and message.header.stamp > replay.header.stamp),
                1.5, "new tracker ID did not reach TargetObservation",
                fresh_at)
            _, candidate = self.wait_event(
                "candidate",
                lambda message: (
                    message.track_id == ready.session_id
                    and message.valid
                    and message.state == TrackedTarget.STATE_TRACKED
                    and message.header.frame_id == self.BASE_FRAME
                    and message.header.stamp > replay.header.stamp),
                1.5, "fresh observation did not reach visual_candidate",
                fresh_at)
            _, visual = self.wait_event(
                "visual",
                lambda message: (
                    message.track_id == ready.session_id
                    and message.valid
                    and message.state == TrackedTarget.STATE_TRACKED
                    and message.header.frame_id == self.BASE_FRAME
                    and message.header.stamp > replay.header.stamp),
                1.5, "fresh candidate did not reach authorized visual_target",
                fresh_at)
            self.wait_event(
                "velocity",
                lambda message: (abs(message.linear.x) > 1.0e-3
                                 or abs(message.angular.z) > 1.0e-3),
                1.5,
                "armed controller did not resume after fresh localization",
                fresh_at)
        finally:
            recovery_stop.set()
            recovery_thread.join(timeout=0.5)
        self.require(
            observation.header.stamp > replay.header.stamp
            and candidate.header.stamp > replay.header.stamp
            and visual.header.stamp > replay.header.stamp,
            "rebound perception reused a pre-relink source stamp")
        self.require(self.latest("armed").data,
                     "successful ReID implicitly changed armed state")

        # The isolated UWB policy was latched stopped throughout
        # REIDENTIFYING.  Only the matching, higher-revision LOCKED heartbeat
        # may now clear that latch and restore its independent owner source.
        gate_relinked = copy.deepcopy(relinked)
        gate_relinked.header.stamp = self.fresh_stamp()
        self.gate_session_pub.publish(gate_relinked)
        owner_recover_at = self.publish_owner_for(0.08)
        self.wait_event(
            "uwb_selected",
            lambda message: (message.mode == SelectedTarget.MODE_FOLLOW
                             and message.target.valid
                             and message.target.source
                             == TrackedTarget.SOURCE_UWB),
            0.4, "new LOCKED heartbeat did not clear UWB ReID inhibit",
            owner_recover_at)

        self.require(arm(False).success, "controller cleanup disarm failed")
        rospy.wait_for_service("/follow/target/release", timeout=2.0)
        from hand_up_follow.srv import ReleaseTargetSession
        release = rospy.ServiceProxy(
            "/follow/target/release", ReleaseTargetSession)
        self.require(release(ready.session_id, "rostest_next_case").success,
                     "could not release successful ReID session")
        self.wait_idle(relink_at)

    def prepare_context_change(self, suffix, epoch, gallery, model):
        session = self.lock_target("context-%s:old" % suffix)
        ready = self.establish_gallery(session, epoch, gallery, model)
        started, searching = self.enter_reidentifying(
            ready, epoch, gallery, model)
        return started, ready, searching

    def verify_context_change_releases(self):
        cases = (
            ("backend_epoch", 801, 21, "model-a",
             {"epoch": 802, "gallery": 21, "model": "model-a"}),
            ("model", 811, 22, "model-b",
             {"epoch": 811, "gallery": 22, "model": "model-changed"}),
            ("gallery", 821, 23, "model-c",
             {"epoch": 821, "gallery": 24, "model": "model-c"}),
        )
        for suffix, epoch, gallery, model, changed in cases:
            _started, ready, searching = self.prepare_context_change(
                suffix, epoch, gallery, model)
            changed_at = time.monotonic()
            self.heartbeat(
                searching, [self.detection("context-%s:new" % suffix)], [],
                epoch=changed["epoch"], gallery=changed["gallery"],
                model=changed["model"],
                enrolled_tracker_id=ready.tracker_id)
            _, released = self.wait_session(
                TargetSession.STATE_RELEASED, changed_at, 0.5,
                lambda message: message.session_id == ready.session_id,
                "%s context change did not release session" % suffix)
            self.require(not released.active,
                         "%s release remained active" % suffix)
            self.require("changed" in released.detail,
                         "%s release reason was unexpected: %s" %
                         (suffix, released.detail))
            self.wait_idle(changed_at)

    def verify_search_timeout(self):
        _started, ready, searching = self.prepare_context_change(
            "timeout", 831, 25, "model-timeout")
        waiting_at = time.monotonic()
        deadline = waiting_at + 25.8
        while time.monotonic() < deadline and not rospy.is_shutdown():
            latest = self.latest("session")
            if latest is not None and latest.state == TargetSession.STATE_RELEASED:
                break
            self.heartbeat(
                searching, [], [], epoch=831, gallery=25,
                model="model-timeout", enrolled_tracker_id=ready.tracker_id)
            rospy.sleep(0.035)
        _, released = self.wait_session(
            TargetSession.STATE_RELEASED, waiting_at, 0.5,
            lambda message: message.session_id == ready.session_id,
            "candidate-free ReID search did not time out")
        self.require(released.detail == "reid_search_timeout",
                     "search timeout reason was unexpected: %s" % released.detail)

    def verify_backend_stale(self):
        _started, ready, _searching = self.prepare_context_change(
            "stale", 826, 24, "model-stale")
        stale_at = time.monotonic()
        _, released = self.wait_session(
            TargetSession.STATE_RELEASED, stale_at, 2.2,
            lambda message: message.session_id == ready.session_id,
            "silent ReID backend did not release session")
        self.require(released.detail == "reid_backend_stale",
                     "backend-stale reason was unexpected: %s" %
                     released.detail)
        self.wait_idle(stale_at)

    def run(self):
        self.wait_until(
            lambda: (self.tracking_pub.get_num_connections() >= 2
                     and self.image_pub.get_num_connections() >= 1
                     and self.range_pub.get_num_connections() >= 1
                     and self.reid_pub.get_num_connections() >= 1
                     and self.owner_pub.get_num_connections() >= 1
                     and self.gate_session_pub.get_num_connections() >= 1),
            5.0, "real ReID pipeline nodes did not subscribe")
        self.wait_event(
            "session",
            lambda message: (message.state == TargetSession.STATE_IDLE
                             and not message.active
                             and message.manager_epoch != 0),
            2.0, "session manager did not start IDLE")
        self.wait_until(
            lambda: self.latest("armed") is not None,
            2.0, "controller did not publish armed state")
        self.require(not self.latest("armed").data,
                     "controller did not start disarmed")

        self.verify_no_gallery_release()
        self.verify_invalid_protocol_and_success()
        self.verify_context_change_releases()
        self.verify_backend_stale()
        self.verify_search_timeout()


class ReidReacquisitionTestCase(unittest.TestCase):
    def test_reid_reacquisition(self):
        ReidReacquisitionHarness().run()
        rospy.loginfo("ReID reacquisition production-pipeline rostest passed")


if __name__ == "__main__":
    rospy.init_node("reid_reacquisition_test")
    rostest.rosrun(
        "hand_up_follow", "reid_reacquisition", ReidReacquisitionTestCase)
