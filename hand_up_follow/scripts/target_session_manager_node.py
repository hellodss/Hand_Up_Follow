#!/usr/bin/env python3
"""Gesture-authorized target-session authority.

ByteTrack IDs are deliberately treated as opaque, process-local strings.  A
confirmed one-hand gesture creates a randomized non-zero session ID.  Only a
visual candidate carrying that session ID is republished as an authorized
``/follow/visual_target``.  The node never arms the controller.
"""

import copy
import math
import secrets
import threading
import time
from collections import OrderedDict

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from yolo_msgs.msg import DetectionArray

from hand_up_follow.msg import ReidResult, TargetSession, TrackedTarget
from hand_up_follow.srv import ReleaseTargetSession, ReleaseTargetSessionResponse


UINT32_MAX = 4294967295


class TargetSessionManager:
    NOSE = 1
    LEFT_SHOULDER, RIGHT_SHOULDER = 6, 7
    LEFT_ELBOW, RIGHT_ELBOW = 8, 9
    LEFT_WRIST, RIGHT_WRIST = 10, 11

    ACTIVE_STATES = (
        TargetSession.STATE_LOCKED,
        TargetSession.STATE_UNLOCK_PENDING,
        TargetSession.STATE_COASTING,
        TargetSession.STATE_REIDENTIFYING,
    )

    # UNLOCK_PENDING remains an active lifecycle state so the same person can
    # cancel the gesture, but it is intentionally excluded from motion
    # authority.  Raising both hands therefore stops the base immediately,
    # before the release debounce completes.
    MOTION_STATES = (
        TargetSession.STATE_LOCKED,
        TargetSession.STATE_COASTING,
    )

    STATE_NAMES = {
        TargetSession.STATE_IDLE: "IDLE",
        TargetSession.STATE_LOCK_PENDING: "LOCK_PENDING",
        TargetSession.STATE_LOCKED: "LOCKED",
        TargetSession.STATE_UNLOCK_PENDING: "UNLOCK_PENDING",
        TargetSession.STATE_COASTING: "COASTING",
        TargetSession.STATE_RELEASED: "RELEASED",
        TargetSession.STATE_REIDENTIFYING: "REIDENTIFYING",
    }

    def __init__(self):
        self.target_class = str(rospy.get_param("~target_class", "person"))
        self.min_person_confidence = float(
            rospy.get_param("~gesture_min_person_confidence", 0.55))
        self.min_tracking_confidence = float(
            rospy.get_param("~session_min_tracking_confidence", 0.10))
        self.min_motion_confidence = float(
            rospy.get_param("~session_min_motion_confidence", 0.10))
        self.keypoint_min_score = float(
            rospy.get_param("~gesture_keypoint_min_score", 0.35))
        self.raise_margin_ratio = max(
            float(rospy.get_param("~gesture_raise_margin_ratio", 0.05)), 0.0)
        self.lock_confirm_time = max(
            float(rospy.get_param("~gesture_lock_confirm_time", 0.80)), 0.0)
        self.unlock_confirm_time = max(
            float(rospy.get_param("~gesture_unlock_confirm_time", 1.00)), 0.0)
        self.min_frames = max(int(rospy.get_param("~gesture_min_frames", 8)), 1)
        self.gesture_gap_timeout = max(
            float(rospy.get_param("~gesture_gap_timeout", 0.20)), 0.01)
        self.lock_cooldown = max(
            float(rospy.get_param("~gesture_lock_cooldown", 0.75)), 0.0)
        self.target_grace_timeout = max(
            float(rospy.get_param("~session_target_grace_timeout", 0.25)), 0.0)
        self.target_hard_timeout = max(
            float(rospy.get_param("~session_target_hard_timeout", 2.0)),
            self.target_grace_timeout)
        self.target_timeout = max(
            float(rospy.get_param("~selected_target_timeout", 0.70)), 0.05)
        self.detection_timeout = max(
            float(rospy.get_param("~detection_timeout", 0.50)), 0.05)
        self.future_stamp_tolerance = max(
            float(rospy.get_param("~future_stamp_tolerance", 0.10)), 0.0)
        self.max_bbox_jump_ratio = max(
            float(rospy.get_param("~session_max_bbox_jump_ratio", 1.5)), 0.0)
        self.max_target_jump = max(
            float(rospy.get_param("~session_max_target_jump", 0.75)), 0.0)
        self.max_position_variance = max(
            float(rospy.get_param("~session_max_position_variance", 4.0)), 0.0)
        self.terminal_hold = max(
            float(rospy.get_param("~session_terminal_hold", 1.0)), 0.0)
        self.rate_hz = max(float(rospy.get_param("~session_rate", 25.0)), 1.0)
        self.reid_enabled = bool(rospy.get_param("~reid_enabled", False))
        self.reid_auto_relink = bool(
            rospy.get_param("~reid_auto_relink", False))
        self.reid_result_timeout = max(
            float(rospy.get_param("~reid_result_timeout", 0.50)), 0.05)
        self.reid_search_timeout = max(
            float(rospy.get_param("~reid_search_timeout", 30.0)),
            self.reid_result_timeout)
        self.reid_match_threshold = float(
            rospy.get_param("~reid_match_threshold", 0.82))
        self.reid_single_candidate_threshold = float(
            rospy.get_param("~reid_single_candidate_threshold", 0.82))
        self.reid_margin_threshold = max(
            float(rospy.get_param("~reid_margin_threshold", 0.10)), 0.0)
        self.reid_min_quality = float(
            rospy.get_param("~reid_min_quality", 0.40))
        self.reid_confirm_frames = max(
            int(rospy.get_param("~reid_confirm_frames", 5)), 1)
        self.reid_confirm_time = max(
            float(rospy.get_param("~reid_confirm_time", 0.30)), 0.0)
        self.reid_candidate_gap_timeout = max(
            float(rospy.get_param("~reid_candidate_gap_timeout", 0.30)),
            0.01)
        self.reid_detection_cache_timeout = max(
            float(rospy.get_param("~reid_detection_cache_timeout", 1.0)),
            self.reid_result_timeout)
        self.reid_detection_cache_size = max(
            int(rospy.get_param("~reid_detection_cache_size", 128)), 1)
        self.reid_max_result_detection_skew = max(
            float(rospy.get_param(
                "~reid_max_result_detection_skew", 0.50)), 0.0)
        self.base_frame = str(rospy.get_param("~base_frame", "base_link"))
        self.detection_frame = str(
            rospy.get_param("~camera_frame", "usb_cam"))
        self.authorized_target_frame = str(
            rospy.get_param("~visual_target_frame", "visual_target"))

        numeric_parameters = (
            self.min_person_confidence,
            self.min_tracking_confidence,
            self.min_motion_confidence,
            self.keypoint_min_score,
            self.raise_margin_ratio,
            self.lock_confirm_time,
            self.unlock_confirm_time,
            self.gesture_gap_timeout,
            self.lock_cooldown,
            self.target_grace_timeout,
            self.target_hard_timeout,
            self.target_timeout,
            self.detection_timeout,
            self.future_stamp_tolerance,
            self.max_bbox_jump_ratio,
            self.max_target_jump,
            self.max_position_variance,
            self.terminal_hold,
            self.rate_hz,
            self.reid_result_timeout,
            self.reid_search_timeout,
            self.reid_match_threshold,
            self.reid_single_candidate_threshold,
            self.reid_margin_threshold,
            self.reid_min_quality,
            self.reid_confirm_time,
            self.reid_candidate_gap_timeout,
            self.reid_detection_cache_timeout,
            self.reid_max_result_detection_skew,
        )
        if not all(math.isfinite(value) for value in numeric_parameters):
            raise rospy.ROSInitException("target-session parameters must be finite")
        if not 0.0 <= self.min_person_confidence <= 1.0:
            raise rospy.ROSInitException("gesture_min_person_confidence must be in [0,1]")
        if not 0.0 <= self.min_tracking_confidence <= 1.0:
            raise rospy.ROSInitException("session_min_tracking_confidence must be in [0,1]")
        if not 0.0 <= self.min_motion_confidence <= 1.0:
            raise rospy.ROSInitException("session_min_motion_confidence must be in [0,1]")
        if not 0.0 <= self.keypoint_min_score <= 1.0:
            raise rospy.ROSInitException("gesture_keypoint_min_score must be in [0,1]")
        if (self.max_bbox_jump_ratio <= 0.0
                or self.max_target_jump <= 0.0
                or self.max_position_variance <= 0.0):
            raise rospy.ROSInitException(
                "session continuity and variance limits must be positive")
        if (not -1.0 <= self.reid_match_threshold <= 1.0
                or not -1.0 <= self.reid_single_candidate_threshold <= 1.0
                or self.reid_single_candidate_threshold
                < self.reid_match_threshold
                or not 0.0 <= self.reid_margin_threshold <= 2.0
                # Quality zero is reserved for explicitly ineligible
                # observe-only proposals from the backend.
                or not 0.0 < self.reid_min_quality <= 1.0):
            raise rospy.ROSInitException("invalid ReID acceptance thresholds")
        if (not self.base_frame or not self.detection_frame
                or not self.authorized_target_frame):
            raise rospy.ROSInitException("target-session frame names must be non-empty")

        self.lock = threading.RLock()
        self.manager_epoch = secrets.randbits(64) or 1
        self.state = TargetSession.STATE_IDLE
        self.revision = 0
        self.session_sequence = secrets.randbelow(UINT32_MAX)
        self.session_id = 0
        self.tracker_id = ""
        self.detail = "waiting_for_lock_gesture"
        self.session_started_mono = None
        self.bound_last_seen_mono = None
        self.bound_bbox = None
        self.bound_detection_stamp = rospy.Time(0)
        self.locked_at_mono = None
        self.terminal_until_mono = None
        self.last_released_session = 0
        self.last_release_revision = 0

        self.candidate_tracker_id = ""
        self.candidate_gesture = TargetSession.GESTURE_NONE
        self.candidate_started_mono = None
        self.candidate_last_seen_mono = None
        self.gesture_frames = 0
        self.gesture_confidence = 0.0
        self.gesture_duration = 0.0
        self.current_gesture = TargetSession.GESTURE_NONE
        self.detection_present = False
        self.pose_valid = False
        self.last_detection_header = Header()
        self.last_detection_stamp = rospy.Time(0)
        self.last_detection_received_mono = None

        self.visual_candidate = None
        self.visual_candidate_received_mono = None
        self.last_candidate_stamp = rospy.Time(0)
        self.last_candidate_position = None
        self.relink_candidate_barrier_stamp = rospy.Time(0)

        # ReID is diagnostic-only until hard loss.  The manager remains the
        # sole authority and binds every result to an exact accepted detection
        # frame, process generation, session revision, model, and gallery.
        self.reid_detection_cache = OrderedDict()
        self.latest_reid_result = None
        self.latest_reid_result_received_mono = None
        self.last_reid_result_stamp = rospy.Time(0)
        self.reid_epoch = 0
        self.reid_gallery_revision = 0
        self.reid_gallery_size = 0
        self.reid_model_fingerprint = ""
        self.reid_gallery_ready = False
        self.reid_search_started_mono = None
        self.reid_search_detection_barrier_stamp = rospy.Time(0)
        self.last_reid_detection_stamp = rospy.Time(0)
        self.reid_last_valid_result_mono = None
        self.reid_candidate_tracker_id = ""
        self.reid_candidate_similarity = 0.0
        self.reid_candidate_margin = 0.0
        self.reid_candidate_frames = 0
        self.reid_candidate_started_stamp = rospy.Time(0)
        self.reid_candidate_detection_stamp = rospy.Time(0)

        self.session_publisher = rospy.Publisher(
            "follow/target_session", TargetSession, queue_size=1, latch=True)
        self.target_publisher = rospy.Publisher(
            "follow/visual_target", TrackedTarget, queue_size=1)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(
            "yolo/tracking", DetectionArray, self.on_detections, queue_size=1)
        rospy.Subscriber(
            "follow/visual_candidate", TrackedTarget,
            self.on_visual_candidate, queue_size=1)
        rospy.Subscriber(
            "follow/reid_result", ReidResult,
            self.on_reid_result, queue_size=1)
        self.release_service = rospy.Service(
            "follow/target/release", ReleaseTargetSession, self.release_session)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)
        with self.lock:
            self.publish_snapshot_locked(rospy.Time.now(), time.monotonic())
        rospy.loginfo(
            "Target session manager started; one-hand %.2fs/%d frames locks, "
            "both-hands %.2fs unlocks; hard retention %.2fs; ReID %s/%s",
            self.lock_confirm_time, self.min_frames,
            self.unlock_confirm_time, self.target_hard_timeout,
            "enabled" if self.reid_enabled else "disabled",
            "auto-relink" if self.reid_auto_relink else "proposal-only")

    @staticmethod
    def next_uint32(value):
        return (int(value) % UINT32_MAX) + 1

    def transition_locked(self, state, detail):
        if self.state != state:
            self.revision = self.next_uint32(self.revision)
            self.state = state
        self.detail = str(detail)

    def reset_gesture_locked(self):
        self.candidate_tracker_id = ""
        self.candidate_gesture = TargetSession.GESTURE_NONE
        self.candidate_started_mono = None
        self.candidate_last_seen_mono = None
        self.gesture_frames = 0
        self.gesture_confidence = 0.0
        self.gesture_duration = 0.0
        self.current_gesture = TargetSession.GESTURE_NONE
        self.pose_valid = False

    def reset_reid_candidate_locked(self):
        self.reid_candidate_tracker_id = ""
        self.reid_candidate_similarity = 0.0
        self.reid_candidate_margin = 0.0
        self.reid_candidate_frames = 0
        self.reid_candidate_started_stamp = rospy.Time(0)
        self.reid_candidate_detection_stamp = rospy.Time(0)

    def reset_reid_search_locked(self, clear_backend=True):
        self.reid_search_started_mono = None
        self.reid_search_detection_barrier_stamp = rospy.Time(0)
        self.last_reid_detection_stamp = rospy.Time(0)
        self.reid_last_valid_result_mono = None
        self.reid_detection_cache.clear()
        self.reset_reid_candidate_locked()
        if clear_backend:
            self.reid_epoch = 0
            self.reid_gallery_revision = 0
            self.reid_gallery_size = 0
            self.reid_model_fingerprint = ""
            self.reid_gallery_ready = False

    @staticmethod
    def detection_cache_key(header):
        # Full Header identity is part of the ReID evidence contract.  A
        # result with the same stamp/frame but a forged sequence must not
        # borrow a cached detection frame.
        return (
            int(header.seq), str(header.frame_id),
            int(header.stamp.to_nsec()))

    def prune_detection_cache_locked(self, now_mono):
        while self.reid_detection_cache:
            _key, (received_mono, _detections) = next(
                iter(self.reid_detection_cache.items()))
            if (len(self.reid_detection_cache)
                    <= self.reid_detection_cache_size
                    and now_mono - received_mono
                    <= self.reid_detection_cache_timeout):
                break
            self.reid_detection_cache.popitem(last=False)

    def cache_detection_locked(self, header, detections, now_mono):
        if not self.reid_enabled:
            return
        key = self.detection_cache_key(header)
        # Keep immutable continuity data only.  It proves that each proposed
        # tracker ID actually existed in the exact accepted source frame.
        cached = {
            detector_id: self.bbox_tuple(detection)
            for detector_id, detection in detections.items()
        }
        self.reid_detection_cache[key] = (now_mono, cached)
        self.reid_detection_cache.move_to_end(key)
        self.prune_detection_cache_locked(now_mono)

    def cached_detection_ids_locked(self, header, now_mono):
        self.prune_detection_cache_locked(now_mono)
        entry = self.reid_detection_cache.get(self.detection_cache_key(header))
        if entry is None:
            return None
        received_mono, detections = entry
        if now_mono - received_mono > self.reid_detection_cache_timeout:
            return None
        return detections

    @staticmethod
    def finite_detection(detection):
        values = (
            detection.score,
            detection.bbox.center.position.x,
            detection.bbox.center.position.y,
            detection.bbox.size.x,
            detection.bbox.size.y,
        )
        return (all(math.isfinite(float(value)) for value in values)
                and detection.bbox.size.x > 0.0
                and detection.bbox.size.y > 0.0)

    def accepted_detection(self, detection):
        return (
            detection.class_name == self.target_class
            and self.min_tracking_confidence <= float(detection.score) <= 1.0
            and bool(str(detection.id).strip())
            and self.finite_detection(detection)
        )

    def classify_gesture(self, detection):
        points = {}
        for keypoint in detection.keypoints.data:
            values = (keypoint.point.x, keypoint.point.y, keypoint.score)
            if not all(math.isfinite(float(value)) for value in values):
                continue
            if float(keypoint.score) < self.keypoint_min_score:
                continue
            points[int(keypoint.id)] = keypoint

        left_ids = (self.LEFT_SHOULDER, self.LEFT_ELBOW, self.LEFT_WRIST)
        right_ids = (self.RIGHT_SHOULDER, self.RIGHT_ELBOW, self.RIGHT_WRIST)
        left_valid = all(point_id in points for point_id in left_ids)
        right_valid = all(point_id in points for point_id in right_ids)
        # A missing opposite arm must not turn an unknown pose into a one-hand
        # gesture.  Both sides are therefore required for every decision.
        pose_valid = left_valid and right_valid
        if not pose_valid:
            return TargetSession.GESTURE_NONE, 0.0, False

        margin = self.raise_margin_ratio * float(detection.bbox.size.y)

        def raised(shoulder_id, elbow_id, wrist_id):
            shoulder = points[shoulder_id]
            elbow = points[elbow_id]
            wrist = points[wrist_id]
            return (float(wrist.point.y) < float(shoulder.point.y) - margin
                    and float(wrist.point.y) < float(elbow.point.y))

        left_raised = raised(*left_ids)
        right_raised = raised(*right_ids)
        confidence = min(float(points[point_id].score)
                         for point_id in left_ids + right_ids)
        if left_raised and right_raised:
            return TargetSession.GESTURE_BOTH, confidence, True
        if left_raised:
            return TargetSession.GESTURE_LEFT_ONLY, confidence, True
        if right_raised:
            return TargetSession.GESTURE_RIGHT_ONLY, confidence, True
        return TargetSession.GESTURE_NONE, confidence, True

    @staticmethod
    def bbox_tuple(detection):
        return (
            float(detection.bbox.center.position.x),
            float(detection.bbox.center.position.y),
            float(detection.bbox.size.x),
            float(detection.bbox.size.y),
        )

    def bbox_jump_is_safe(self, detection):
        current = self.bbox_tuple(detection)
        if self.bound_bbox is None or self.max_bbox_jump_ratio <= 0.0:
            self.bound_bbox = current
            return True
        dx, dy = current[0] - self.bound_bbox[0], current[1] - self.bound_bbox[1]
        previous_scale = max(
            math.hypot(self.bound_bbox[2], self.bound_bbox[3]), 1.0)
        size_ratio = max(
            current[2] / max(self.bound_bbox[2], 1.0),
            self.bound_bbox[2] / max(current[2], 1.0),
            current[3] / max(self.bound_bbox[3], 1.0),
            self.bound_bbox[3] / max(current[3], 1.0),
        )
        safe = (
            math.hypot(dx, dy) / previous_scale <= self.max_bbox_jump_ratio
            and size_ratio <= 1.0 + self.max_bbox_jump_ratio)
        if safe:
            self.bound_bbox = current
        return safe

    def detection_header_is_current(self, header, now_ros):
        if (header.stamp == rospy.Time(0)
                or header.frame_id != self.detection_frame):
            return False
        age = (now_ros - header.stamp).to_sec()
        if not -self.future_stamp_tolerance <= age <= self.detection_timeout:
            return False
        if (self.last_detection_stamp != rospy.Time(0)
                and header.stamp <= self.last_detection_stamp):
            return False
        return True

    def on_detections(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if not self.detection_header_is_current(message.header, now_ros):
                return
            self.last_detection_header = copy.deepcopy(message.header)
            self.last_detection_stamp = message.header.stamp
            self.last_detection_received_mono = now_mono

            detections = {}
            for detection in message.detections:
                if not self.accepted_detection(detection):
                    continue
                detector_id = str(detection.id).strip()
                previous = detections.get(detector_id)
                if previous is None or detection.score > previous.score:
                    detections[detector_id] = detection

            self.cache_detection_locked(message.header, detections, now_mono)

            if self.state in (TargetSession.STATE_IDLE,
                              TargetSession.STATE_LOCK_PENDING):
                self.handle_lock_candidates_locked(detections, now_mono)
            elif self.state == TargetSession.STATE_REIDENTIFYING:
                self.handle_reidentifying_detections_locked(
                    detections, now_ros, now_mono)
            elif self.state in self.ACTIVE_STATES:
                self.handle_bound_detection_locked(detections, now_ros, now_mono)
            self.publish_snapshot_locked(now_ros, now_mono)

    def handle_reidentifying_detections_locked(
            self, _detections, now_ros, now_mono):
        # Detector IDs have no authority in this state.  Detection frames are
        # cached above solely so a ReID result can be tied to an exact frame.
        self.detection_present = False
        self.pose_valid = False
        self.current_gesture = TargetSession.GESTURE_NONE
        self.update_reidentifying_locked(now_ros, now_mono)

    def handle_lock_candidates_locked(self, detections, now_mono):
        candidates = []
        observations = []
        for detector_id, detection in detections.items():
            if float(detection.score) < self.min_person_confidence:
                continue
            gesture, confidence, pose_valid = self.classify_gesture(detection)
            observations.append(
                (detector_id, gesture, confidence, pose_valid))
            if pose_valid and gesture in (
                    TargetSession.GESTURE_LEFT_ONLY,
                    TargetSession.GESTURE_RIGHT_ONLY):
                candidates.append((detector_id, detection, gesture, confidence))

        self.detection_present = bool(detections)
        if len(candidates) > 1:
            self.reset_gesture_locked()
            self.current_gesture = TargetSession.GESTURE_AMBIGUOUS
            self.transition_locked(
                TargetSession.STATE_LOCK_PENDING, "multiple_lock_gestures")
            return
        if not candidates:
            if (self.candidate_last_seen_mono is not None
                    and now_mono - self.candidate_last_seen_mono
                    <= self.gesture_gap_timeout):
                return
            self.reset_gesture_locked()
            if len(observations) == 1:
                _, gesture, confidence, pose_valid = observations[0]
                self.current_gesture = gesture
                self.gesture_confidence = confidence
                self.pose_valid = pose_valid
            self.transition_locked(TargetSession.STATE_IDLE, "waiting_for_lock_gesture")
            return

        detector_id, detection, gesture, confidence = candidates[0]
        continuing = (
            detector_id == self.candidate_tracker_id
            and gesture == self.candidate_gesture
            and self.candidate_last_seen_mono is not None
            and now_mono - self.candidate_last_seen_mono <= self.gesture_gap_timeout
        )
        if not continuing:
            self.candidate_tracker_id = detector_id
            self.candidate_gesture = gesture
            self.candidate_started_mono = now_mono
            self.gesture_frames = 0
        self.candidate_last_seen_mono = now_mono
        self.gesture_frames += 1
        self.gesture_duration = max(
            0.0, now_mono - (self.candidate_started_mono or now_mono))
        self.gesture_confidence = confidence
        self.current_gesture = gesture
        self.pose_valid = True
        self.transition_locked(TargetSession.STATE_LOCK_PENDING, "confirming_lock_gesture")
        if (self.gesture_frames >= self.min_frames
                and self.gesture_duration >= self.lock_confirm_time):
            self.acquire_locked(detector_id, detection, now_mono)

    def acquire_locked(self, detector_id, detection, now_mono):
        self.session_sequence = self.next_uint32(self.session_sequence)
        self.session_id = self.session_sequence
        self.tracker_id = detector_id
        self.session_started_mono = now_mono
        self.bound_last_seen_mono = now_mono
        self.locked_at_mono = now_mono
        self.bound_bbox = self.bbox_tuple(detection)
        self.bound_detection_stamp = self.last_detection_stamp
        self.visual_candidate = None
        self.visual_candidate_received_mono = None
        self.last_candidate_stamp = rospy.Time(0)
        self.last_candidate_position = None
        self.relink_candidate_barrier_stamp = rospy.Time(0)
        self.latest_reid_result = None
        self.latest_reid_result_received_mono = None
        self.last_reid_result_stamp = rospy.Time(0)
        self.reid_detection_cache.clear()
        self.reset_reid_search_locked(clear_backend=True)
        self.reset_gesture_locked()
        self.detection_present = True
        self.pose_valid = True
        self.transition_locked(TargetSession.STATE_LOCKED, "gesture_lock_confirmed")

    def handle_bound_detection_locked(self, detections, now_ros, now_mono):
        detection = detections.get(self.tracker_id)
        if detection is None:
            self.detection_present = False
            self.pose_valid = False
            self.current_gesture = TargetSession.GESTURE_NONE
            if self.state == TargetSession.STATE_UNLOCK_PENDING:
                self.update_unlock_pending_locked(now_ros, now_mono)
            else:
                self.update_loss_locked(now_ros, now_mono)
            return
        if not self.bbox_jump_is_safe(detection):
            self.release_locked("target_bbox_jump", now_ros, now_mono)
            return

        self.bound_last_seen_mono = now_mono
        self.bound_detection_stamp = self.last_detection_stamp
        self.detection_present = True
        if float(detection.score) >= self.min_person_confidence:
            gesture, confidence, pose_valid = self.classify_gesture(detection)
        else:
            gesture = TargetSession.GESTURE_NONE
            confidence = 0.0
            pose_valid = False
        self.current_gesture = gesture
        self.gesture_confidence = confidence
        self.pose_valid = pose_valid
        if self.state == TargetSession.STATE_COASTING:
            self.transition_locked(TargetSession.STATE_LOCKED, "target_recovered")

        unlock_allowed = (
            self.locked_at_mono is not None
            and now_mono - self.locked_at_mono >= self.lock_cooldown)
        if pose_valid and gesture == TargetSession.GESTURE_BOTH and unlock_allowed:
            continuing = (
                self.state == TargetSession.STATE_UNLOCK_PENDING
                and self.candidate_last_seen_mono is not None
                and now_mono - self.candidate_last_seen_mono
                <= self.gesture_gap_timeout)
            if not continuing:
                self.candidate_started_mono = now_mono
                self.gesture_frames = 0
            self.candidate_last_seen_mono = now_mono
            self.gesture_frames += 1
            self.gesture_duration = max(
                0.0, now_mono - (self.candidate_started_mono or now_mono))
            self.transition_locked(
                TargetSession.STATE_UNLOCK_PENDING,
                "confirming_unlock_gesture")
            if (self.gesture_frames >= self.min_frames
                    and self.gesture_duration >= self.unlock_confirm_time):
                self.release_locked("gesture_unlock_confirmed", now_ros, now_mono)
            return

        if self.state == TargetSession.STATE_UNLOCK_PENDING:
            if (pose_valid
                    and self.candidate_last_seen_mono is not None
                    and now_mono - self.candidate_last_seen_mono
                    > self.gesture_gap_timeout):
                self.transition_locked(TargetSession.STATE_LOCKED, "unlock_gesture_cancelled")
                self.gesture_frames = 0
                self.gesture_duration = 0.0
                self.candidate_started_mono = None
                self.candidate_last_seen_mono = None
            else:
                self.update_unlock_pending_locked(now_ros, now_mono)

    def update_unlock_pending_locked(self, now_ros, now_mono):
        # Once an unlock gesture has revoked motion, missing detections or pose
        # data can never turn it into COASTING (which permits limited motion).
        # A clearly observed non-both pose may cancel the gesture above;
        # otherwise remain stopped and eventually release fail-closed.
        bound_age = (
            now_mono - self.bound_last_seen_mono
            if self.bound_last_seen_mono is not None else float("inf"))
        gesture_age = (
            now_mono - self.candidate_last_seen_mono
            if self.candidate_last_seen_mono is not None else float("inf"))
        if (bound_age > self.target_hard_timeout
                or gesture_age > self.target_hard_timeout):
            self.release_locked(
                "unlock_confirmation_lost", now_ros, now_mono)

    def update_loss_locked(self, now_ros, now_mono):
        if self.bound_last_seen_mono is None:
            self.release_locked("target_never_seen", now_ros, now_mono)
            return
        age = now_mono - self.bound_last_seen_mono
        if age > self.target_hard_timeout:
            if self.reid_gallery_is_ready_locked(now_ros, now_mono):
                self.enter_reidentifying_locked(now_ros, now_mono)
            else:
                self.release_locked("target_hard_timeout", now_ros, now_mono)
        elif age > self.target_grace_timeout:
            self.transition_locked(TargetSession.STATE_COASTING, "target_temporarily_lost")

    def reid_gallery_is_ready_locked(self, now_ros, now_mono):
        result = self.latest_reid_result
        if not self.reid_enabled or result is None:
            return False
        if self.latest_reid_result_received_mono is None:
            return False
        receipt_age = now_mono - self.latest_reid_result_received_mono
        stamp_age = (now_ros - result.header.stamp).to_sec()
        return (
            0.0 <= receipt_age <= self.reid_result_timeout
            and -self.future_stamp_tolerance
            <= stamp_age <= self.reid_result_timeout
            and result.reid_epoch != 0
            and result.manager_epoch == self.manager_epoch
            and result.session_id == self.session_id
            and result.session_revision == self.revision
            and result.gallery_revision != 0
            and result.enrolled_tracker_id == self.tracker_id
            and bool(str(result.model_fingerprint).strip())
            and result.healthy
            and result.gallery_ready
            and result.gallery_size > 0)

    def enter_reidentifying_locked(self, now_ros, now_mono):
        result = self.latest_reid_result
        # Revoke target output before publishing the new lifecycle state.
        self.visual_candidate = None
        self.visual_candidate_received_mono = None
        self.last_candidate_stamp = rospy.Time(0)
        self.last_candidate_position = None
        self.target_publisher.publish(self.invalid_target_locked(now_ros))
        self.bound_bbox = None
        self.detection_present = False
        self.pose_valid = False
        self.current_gesture = TargetSession.GESTURE_NONE
        self.reid_epoch = int(result.reid_epoch)
        self.reid_gallery_revision = int(result.gallery_revision)
        self.reid_gallery_size = int(result.gallery_size)
        self.reid_model_fingerprint = str(result.model_fingerprint)
        self.reid_gallery_ready = True
        self.reid_search_started_mono = now_mono
        # Results from before the search state can be delayed in ROS queues.
        # Start a fresh detection domain: every ReID source frame must be
        # strictly newer than the last frame accepted at this transition.
        self.reid_search_detection_barrier_stamp = self.last_detection_stamp
        self.last_reid_detection_stamp = rospy.Time(0)
        self.reid_detection_cache.clear()
        self.reid_last_valid_result_mono = None
        self.reset_reid_candidate_locked()
        self.transition_locked(
            TargetSession.STATE_REIDENTIFYING, "reid_waiting_for_backend")

    def update_reidentifying_locked(self, now_ros, now_mono):
        if self.state != TargetSession.STATE_REIDENTIFYING:
            return
        if (self.reid_search_started_mono is None
                or now_mono - self.reid_search_started_mono
                > self.reid_search_timeout):
            self.release_locked("reid_search_timeout", now_ros, now_mono)
            return
        freshness_origin = (
            self.reid_last_valid_result_mono
            if self.reid_last_valid_result_mono is not None
            else self.reid_search_started_mono)
        if (freshness_origin is None
                or now_mono - freshness_origin > self.reid_result_timeout):
            self.release_locked("reid_backend_stale", now_ros, now_mono)
            return

    def reid_result_envelope_locked(
            self, result, now_ros, now_mono, enforce_backend_binding=True):
        if not self.reid_enabled or self.state not in self.ACTIVE_STATES:
            return None
        if (result.header.stamp == rospy.Time(0)
                or result.header.frame_id != self.detection_frame
                or result.detection_header.stamp == rospy.Time(0)
                or result.detection_header.frame_id != self.detection_frame):
            return None
        if (self.state == TargetSession.STATE_REIDENTIFYING
                and (self.reid_search_detection_barrier_stamp
                     == rospy.Time(0)
                     or result.detection_header.stamp
                     <= self.reid_search_detection_barrier_stamp
                     or (self.last_reid_detection_stamp != rospy.Time(0)
                         and result.detection_header.stamp
                         <= self.last_reid_detection_stamp))):
            return None
        result_age = (now_ros - result.header.stamp).to_sec()
        source_skew = (
            result.header.stamp - result.detection_header.stamp).to_sec()
        if (not -self.future_stamp_tolerance
                <= result_age <= self.reid_result_timeout
                or not -self.future_stamp_tolerance
                <= source_skew <= self.reid_max_result_detection_skew
                or (self.last_reid_result_stamp != rospy.Time(0)
                    and result.header.stamp <= self.last_reid_result_stamp)):
            return None
        cached_detections = self.cached_detection_ids_locked(
            result.detection_header, now_mono)
        if cached_detections is None:
            return None
        if (result.reid_epoch == 0
                or result.manager_epoch != self.manager_epoch
                or self.session_id == 0
                or result.session_id != self.session_id
                or result.session_revision != self.revision
                or not str(result.model_fingerprint).strip()):
            return None
        if (enforce_backend_binding
                and result.enrolled_tracker_id != self.tracker_id):
            return None

        seen_ids = set()
        for candidate in result.candidates:
            tracker_id = str(candidate.tracker_id).strip()
            similarity = float(candidate.similarity)
            quality = float(candidate.quality)
            if (not tracker_id
                    or tracker_id in seen_ids
                    or tracker_id not in cached_detections
                    or not math.isfinite(similarity)
                    or not -1.0 <= similarity <= 1.0
                    or not math.isfinite(quality)
                    or not 0.0 <= quality <= 1.0):
                return None
            seen_ids.add(tracker_id)
        return cached_detections

    def reid_backend_changed_locked(self, result):
        return (
            self.state == TargetSession.STATE_REIDENTIFYING
            and result.manager_epoch == self.manager_epoch
            and result.session_id == self.session_id
            and result.session_revision == self.revision
            and (
                result.reid_epoch != self.reid_epoch
                or result.gallery_revision != self.reid_gallery_revision
                or result.gallery_size != self.reid_gallery_size
                or str(result.model_fingerprint)
                != self.reid_model_fingerprint
                or result.enrolled_tracker_id != self.tracker_id))

    def on_reid_result(self, result):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if not self.reid_enabled:
                return
            cached_detections = self.reid_result_envelope_locked(
                result, now_ros, now_mono,
                enforce_backend_binding=(
                    self.state != TargetSession.STATE_REIDENTIFYING))
            if cached_detections is None:
                rospy.logwarn_throttle(
                    5.0, "Rejected unbound or malformed ReID result")
                return
            if self.state == TargetSession.STATE_REIDENTIFYING:
                # This source-frame watermark is independent of candidate
                # quality and match acceptance.  Empty, low-quality, and
                # below-threshold results still prevent later source replay.
                self.last_reid_detection_stamp = (
                    result.detection_header.stamp)
            # Once a search starts, a backend generation, model, gallery, or
            # enrollment change destroys the identity proof.  Fail closed
            # instead of silently accepting a newly initialized backend.
            if self.reid_backend_changed_locked(result):
                self.release_locked(
                    "reid_backend_or_gallery_changed", now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)
                return

            self.last_reid_result_stamp = result.header.stamp
            self.latest_reid_result = copy.deepcopy(result)
            self.latest_reid_result_received_mono = now_mono
            if self.state != TargetSession.STATE_REIDENTIFYING:
                self.reid_epoch = int(result.reid_epoch)
                self.reid_gallery_revision = int(result.gallery_revision)
                self.reid_gallery_size = int(result.gallery_size)
                self.reid_model_fingerprint = str(result.model_fingerprint)
                self.reid_gallery_ready = bool(
                    result.healthy and result.gallery_ready
                    and result.gallery_revision != 0
                    and result.gallery_size > 0)
                self.publish_snapshot_locked(now_ros, now_mono)
                return

            self.reid_last_valid_result_mono = now_mono
            if (not result.healthy or not result.gallery_ready
                    or result.gallery_size == 0):
                self.release_locked("reid_backend_unhealthy", now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)
                return
            self.reid_gallery_ready = True
            self.handle_reid_candidates_locked(
                result, cached_detections, now_ros, now_mono)
            self.publish_snapshot_locked(now_ros, now_mono)

    def handle_reid_candidates_locked(
            self, result, cached_detections, now_ros, now_mono):
        # Quality is an eligibility gate, not merely another ranking signal.
        # In particular, a low-quality runner-up must not turn one trustworthy
        # sample into the less strict multi-candidate decision path.
        candidates = sorted(
            (candidate for candidate in result.candidates
             if float(candidate.quality) >= self.reid_min_quality),
            key=lambda candidate: float(candidate.similarity),
            reverse=True)
        if not candidates:
            self.reset_reid_candidate_locked()
            self.detail = (
                "reid_candidate_low_quality"
                if result.candidates else "reid_searching")
            return

        top = candidates[0]
        top_id = str(top.tracker_id).strip()
        similarity = float(top.similarity)
        margin = (
            similarity - float(candidates[1].similarity)
            if len(candidates) > 1 else 0.0)
        source_stamp = result.detection_header.stamp
        if (self.reid_candidate_detection_stamp != rospy.Time(0)
                and source_stamp <= self.reid_candidate_detection_stamp):
            self.detail = "reid_duplicate_candidate_frame"
            return
        previous_id = self.reid_candidate_tracker_id
        self.reid_candidate_tracker_id = top_id
        self.reid_candidate_similarity = similarity
        self.reid_candidate_margin = margin

        if len(candidates) == 1:
            score_accepted = similarity >= self.reid_single_candidate_threshold
        else:
            score_accepted = (
                similarity >= self.reid_match_threshold
                and margin >= self.reid_margin_threshold)
        if not score_accepted:
            self.reid_candidate_frames = 0
            self.reid_candidate_started_stamp = rospy.Time(0)
            self.reid_candidate_detection_stamp = rospy.Time(0)
            self.detail = "reid_candidate_below_threshold"
            return

        continuing = (
            top_id == previous_id
            and self.reid_candidate_detection_stamp != rospy.Time(0)
            and (source_stamp - self.reid_candidate_detection_stamp).to_sec()
            <= self.reid_candidate_gap_timeout)
        if not continuing:
            self.reid_candidate_started_stamp = source_stamp
            self.reid_candidate_frames = 0
        self.reid_candidate_tracker_id = top_id
        self.reid_candidate_detection_stamp = source_stamp
        self.reid_candidate_frames = min(
            self.reid_candidate_frames + 1, UINT32_MAX)
        duration = max(
            0.0,
            (source_stamp - self.reid_candidate_started_stamp).to_sec())
        self.detail = "reid_confirming_candidate"
        if (self.reid_candidate_frames >= self.reid_confirm_frames
                and duration >= self.reid_confirm_time):
            if self.reid_auto_relink:
                self.relink_locked(
                    top_id, cached_detections[top_id], result,
                    now_ros, now_mono)
            else:
                self.detail = "reid_candidate_confirmed_auto_relink_disabled"

    def relink_locked(
            self, tracker_id, cached_bbox, result, now_ros, now_mono):
        # Publish a stop barrier before atomically changing the authorized
        # tracker binding.  A fresh visual candidate is required afterwards.
        self.target_publisher.publish(self.invalid_target_locked(now_ros))
        self.visual_candidate = None
        self.visual_candidate_received_mono = None
        self.last_candidate_stamp = rospy.Time(0)
        self.last_candidate_position = None
        # session_id intentionally survives a ReID relink, so it cannot by
        # itself distinguish already queued TrackedTarget messages belonging
        # to the old tracker binding.  Require a target derived strictly after
        # this exact ReID source frame before restoring motion authority.
        self.relink_candidate_barrier_stamp = result.detection_header.stamp
        previous_tracker_id = self.tracker_id
        self.tracker_id = str(tracker_id)
        # The old track's bbox is discarded.  Continuity starts from the bbox
        # belonging to the exact source detection accepted above.
        self.bound_bbox = tuple(cached_bbox)
        self.bound_last_seen_mono = now_mono
        self.bound_detection_stamp = result.detection_header.stamp
        self.detection_present = True
        self.pose_valid = False
        self.current_gesture = TargetSession.GESTURE_NONE
        self.reset_reid_search_locked(clear_backend=False)
        detail = (
            "reid_same_tracker_recovered"
            if self.tracker_id == previous_tracker_id
            else "reid_relink_confirmed")
        self.transition_locked(TargetSession.STATE_LOCKED, detail)

    def on_visual_candidate(self, target):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.state == TargetSession.STATE_REIDENTIFYING:
                self.visual_candidate = None
                self.visual_candidate_received_mono = None
                self.publish_snapshot_locked(now_ros, now_mono)
                return
            # A candidate from an old session can never replace the current one.
            if self.session_id == 0 or target.track_id != self.session_id:
                return
            stamp_age = (
                (now_ros - target.header.stamp).to_sec()
                if target.header.stamp != rospy.Time(0) else float("inf"))
            stamp_ordered = (
                self.last_candidate_stamp == rospy.Time(0)
                or target.header.stamp >= self.last_candidate_stamp)
            relink_barrier_passed = (
                self.relink_candidate_barrier_stamp == rospy.Time(0)
                or target.header.stamp
                > self.relink_candidate_barrier_stamp)
            envelope_valid = (
                target.header.frame_id == self.base_frame
                and -self.future_stamp_tolerance
                <= stamp_age <= self.target_timeout
                and target.source == TrackedTarget.SOURCE_VISUAL_RANGE
                and stamp_ordered
                and relink_barrier_passed)
            if not envelope_valid:
                self.visual_candidate = None
                self.visual_candidate_received_mono = None
                self.publish_snapshot_locked(now_ros, now_mono)
                return
            if target.valid:
                position = (
                    float(target.pose.position.x),
                    float(target.pose.position.y),
                    float(target.pose.position.z),
                )
                stamp_bound = (
                    self.bound_detection_stamp != rospy.Time(0)
                    and target.header.stamp <= self.bound_detection_stamp)
                jump_safe = (
                    self.last_candidate_position is None
                    or self.max_target_jump <= 0.0
                    or math.sqrt(sum(
                        (position[index] - self.last_candidate_position[index]) ** 2
                        for index in range(3))) <= self.max_target_jump)
                basic_valid = (
                    target.state in (
                        TrackedTarget.STATE_TRACKED,
                        TrackedTarget.STATE_COASTING)
                    and self.finite_target(target)
                    and float(target.confidence) >= self.min_motion_confidence
                    and float(target.position_variance)
                    <= self.max_position_variance
                    and stamp_bound and jump_safe)
                if not basic_valid:
                    self.visual_candidate = None
                    self.visual_candidate_received_mono = None
                    self.publish_snapshot_locked(now_ros, now_mono)
                    return
                self.last_candidate_position = position
                # Only a fully validated, fresh target may retire the relink
                # barrier.  Invalid heartbeats never restore authority.
                self.relink_candidate_barrier_stamp = rospy.Time(0)
            self.last_candidate_stamp = target.header.stamp
            self.visual_candidate = copy.deepcopy(target)
            self.visual_candidate_received_mono = now_mono
            self.publish_snapshot_locked(now_ros, now_mono)

    @staticmethod
    def finite_target(target):
        values = (
            target.pose.position.x,
            target.pose.position.y,
            target.pose.position.z,
            target.pose.orientation.x,
            target.pose.orientation.y,
            target.pose.orientation.z,
            target.pose.orientation.w,
            target.confidence,
        )
        variance = float(target.position_variance)
        orientation_norm = math.sqrt(sum(
            float(value) * float(value)
            for value in (
                target.pose.orientation.x,
                target.pose.orientation.y,
                target.pose.orientation.z,
                target.pose.orientation.w,
            )))
        return (all(math.isfinite(float(value)) for value in values)
                and 0.0 <= float(target.confidence) <= 1.0
                and math.isfinite(variance) and variance >= 0.0
                and abs(orientation_norm - 1.0) <= 0.10)

    def candidate_is_authorized_locked(self, now_ros, now_mono):
        target = self.visual_candidate
        if self.state not in self.MOTION_STATES or target is None:
            return False
        if self.visual_candidate_received_mono is None:
            return False
        receipt_age = now_mono - self.visual_candidate_received_mono
        if not 0.0 <= receipt_age <= self.target_timeout:
            return False
        if target.header.stamp == rospy.Time(0):
            return False
        stamp_age = (now_ros - target.header.stamp).to_sec()
        return (
            -self.future_stamp_tolerance <= stamp_age <= self.target_timeout
            and target.header.frame_id == self.base_frame
            and target.track_id == self.session_id
            and target.source == TrackedTarget.SOURCE_VISUAL_RANGE
            and target.valid
            and target.state in (
                TrackedTarget.STATE_TRACKED, TrackedTarget.STATE_COASTING)
            and self.finite_target(target)
            and float(target.confidence) >= self.min_motion_confidence
            and float(target.position_variance) <= self.max_position_variance
        )

    def invalid_target_locked(self, now_ros):
        target = TrackedTarget()
        target.header.stamp = now_ros
        target.header.frame_id = self.base_frame
        target.track_id = self.session_id
        target.pose.orientation.w = 1.0
        target.state = TrackedTarget.STATE_NONE
        target.source = TrackedTarget.SOURCE_VISUAL_RANGE
        target.valid = False
        target.position_variance = float("inf")
        return target

    def release_locked(self, reason, now_ros, now_mono):
        if self.state == TargetSession.STATE_RELEASED:
            return
        released_session = self.session_id
        self.last_released_session = released_session
        self.transition_locked(TargetSession.STATE_RELEASED, reason)
        self.last_release_revision = self.revision
        self.terminal_until_mono = now_mono + self.terminal_hold
        self.detection_present = False
        self.pose_valid = False
        self.current_gesture = TargetSession.GESTURE_NONE
        self.visual_candidate = None
        self.visual_candidate_received_mono = None
        self.last_candidate_stamp = rospy.Time(0)
        self.last_candidate_position = None
        self.relink_candidate_barrier_stamp = rospy.Time(0)
        self.latest_reid_result = None
        self.latest_reid_result_received_mono = None
        self.last_reid_result_stamp = rospy.Time(0)
        self.reid_detection_cache.clear()
        self.reset_reid_search_locked(clear_backend=True)
        self.target_publisher.publish(self.invalid_target_locked(now_ros))

    def reset_to_idle_locked(self):
        self.session_id = 0
        self.tracker_id = ""
        self.session_started_mono = None
        self.bound_last_seen_mono = None
        self.bound_bbox = None
        self.bound_detection_stamp = rospy.Time(0)
        self.locked_at_mono = None
        self.terminal_until_mono = None
        self.visual_candidate = None
        self.visual_candidate_received_mono = None
        self.last_candidate_stamp = rospy.Time(0)
        self.last_candidate_position = None
        self.relink_candidate_barrier_stamp = rospy.Time(0)
        self.latest_reid_result = None
        self.latest_reid_result_received_mono = None
        self.last_reid_result_stamp = rospy.Time(0)
        self.reid_detection_cache.clear()
        self.reset_reid_search_locked(clear_backend=True)
        self.detection_present = False
        self.reset_gesture_locked()
        self.transition_locked(TargetSession.STATE_IDLE, "waiting_for_lock_gesture")

    def release_session(self, request):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        requested = int(request.session_id)
        with self.lock:
            if ((self.state == TargetSession.STATE_RELEASED
                 and requested == self.session_id)
                    or (requested != 0
                        and requested == self.last_released_session)):
                return ReleaseTargetSessionResponse(
                    True, self.last_release_revision, "session already released")
            if self.state not in self.ACTIVE_STATES:
                return ReleaseTargetSessionResponse(
                    False, self.revision, "no active target session")
            if requested == 0 or requested != self.session_id:
                return ReleaseTargetSessionResponse(
                    False, self.revision, "session_id does not match active session")
            reason = str(request.reason).strip() or "operator_release"
            self.release_locked(reason, now_ros, now_mono)
            self.publish_snapshot_locked(now_ros, now_mono)
            return ReleaseTargetSessionResponse(
                True, self.revision, "target session released")

    def build_session_locked(self, now_ros, now_mono):
        message = TargetSession()
        message.header.stamp = now_ros
        message.detection_header = copy.deepcopy(self.last_detection_header)
        message.manager_epoch = self.manager_epoch
        message.revision = self.revision
        message.session_id = self.session_id
        message.active = self.state in self.ACTIVE_STATES
        message.state = self.state
        message.state_name = self.STATE_NAMES.get(self.state, "UNKNOWN")
        message.tracker_id = self.tracker_id
        message.candidate_tracker_id = self.candidate_tracker_id
        message.detection_present = self.detection_present
        message.pose_valid = self.pose_valid
        message.gesture = self.current_gesture
        message.gesture_confidence = self.gesture_confidence
        message.gesture_frames = self.gesture_frames
        message.gesture_duration = self.gesture_duration
        if self.session_started_mono is not None:
            message.session_duration = max(0.0, now_mono - self.session_started_mono)
        message.reid_epoch = self.reid_epoch
        message.reid_gallery_revision = self.reid_gallery_revision
        message.reid_model_fingerprint = self.reid_model_fingerprint
        message.reid_gallery_ready = self.reid_gallery_ready
        message.reid_candidate_tracker_id = self.reid_candidate_tracker_id
        message.reid_candidate_similarity = self.reid_candidate_similarity
        message.reid_candidate_margin = self.reid_candidate_margin
        message.reid_candidate_frames = self.reid_candidate_frames
        message.detail = self.detail
        return message

    def publish_snapshot_locked(self, now_ros, now_mono):
        self.session_publisher.publish(self.build_session_locked(now_ros, now_mono))
        if self.candidate_is_authorized_locked(now_ros, now_mono):
            target = copy.deepcopy(self.visual_candidate)
            self.target_publisher.publish(target)
            transform = TransformStamped()
            transform.header = target.header
            transform.child_frame_id = self.authorized_target_frame
            transform.transform.translation.x = target.pose.position.x
            transform.transform.translation.y = target.pose.position.y
            transform.transform.translation.z = target.pose.position.z
            transform.transform.rotation = target.pose.orientation
            self.broadcaster.sendTransform(transform)
        else:
            self.target_publisher.publish(self.invalid_target_locked(now_ros))

    def on_timer(self, _event):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.state == TargetSession.STATE_LOCK_PENDING:
                if (self.candidate_last_seen_mono is None
                        or now_mono - self.candidate_last_seen_mono
                        > self.gesture_gap_timeout):
                    self.reset_gesture_locked()
                    self.transition_locked(
                        TargetSession.STATE_IDLE, "lock_gesture_timeout")
            elif self.state == TargetSession.STATE_UNLOCK_PENDING:
                self.update_unlock_pending_locked(now_ros, now_mono)
            elif self.state == TargetSession.STATE_REIDENTIFYING:
                self.update_reidentifying_locked(now_ros, now_mono)
            elif self.state in self.ACTIVE_STATES:
                self.update_loss_locked(now_ros, now_mono)
            elif (self.state == TargetSession.STATE_RELEASED
                  and self.terminal_until_mono is not None
                  and now_mono >= self.terminal_until_mono):
                self.reset_to_idle_locked()
            self.publish_snapshot_locked(now_ros, now_mono)

    def shutdown(self):
        self.timer.shutdown()
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.state in self.ACTIVE_STATES:
                self.release_locked("manager_shutdown", now_ros, now_mono)
            self.publish_snapshot_locked(now_ros, now_mono)


def main():
    rospy.init_node("target_session_manager_node")
    TargetSessionManager()
    rospy.spin()


if __name__ == "__main__":
    main()
