#!/usr/bin/env python3
"""Fail-closed person ReID proposal backend.

This node is deliberately outside the motion-authority path.  Its only output
is ``ReidResult``; it never arms the controller and never publishes a target or
velocity.  An image/detection pair is processed only when both messages carry
the same source stamp and frame ID; their publisher-local Header.seq values may
legitimately differ.  The target-session authority must then acknowledge the
DetectionArray's complete Header before that frame can be processed.
"""

import copy
import hashlib
import math
import os
import secrets
import threading
import time
from collections import OrderedDict, deque

import cv2
import message_filters
import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from yolo_msgs.msg import DetectionArray

from hand_up_follow.msg import ReidCandidate, ReidResult, TargetSession


UINT32_MAX = 4294967295
DEFAULT_MODEL_NAME = "osnet_x0_25_msmt17_n1_256x128_opset12.onnx"


def _nonzero_uint64(value):
    value = int(value)
    if value <= 0 or value > 0xFFFFFFFFFFFFFFFF:
        raise ValueError("epoch must be a non-zero uint64")
    return value


def _strict_bool(name, value):
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        lowered = value.strip().lower()
        if lowered in ("true", "1", "yes", "on"):
            return True
        if lowered in ("false", "0", "no", "off"):
            return False
    raise rospy.ROSInitException("%s must be a boolean" % name)


def _sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        while True:
            chunk = stream.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def _l2_normalize(vector, expected_dim=0):
    vector = np.asarray(vector, dtype=np.float32).reshape(-1)
    if expected_dim and vector.size != expected_dim:
        raise RuntimeError(
            "embedding dimension %d does not match expected %d"
            % (vector.size, expected_dim))
    if vector.size == 0 or not np.all(np.isfinite(vector)):
        raise RuntimeError("embedding is empty or non-finite")
    norm = float(np.linalg.norm(vector))
    if not math.isfinite(norm) or norm <= 1.0e-12:
        raise RuntimeError("embedding L2 norm is invalid")
    normalized = vector / norm
    if not np.all(np.isfinite(normalized)):
        raise RuntimeError("normalized embedding is non-finite")
    return np.ascontiguousarray(normalized, dtype=np.float32)


class DisabledExtractor:
    """A live but permanently unhealthy fail-closed backend."""

    healthy = False
    model_fingerprint = "disabled:no-model"
    detail = "backend_disabled"
    embedding_dim = 0

    def extract(self, _crop_bgr):
        raise RuntimeError(self.detail)


class FaultedExtractor(DisabledExtractor):
    def __init__(self, detail, fingerprint="unavailable:no-model"):
        self.detail = str(detail)
        self.model_fingerprint = str(fingerprint)


class OpenCvDnnExtractor:
    """Static-batch OSNet x0.25 ONNX inference using OpenCV-DNN CPU."""

    def __init__(self, model_path, expected_sha256="", input_name="images",
                 output_name="embeddings", input_height=256,
                 input_width=128, embedding_dim=512):
        self.model_path = os.path.realpath(os.path.expanduser(model_path))
        self.input_name = str(input_name).strip()
        self.output_name = str(output_name).strip()
        self.input_height = int(input_height)
        self.input_width = int(input_width)
        self.embedding_dim = int(embedding_dim)
        if self.input_height <= 0 or self.input_width <= 0:
            raise ValueError("model input dimensions must be positive")
        if self.embedding_dim < 0:
            raise ValueError("embedding_dim must be non-negative")
        if not os.path.isfile(self.model_path):
            raise FileNotFoundError("ONNX model not found: %s" % self.model_path)
        actual_sha256 = _sha256_file(self.model_path)
        expected = str(expected_sha256).strip().lower()
        if expected.startswith("sha256:"):
            expected = expected[7:]
        if not expected:
            raise ValueError(
                "expected_model_sha256 is required for opencv_dnn")
        if (len(expected) != 64
                or any(char not in "0123456789abcdef"
                       for char in expected)):
            raise ValueError("expected_model_sha256 must be 64 hexadecimal chars")
        if actual_sha256 != expected:
            raise RuntimeError(
                "ONNX SHA256 mismatch (expected %s, got %s)"
                % (expected, actual_sha256))
        self.model_fingerprint = "sha256:%s" % actual_sha256
        self.net = cv2.dnn.readNetFromONNX(self.model_path)
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        self.healthy = True
        self.detail = "opencv_dnn_ready"

    def extract(self, crop_bgr):
        if (not isinstance(crop_bgr, np.ndarray) or crop_bgr.ndim != 3
                or crop_bgr.shape[2] != 3 or crop_bgr.size == 0):
            raise RuntimeError("OSNet crop must be a non-empty BGR image")
        resized = cv2.resize(
            crop_bgr, (self.input_width, self.input_height),
            interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32)
        rgb *= 1.0 / 255.0
        rgb -= np.asarray((0.485, 0.456, 0.406), dtype=np.float32)
        rgb /= np.asarray((0.229, 0.224, 0.225), dtype=np.float32)
        blob = np.ascontiguousarray(
            np.transpose(rgb, (2, 0, 1))[np.newaxis, ...],
            dtype=np.float32)
        if self.input_name:
            self.net.setInput(blob, self.input_name)
        else:
            self.net.setInput(blob)
        output = (
            self.net.forward(self.output_name)
            if self.output_name else self.net.forward())
        return _l2_normalize(output, self.embedding_dim)


class ReidBackendNode:
    ACTIVE_STATES = (
        TargetSession.STATE_LOCKED,
        TargetSession.STATE_UNLOCK_PENDING,
        TargetSession.STATE_COASTING,
        TargetSession.STATE_REIDENTIFYING,
    )
    ENROLL_STATES = (
        TargetSession.STATE_LOCKED,
        TargetSession.STATE_COASTING,
    )

    def __init__(self, extractor=None, epoch_factory=None):
        self.lock = threading.RLock()
        self.processing_lock = threading.Lock()
        self.bridge = CvBridge()
        self.backend_name = str(
            rospy.get_param("~backend", "disabled")).strip().lower()
        self.observe_only = _strict_bool(
            "~observe_only", rospy.get_param("~observe_only", True))
        self.target_class = str(rospy.get_param("~target_class", "person"))
        self.camera_frame = str(
            rospy.get_param("~camera_frame", "usb_cam")).strip()
        self.session_timeout = float(
            rospy.get_param("~session_timeout", 0.50))
        self.input_timeout = float(rospy.get_param("~input_timeout", 0.50))
        self.future_stamp_tolerance = float(
            rospy.get_param("~future_stamp_tolerance", 0.10))
        self.sync_queue_size = int(rospy.get_param("~sync_queue_size", 12))
        self.pending_cache_size = int(
            rospy.get_param("~pending_cache_size", 48))
        self.pending_cache_timeout = float(
            rospy.get_param("~pending_cache_timeout", 1.0))
        self.min_detection_confidence = float(
            rospy.get_param("~min_detection_confidence", 0.40))
        self.min_enrollment_quality = float(
            rospy.get_param("~min_enrollment_quality", 0.55))
        self.min_candidate_quality = float(
            rospy.get_param("~min_candidate_quality", 0.30))
        self.min_visible_fraction = float(
            rospy.get_param("~min_visible_fraction", 0.70))
        self.min_crop_width = int(rospy.get_param("~min_crop_width", 24))
        self.min_crop_height = int(rospy.get_param("~min_crop_height", 48))
        self.min_crop_area_ratio = float(
            rospy.get_param("~min_crop_area_ratio", 0.003))
        self.quality_reference_area_ratio = float(
            rospy.get_param("~quality_reference_area_ratio", 0.03))
        self.min_aspect_ratio = float(
            rospy.get_param("~min_aspect_ratio", 0.8))
        self.max_aspect_ratio = float(
            rospy.get_param("~max_aspect_ratio", 6.0))
        self.min_laplacian_variance = float(
            rospy.get_param("~min_laplacian_variance", 0.0))
        self.quality_blur_reference = float(
            rospy.get_param("~quality_blur_reference", 0.0))
        self.gallery_min_samples = int(
            rospy.get_param("~gallery_min_samples", 3))
        self.gallery_max_samples = int(
            rospy.get_param("~gallery_max_samples", 20))
        self.enrollment_min_interval = float(
            rospy.get_param("~enrollment_min_interval", 0.10))
        self.expected_embedding_dim = int(
            rospy.get_param("~embedding_dim", 512))
        self.max_candidates_per_frame = int(
            rospy.get_param("~max_candidates_per_frame", 4))

        numeric = (
            self.session_timeout, self.input_timeout,
            self.future_stamp_tolerance, self.pending_cache_timeout,
            self.min_detection_confidence, self.min_enrollment_quality,
            self.min_candidate_quality, self.min_visible_fraction,
            self.min_crop_area_ratio, self.quality_reference_area_ratio,
            self.min_aspect_ratio, self.max_aspect_ratio,
            self.min_laplacian_variance, self.quality_blur_reference,
            self.enrollment_min_interval,
        )
        if not all(math.isfinite(value) for value in numeric):
            raise rospy.ROSInitException("ReID numeric parameters must be finite")
        if not self.camera_frame:
            raise rospy.ROSInitException("~camera_frame must be non-empty")
        if self.backend_name not in ("disabled", "opencv_dnn"):
            raise rospy.ROSInitException(
                "~backend must be disabled or opencv_dnn")
        if (self.session_timeout <= 0.0 or self.input_timeout <= 0.0
                or self.future_stamp_tolerance < 0.0
                or self.pending_cache_timeout <= 0.0
                or self.sync_queue_size <= 0 or self.pending_cache_size <= 0):
            raise rospy.ROSInitException("invalid ReID timing/cache parameters")
        bounded = (
            self.min_detection_confidence, self.min_enrollment_quality,
            self.min_candidate_quality, self.min_visible_fraction)
        if not all(0.0 <= value <= 1.0 for value in bounded):
            raise rospy.ROSInitException("ReID confidence/quality gates must be in [0,1]")
        if (self.min_crop_width <= 0 or self.min_crop_height <= 0
                or self.min_crop_area_ratio <= 0.0
                or self.quality_reference_area_ratio <= 0.0
                or self.min_aspect_ratio <= 0.0
                or self.max_aspect_ratio < self.min_aspect_ratio
                or self.min_laplacian_variance < 0.0
                or self.quality_blur_reference < 0.0
                or self.gallery_min_samples <= 0
                or self.gallery_max_samples < self.gallery_min_samples
                or self.enrollment_min_interval < 0.0
                or self.expected_embedding_dim < 0
                or self.max_candidates_per_frame <= 0):
            raise rospy.ROSInitException("invalid ReID crop/gallery parameters")

        epoch_factory = epoch_factory or (lambda: secrets.randbits(64) or 1)
        try:
            self.reid_epoch = _nonzero_uint64(epoch_factory())
        except (TypeError, ValueError) as error:
            raise rospy.ROSInitException(str(error))

        self.extractor = extractor or self._create_extractor()
        self.backend_fault = ""
        self.pending = OrderedDict()
        self.processed = OrderedDict()
        self.latest_session = None
        self.latest_session_received_mono = None
        self.retired_manager_epochs = set()
        self.gallery = deque(maxlen=self.gallery_max_samples)
        self.gallery_centroid = None
        self.gallery_revision = 0
        self.enrolled_tracker_id = ""
        self.binding_key = None
        self.last_enrollment_stamp = rospy.Time(0)
        self.last_result_stamp = rospy.Time(0)
        self.shutdown_requested = False

        self.result_publisher = rospy.Publisher(
            "follow/reid_result", ReidResult, queue_size=1)
        self.image_subscriber = message_filters.Subscriber(
            "camera/image_raw", Image, queue_size=1, buff_size=2 ** 24)
        self.detection_subscriber = message_filters.Subscriber(
            "yolo/tracking", DetectionArray, queue_size=1)
        self.synchronizer = message_filters.TimeSynchronizer(
            (self.image_subscriber, self.detection_subscriber),
            self.sync_queue_size)
        self.synchronizer.registerCallback(self.on_synchronized)
        self.session_subscriber = rospy.Subscriber(
            "follow/target_session", TargetSession,
            self.on_session, queue_size=10)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo(
            "ReID backend started (backend=%s, epoch=%d, observe_only=%s, "
            "model=%s)", self.backend_name, self.reid_epoch,
            self.observe_only, self.extractor.model_fingerprint)

    @staticmethod
    def default_model_path():
        # ``catkin_install_python`` may place this executable under
        # devel/lib rather than beside the package resources.  Resolve the
        # package through rospack when available, with a source-tree fallback
        # for direct imports and isolated tests.
        try:
            import rospkg
            package_root = rospkg.RosPack().get_path("hand_up_follow")
        except Exception:
            package_root = os.path.realpath(os.path.join(
                os.path.dirname(__file__), ".."))
        return os.path.realpath(os.path.join(
            package_root, "models", "reid", DEFAULT_MODEL_NAME))

    def _create_extractor(self):
        if self.backend_name == "disabled":
            return DisabledExtractor()
        model_path = str(rospy.get_param(
            "~model_path", self.default_model_path()))
        try:
            return OpenCvDnnExtractor(
                model_path=model_path,
                expected_sha256=str(rospy.get_param(
                    "~expected_model_sha256", "")),
                input_name=str(rospy.get_param("~input_name", "images")),
                output_name=str(rospy.get_param(
                    "~output_name", "embeddings")),
                input_height=int(rospy.get_param("~input_height", 256)),
                input_width=int(rospy.get_param("~input_width", 128)),
                embedding_dim=self.expected_embedding_dim)
        except Exception as error:  # Keep node alive to report fail-closed state.
            rospy.logerr("ReID model initialization failed: %s", error)
            fingerprint = "unavailable:no-model"
            try:
                if os.path.isfile(os.path.realpath(os.path.expanduser(model_path))):
                    fingerprint = "sha256:%s" % _sha256_file(model_path)
            except (OSError, ValueError):
                pass
            return FaultedExtractor(
                "model_initialization_failed:%s" % error, fingerprint)

    @staticmethod
    def header_key(header):
        return (int(header.seq), str(header.frame_id),
                int(header.stamp.to_nsec()))

    @staticmethod
    def source_headers_equal(first, second):
        # ROS publishers own Header.seq.  Relaying the same camera sample
        # through a different topic therefore preserves frame_id + stamp but
        # legitimately gives the Image and DetectionArray different seq
        # values.  Use the measurement identity shared across topics here;
        # the tracking/session/result authority chain still uses header_key(),
        # including seq, after the DetectionArray has been accepted.
        return (
            str(first.frame_id) == str(second.frame_id)
            and first.stamp == second.stamp)

    @staticmethod
    def next_revision(value):
        return (int(value) % UINT32_MAX) + 1

    def _prune_locked(self, now_mono):
        while self.pending:
            _key, (received, _image, _detections) = next(
                iter(self.pending.items()))
            if (len(self.pending) <= self.pending_cache_size
                    and now_mono - received <= self.pending_cache_timeout):
                break
            self.pending.popitem(last=False)
        while self.processed:
            _key, processed_at = next(iter(self.processed.items()))
            if (len(self.processed) <= self.pending_cache_size * 4
                    and now_mono - processed_at
                    <= self.pending_cache_timeout * 2.0):
                break
            self.processed.popitem(last=False)

    def _valid_source_header(self, header, now_ros):
        if (header.stamp == rospy.Time(0)
                or str(header.frame_id).strip() != self.camera_frame):
            return False
        age = (now_ros - header.stamp).to_sec()
        return -self.future_stamp_tolerance <= age <= self.input_timeout

    def on_synchronized(self, image, detections):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        if (not self.source_headers_equal(image.header, detections.header)
                or not self._valid_source_header(detections.header, now_ros)):
            rospy.logwarn_throttle(
                5.0, "ReID rejected mismatched or stale image/detection "
                "source stamp/frame")
            return
        with self.lock:
            if self.shutdown_requested:
                return
            key = self.header_key(detections.header)
            self.pending[key] = (now_mono, image, detections)
            self.pending.move_to_end(key)
            self._prune_locked(now_mono)
            work = self._take_work_locked(now_mono)
        self._run_work(work)

    def on_session(self, session):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            if not self._session_envelope_valid_locked(
                    session, now_ros, now_mono):
                rospy.logwarn_throttle(
                    5.0, "ReID rejected stale, unordered, or malformed "
                    "TargetSession authority")
                return
            self.latest_session = copy.deepcopy(session)
            self.latest_session_received_mono = now_mono
            self._update_binding_locked(session)
            self._prune_locked(now_mono)
            work = self._take_work_locked(now_mono)
        self._run_work(work)

    def _session_envelope_valid_locked(self, session, now_ros, _now_mono):
        known_states = (
            TargetSession.STATE_IDLE,
            TargetSession.STATE_LOCK_PENDING,
            TargetSession.STATE_LOCKED,
            TargetSession.STATE_UNLOCK_PENDING,
            TargetSession.STATE_COASTING,
            TargetSession.STATE_RELEASED,
            TargetSession.STATE_REIDENTIFYING,
        )
        if (session.header.stamp == rospy.Time(0)
                or session.manager_epoch == 0
                or session.state not in known_states):
            return False
        header_age = (now_ros - session.header.stamp).to_sec()
        if not -self.future_stamp_tolerance <= header_age <= self.session_timeout:
            return False
        # TargetSession.header is currently frame-less in the authority node;
        # if a producer supplies a frame, it must agree with the exact camera
        # detection domain rather than introducing a second source identity.
        if (str(session.header.frame_id).strip()
                and str(session.header.frame_id).strip() != self.camera_frame):
            return False
        expected_active = session.state in self.ACTIVE_STATES
        tracker_id = str(session.tracker_id).strip()
        if (bool(session.active) != expected_active
                or (expected_active
                    and (session.session_id == 0 or not tracker_id))):
            return False
        # Active results require a fresh exact detection ACK.  Inactive
        # lifecycle states may legitimately carry no detection header at
        # startup; accepting them only clears identity state.
        if expected_active and not self._valid_source_header(
                session.detection_header, now_ros):
            return False

        current = self.latest_session
        if current is None:
            return session.manager_epoch not in self.retired_manager_epochs
        same_epoch = session.manager_epoch == current.manager_epoch
        same_session = same_epoch and session.session_id == current.session_id
        if same_session:
            if session.revision < current.revision:
                return False
            if session.revision == current.revision:
                if session.state != current.state:
                    return False
                if (session.active != current.active
                        or str(session.tracker_id).strip()
                        != str(current.tracker_id).strip()):
                    return False
                if session.header.stamp <= current.header.stamp:
                    return False
        elif same_epoch and session.revision <= current.revision:
            return False
        elif not same_epoch:
            if session.manager_epoch in self.retired_manager_epochs:
                return False
            self.retired_manager_epochs.add(int(current.manager_epoch))
        return True

    def _update_binding_locked(self, session):
        tracker_id = str(session.tracker_id).strip()
        active = bool(session.active and session.session_id != 0
                      and session.manager_epoch != 0
                      and session.state in self.ACTIVE_STATES
                      and tracker_id)
        new_key = (
            (int(session.manager_epoch), int(session.session_id), tracker_id)
            if active else None)
        if new_key == self.binding_key:
            return
        self.binding_key = new_key
        self.gallery.clear()
        self.gallery_centroid = None
        self.enrolled_tracker_id = tracker_id if active else ""
        self.last_enrollment_stamp = rospy.Time(0)
        self.gallery_revision = self.next_revision(self.gallery_revision)

    def _take_work_locked(self, now_mono):
        session = self.latest_session
        if (session is None or self.latest_session_received_mono is None
                or now_mono - self.latest_session_received_mono
                > self.session_timeout
                or not session.active
                or session.state not in self.ACTIVE_STATES
                or session.manager_epoch == 0 or session.session_id == 0
                or not str(session.tracker_id).strip()):
            return None
        if not self._valid_source_header(
                session.detection_header, rospy.Time.now()):
            return None
        source_key = self.header_key(session.detection_header)
        pending = self.pending.get(source_key)
        if pending is None:
            return None
        token = (
            source_key, int(session.manager_epoch), int(session.session_id),
            int(session.revision), int(session.state), str(session.tracker_id))
        if token in self.processed:
            return None
        self.processed[token] = now_mono
        self.processed.move_to_end(token)
        _received, image, detections = pending
        return image, detections, copy.deepcopy(session), token

    def _run_work(self, work):
        if work is None:
            return
        if not self.processing_lock.acquire(False):
            return  # Backpressure is fail-closed: this exact frame is dropped.
        try:
            image, detections, session, _token = work
            self._process(image, detections, session)
        finally:
            self.processing_lock.release()

    def _session_matches_locked(self, session, now_mono):
        current = self.latest_session
        return bool(
            not self.shutdown_requested and current is not None
            and self.latest_session_received_mono is not None
            and now_mono - self.latest_session_received_mono
            <= self.session_timeout
            and current.active
            and current.manager_epoch == session.manager_epoch
            and current.session_id == session.session_id
            and current.revision == session.revision
            and current.state == session.state
            and current.tracker_id == session.tracker_id)

    def _session_still_current(self, session):
        with self.lock:
            return self._session_matches_locked(session, time.monotonic())

    def _fresh_result_header(self, detection_header):
        with self.lock:
            stamp = rospy.Time.now()
            if stamp < detection_header.stamp:
                stamp = detection_header.stamp
            if stamp <= self.last_result_stamp:
                stamp = self.last_result_stamp + rospy.Duration(0, 1)
            self.last_result_stamp = stamp
        header = copy.deepcopy(detection_header)
        header.stamp = stamp
        return header

    @staticmethod
    def _accepted_detections(message, target_class,
                             min_detection_confidence):
        accepted = {}
        for detection in message.detections:
            tracker_id = str(detection.id).strip()
            values = (
                detection.score, detection.bbox.center.position.x,
                detection.bbox.center.position.y, detection.bbox.size.x,
                detection.bbox.size.y)
            if (detection.class_name != target_class or not tracker_id
                    or not all(math.isfinite(float(value)) for value in values)
                    or not min_detection_confidence
                    <= float(detection.score) <= 1.0
                    or float(detection.bbox.size.x) <= 0.0
                    or float(detection.bbox.size.y) <= 0.0):
                continue
            previous = accepted.get(tracker_id)
            if previous is None or detection.score > previous.score:
                accepted[tracker_id] = detection
        return accepted

    def _crop_and_quality(self, image, detection):
        height, width = image.shape[:2]
        cx = float(detection.bbox.center.position.x)
        cy = float(detection.bbox.center.position.y)
        box_width = float(detection.bbox.size.x)
        box_height = float(detection.bbox.size.y)
        if (box_width > width * 4.0 or box_height > height * 4.0
                or abs(cx) > width * 8.0 or abs(cy) > height * 8.0):
            return None, 0.0
        left_raw, right_raw = cx - box_width / 2.0, cx + box_width / 2.0
        top_raw, bottom_raw = cy - box_height / 2.0, cy + box_height / 2.0
        left = max(0, min(width, int(math.floor(left_raw))))
        right = max(0, min(width, int(math.ceil(right_raw))))
        top = max(0, min(height, int(math.floor(top_raw))))
        bottom = max(0, min(height, int(math.ceil(bottom_raw))))
        crop_width, crop_height = right - left, bottom - top
        raw_area = box_width * box_height
        visible_area = float(max(crop_width, 0) * max(crop_height, 0))
        visible_fraction = visible_area / max(raw_area, 1.0)
        area_ratio = visible_area / max(float(width * height), 1.0)
        aspect_ratio = crop_height / max(float(crop_width), 1.0)
        if (crop_width < self.min_crop_width
                or crop_height < self.min_crop_height
                or visible_fraction < self.min_visible_fraction
                or area_ratio < self.min_crop_area_ratio
                or not self.min_aspect_ratio
                <= aspect_ratio <= self.max_aspect_ratio):
            return None, 0.0
        crop = np.ascontiguousarray(image[top:bottom, left:right])
        if crop.size == 0:
            return None, 0.0
        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        blur_variance = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        if (not math.isfinite(blur_variance)
                or blur_variance < self.min_laplacian_variance):
            return None, 0.0
        size_score = min(
            1.0, math.sqrt(area_ratio / self.quality_reference_area_ratio))
        blur_score = (
            min(1.0, math.sqrt(
                blur_variance / self.quality_blur_reference))
            if self.quality_blur_reference > 0.0 else 1.0)
        quality = (
            float(detection.score) * math.sqrt(min(visible_fraction, 1.0))
            * size_score * blur_score)
        if not math.isfinite(quality):
            return None, 0.0
        return crop, max(0.0, min(1.0, quality))

    def _extract(self, crop):
        vector = self.extractor.extract(crop)
        expected = self.expected_embedding_dim or int(
            getattr(self.extractor, "embedding_dim", 0))
        return _l2_normalize(vector, expected)

    def _latch_backend_fault(self, detail):
        with self.lock:
            self.backend_fault = str(detail)
            self.gallery.clear()
            self.gallery_centroid = None
            self.gallery_revision = self.next_revision(self.gallery_revision)

    def _process(self, image_message, detection_message, session):
        try:
            image = self.bridge.imgmsg_to_cv2(
                image_message, desired_encoding="bgr8")
            if (not isinstance(image, np.ndarray) or image.ndim != 3
                    or image.shape[2] != 3 or image.size == 0):
                raise CvBridgeError("converted image is not non-empty BGR8")
        except Exception as error:
            self._publish_result(
                session, detection_message.header, [], False,
                "image_conversion_failed:%s" % error)
            return

        detections = self._accepted_detections(
            detection_message, self.target_class,
            self.min_detection_confidence)
        extractor_healthy = bool(getattr(self.extractor, "healthy", False))
        if self.backend_fault or not extractor_healthy:
            detail = self.backend_fault or str(
                getattr(self.extractor, "detail", "backend_unhealthy"))
            self._publish_result(
                session, detection_message.header, [], False, detail)
            return

        candidates = []
        detail = "gallery_unchanged"
        try:
            if session.state in self.ENROLL_STATES:
                detection = detections.get(str(session.tracker_id).strip())
                if detection is None:
                    detail = "enrollment_target_not_present"
                else:
                    crop, quality = self._crop_and_quality(image, detection)
                    interval = (
                        (detection_message.header.stamp
                         - self.last_enrollment_stamp).to_sec()
                        if self.last_enrollment_stamp != rospy.Time(0)
                        else float("inf"))
                    if crop is None or quality < self.min_enrollment_quality:
                        detail = "enrollment_crop_low_quality"
                    elif interval < self.enrollment_min_interval:
                        detail = "enrollment_rate_limited"
                    else:
                        embedding = self._extract(crop)
                        with self.lock:
                            # Inference runs without the authority lock.  Never
                            # let a late embedding contaminate a replacement
                            # session/gallery that arrived meanwhile.
                            if not self._session_matches_locked(
                                    session, time.monotonic()):
                                return
                            expected_binding = (
                                int(session.manager_epoch),
                                int(session.session_id),
                                str(session.tracker_id).strip())
                            if self.binding_key != expected_binding:
                                return
                            self.gallery.append(embedding)
                            centroid = np.mean(
                                np.stack(tuple(self.gallery), axis=0), axis=0)
                            self.gallery_centroid = _l2_normalize(
                                centroid, self.expected_embedding_dim)
                            self.gallery_revision = self.next_revision(
                                self.gallery_revision)
                            self.last_enrollment_stamp = (
                                detection_message.header.stamp)
                        detail = "gallery_enrolled"
            elif session.state == TargetSession.STATE_REIDENTIFYING:
                with self.lock:
                    gallery_centroid = (
                        None if self.gallery_centroid is None
                        else self.gallery_centroid.copy())
                if gallery_centroid is None:
                    detail = "gallery_not_ready"
                else:
                    ranked_detections = sorted(
                        detections.items(),
                        key=lambda item: (
                            float(item[1].score)
                            * float(item[1].bbox.size.x)
                            * float(item[1].bbox.size.y)),
                        reverse=True)
                    eligible = []
                    for tracker_id, detection in ranked_detections:
                        crop, quality = self._crop_and_quality(image, detection)
                        if crop is None or quality < self.min_candidate_quality:
                            continue
                        eligible.append((tracker_id, crop, quality))
                        if len(eligible) > self.max_candidates_per_frame:
                            break
                    # The manager treats the returned list as the complete
                    # competition set when applying its top-vs-runner-up
                    # margin.  Silently truncating a crowded frame could hide
                    # the true best match or a near-tie and authorize the
                    # wrong person.  Publish an empty, healthy heartbeat
                    # instead; the manager resets confirmation and remains in
                    # REIDENTIFYING until an unambiguous bounded frame arrives.
                    candidate_limit_exceeded = (
                        len(eligible) > self.max_candidates_per_frame)
                    if candidate_limit_exceeded:
                        detail = "candidate_limit_exceeded:%d" % len(eligible)
                        eligible = []
                    for tracker_id, crop, quality in eligible:
                        embedding = self._extract(crop)
                        similarity = float(np.dot(
                            gallery_centroid, embedding))
                        if not math.isfinite(similarity):
                            raise RuntimeError("candidate similarity is non-finite")
                        candidate = ReidCandidate()
                        candidate.tracker_id = tracker_id
                        candidate.similarity = max(-1.0, min(1.0, similarity))
                        candidate.quality = quality
                        candidates.append(candidate)
                    candidates.sort(
                        key=lambda item: float(item.similarity), reverse=True)
                    if candidate_limit_exceeded:
                        pass
                    elif self.observe_only:
                        # Preserve similarity diagnostics while making every
                        # proposal ineligible for the manager's quality gate,
                        # even if auto-relink was enabled by mistake.
                        for candidate in candidates:
                            candidate.quality = 0.0
                        detail = "observe_only:%d_candidates_ineligible" % len(candidates)
                    else:
                        detail = "search:%d_candidates" % len(candidates)
        except Exception as error:
            # Model-forward or embedding-integrity faults are sticky.  A
            # backend restart (and therefore a new epoch) is required.
            self._latch_backend_fault("inference_failed:%s" % error)
            self._publish_result(
                session, detection_message.header, [], False,
                self.backend_fault)
            return
        self._publish_result(
            session, detection_message.header, candidates, True, detail)

    def _publish_result(self, session, detection_header, candidates,
                        healthy, detail):
        if not self._valid_source_header(
                detection_header, rospy.Time.now()):
            return
        with self.lock:
            if not self._session_matches_locked(session, time.monotonic()):
                return
            gallery_size = len(self.gallery)
            gallery_revision = self.gallery_revision
            enrolled_tracker_id = self.enrolled_tracker_id
            gallery_ready = bool(
                healthy and gallery_size >= self.gallery_min_samples
                and self.gallery_centroid is not None
                and enrolled_tracker_id == str(session.tracker_id).strip())
        result = ReidResult()
        result.header = self._fresh_result_header(detection_header)
        result.detection_header = copy.deepcopy(detection_header)
        result.reid_epoch = self.reid_epoch
        result.manager_epoch = session.manager_epoch
        result.session_id = session.session_id
        result.session_revision = session.revision
        result.gallery_revision = gallery_revision
        result.enrolled_tracker_id = enrolled_tracker_id
        result.model_fingerprint = str(self.extractor.model_fingerprint)
        result.healthy = bool(healthy)
        result.gallery_ready = gallery_ready
        result.gallery_size = gallery_size
        result.candidates = list(candidates) if healthy and gallery_ready else []
        result.detail = str(detail)[:240]
        self.result_publisher.publish(result)

    def shutdown(self):
        with self.lock:
            if self.shutdown_requested:
                return
            self.shutdown_requested = True
            self.pending.clear()
            self.processed.clear()
        for subscriber in (
                self.session_subscriber, self.image_subscriber,
                self.detection_subscriber):
            try:
                subscriber.unregister()
            except Exception:
                pass
        try:
            self.result_publisher.unregister()
        except Exception:
            pass


def main():
    rospy.init_node("reid_backend_node")
    ReidBackendNode()
    rospy.spin()


if __name__ == "__main__":
    main()
