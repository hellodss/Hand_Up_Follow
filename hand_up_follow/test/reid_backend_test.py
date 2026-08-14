#!/usr/bin/env python3
"""Backend-only ReID lifecycle, synchronization and fail-closed rostest.

The production ROS node is used directly, with only its embedding extractor
injected.  The fake extractor is deterministic and has no model/GPU/runtime
dependency; all ROS synchronization, crop validation, gallery ownership,
result envelopes and process-epoch behavior remain production code.
"""

import copy
import math
import os
import sys
import tempfile
import threading
import time
import unittest

import numpy as np
import rosgraph
import rospy
import rostest
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from yolo_msgs.msg import Detection, DetectionArray

from hand_up_follow.msg import ReidResult, TargetSession


SCRIPT_DIRECTORY = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "scripts"))
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)

# Imported after ROS messages so a missing implementation is reported as a
# clear test/import failure, rather than silently replacing the node under test.
from reid_backend_node import OpenCvDnnExtractor, ReidBackendNode  # noqa: E402


class FakeExtractor:
    """Maps a crop's dominant BGR channel to an orthogonal unit embedding."""

    def __init__(self, fingerprint="rostest-fake-extractor-v1"):
        self.healthy = True
        self.model_fingerprint = fingerprint
        self.detail = "deterministic_test_extractor_ready"
        self.fail = False
        self.calls = []

    def extract(self, crop_bgr):
        if self.fail:
            self.healthy = False
            self.detail = "injected_extractor_failure"
            raise RuntimeError(self.detail)
        crop = np.asarray(crop_bgr)
        if crop.ndim != 3 or crop.shape[2] != 3 or crop.size == 0:
            raise ValueError("invalid fake extractor crop")
        means = crop.astype(np.float32).mean(axis=(0, 1))
        if not np.all(np.isfinite(means)) or float(means.max()) <= 1.0:
            raise ValueError("empty fake extractor appearance")
        dominant = int(np.argmax(means))
        embedding = np.zeros((512,), dtype=np.float32)
        embedding[dominant] = 1.0
        self.calls.append((tuple(crop.shape), tuple(float(v) for v in means)))
        return embedding


class EpochSequence:
    """Deterministic non-zero process generations for restart assertions."""

    def __init__(self, *values):
        self.values = iter(values)
        self.calls = 0

    def __call__(self):
        self.calls += 1
        return next(self.values)


class ReidBackendHarness:
    CAMERA_FRAME = "usb_cam"
    HEIGHT = 120
    WIDTH = 180

    COLORS = {
        "blue": (255, 0, 0),
        "green": (0, 255, 0),
        "red": (0, 0, 255),
    }

    def __init__(self):
        self.lock = threading.RLock()
        self.results = []
        self.render_colors = {}
        self.sequence = 0
        self.last_stamp = rospy.Time(0)
        self.last_session_stamp = rospy.Time(0)

        self.image_publisher = rospy.Publisher(
            "/reid_backend_test/image", Image, queue_size=30)
        self.detection_publisher = rospy.Publisher(
            "/reid_backend_test/detections", DetectionArray, queue_size=30)
        self.session_publisher = rospy.Publisher(
            "/reid_backend_test/session", TargetSession,
            queue_size=30, latch=True)
        rospy.Subscriber(
            "/reid_backend_test/result", ReidResult,
            self.on_result, queue_size=1000)

    def on_result(self, message):
        with self.lock:
            self.results.append((time.monotonic(), copy.deepcopy(message)))

    def reset_results(self):
        with self.lock:
            self.results = []

    def result_snapshot(self, after=0.0):
        with self.lock:
            return [
                (received, copy.deepcopy(message))
                for received, message in self.results if received >= after
            ]

    def matching_results(self, predicate, after=0.0):
        return [
            (received, message)
            for received, message in self.result_snapshot(after)
            if predicate(message)
        ]

    @staticmethod
    def wait_until(predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.01)
        if not predicate():
            raise AssertionError(message)

    def wait_result(self, header, timeout=1.5, predicate=None, after=0.0):
        match = lambda result: (
            result.detection_header == header
            and (predicate is None or predicate(result)))
        self.wait_until(
            lambda: bool(self.matching_results(match, after)), timeout,
            "no ReID result for exact detection header %s; recent=%s" % (
                self.describe_header(header), self.describe_results()))
        return self.matching_results(match, after)[-1][1]

    def assert_no_result(self, header, duration=0.35, after=0.0):
        rospy.sleep(duration)
        matches = self.matching_results(
            lambda result: result.detection_header == header, after)
        if matches:
            raise AssertionError(
                "unexpected ReID result for rejected header %s: %s" % (
                    self.describe_header(header), self.describe_results()))

    def describe_results(self):
        return [
            {
                "source": self.describe_header(message.detection_header),
                "epoch": message.reid_epoch,
                "authority": (
                    message.manager_epoch, message.session_id,
                    message.session_revision),
                "gallery": (
                    message.gallery_revision, message.enrolled_tracker_id,
                    message.gallery_ready, message.gallery_size),
                "healthy": message.healthy,
                "candidates": [
                    (candidate.tracker_id, candidate.similarity,
                     candidate.quality)
                    for candidate in message.candidates
                ],
                "detail": message.detail,
            }
            for _received, message in self.result_snapshot()[-12:]
        ]

    @staticmethod
    def describe_header(header):
        return (header.seq, header.stamp.to_nsec(), header.frame_id)

    def fresh_header(self, frame_id=None):
        self.sequence += 1
        stamp = rospy.Time.now()
        if stamp <= self.last_stamp:
            stamp = self.last_stamp + rospy.Duration(0, 1)
        self.last_stamp = stamp
        header = Header()
        header.seq = self.sequence
        header.stamp = stamp
        header.frame_id = frame_id or self.CAMERA_FRAME
        return header

    def detection(self, tracker_id, center_x, color, width=36.0, height=88.0,
                  center_y=60.0):
        detection = Detection()
        detection.class_id = 0
        detection.class_name = "person"
        detection.score = 0.97
        detection.id = tracker_id
        detection.bbox.center.position.x = center_x
        detection.bbox.center.position.y = center_y
        detection.bbox.size.x = width
        detection.bbox.size.y = height
        self.render_colors[tracker_id] = color
        return detection

    def invalid_detection(self, tracker_id, kind):
        detection = Detection()
        detection.class_id = 0
        detection.class_name = "person"
        detection.score = 0.99
        detection.id = tracker_id
        if kind == "non_finite":
            detection.bbox.center.position.x = float("nan")
            detection.bbox.center.position.y = 50.0
            detection.bbox.size.x = 40.0
            detection.bbox.size.y = 80.0
        elif kind == "negative_size":
            detection.bbox.center.position.x = 80.0
            detection.bbox.center.position.y = 50.0
            detection.bbox.size.x = -20.0
            detection.bbox.size.y = 80.0
        else:
            raise ValueError("unknown invalid bbox kind: %s" % kind)
        self.render_colors[tracker_id] = "red"
        return detection

    def image_message(self, header, detections, header_override=None):
        canvas = np.zeros((self.HEIGHT, self.WIDTH, 3), dtype=np.uint8)
        for detection in detections:
            center_x = float(detection.bbox.center.position.x)
            center_y = float(detection.bbox.center.position.y)
            width = float(detection.bbox.size.x)
            height = float(detection.bbox.size.y)
            if (not all(math.isfinite(value)
                        for value in (center_x, center_y, width, height))
                    or width <= 0.0 or height <= 0.0):
                continue
            left = max(0, int(round(center_x - width * 0.5)))
            right = min(self.WIDTH, int(round(center_x + width * 0.5)))
            top = max(0, int(round(center_y - height * 0.5)))
            bottom = min(self.HEIGHT, int(round(center_y + height * 0.5)))
            color = self.COLORS[self.render_colors.get(detection.id, "red")]
            canvas[top:bottom, left:right] = color
        message = Image()
        message.header = copy.deepcopy(header_override or header)
        message.height = self.HEIGHT
        message.width = self.WIDTH
        message.encoding = "bgr8"
        message.is_bigendian = 0
        message.step = self.WIDTH * 3
        message.data = canvas.tobytes()
        return message

    @staticmethod
    def detection_message(header, detections):
        message = DetectionArray()
        message.header = copy.deepcopy(header)
        message.detections = detections
        return message

    def session_message(self, header, manager_epoch, session_id, revision,
                        state, tracker_id, active=True):
        message = TargetSession()
        session_stamp = rospy.Time.now()
        if session_stamp <= self.last_session_stamp:
            session_stamp = self.last_session_stamp + rospy.Duration(0, 1)
        self.last_session_stamp = session_stamp
        message.header.stamp = session_stamp
        message.header.frame_id = header.frame_id
        message.detection_header = copy.deepcopy(header)
        message.manager_epoch = manager_epoch
        message.revision = revision
        message.session_id = session_id
        message.active = active
        message.state = state
        message.state_name = {
            TargetSession.STATE_IDLE: "IDLE",
            TargetSession.STATE_LOCKED: "LOCKED",
            TargetSession.STATE_COASTING: "COASTING",
            TargetSession.STATE_REIDENTIFYING: "REIDENTIFYING",
        }.get(state, "TEST")
        message.tracker_id = tracker_id
        message.detection_present = state in (
            TargetSession.STATE_LOCKED, TargetSession.STATE_COASTING)
        message.pose_valid = message.detection_present
        message.detail = "rostest_authority_ack"
        return message

    def publish_acknowledged_frame(
            self, session, detections, pair_before_ack=True):
        header = copy.deepcopy(session.detection_header)
        image = self.image_message(header, detections)
        detection_array = self.detection_message(header, detections)
        if pair_before_ack:
            # This is the real ordering: image/tracking can reach the backend
            # before the authority manager publishes its exact-frame ACK.
            self.image_publisher.publish(image)
            self.detection_publisher.publish(detection_array)
            rospy.sleep(0.015)
            self.session_publisher.publish(session)
        else:
            self.session_publisher.publish(session)
            rospy.sleep(0.015)
            self.image_publisher.publish(image)
            self.detection_publisher.publish(detection_array)
        return header

    def wait_for_transport(self):
        self.wait_until(
            lambda: (self.image_publisher.get_num_connections() > 0
                     and self.detection_publisher.get_num_connections() > 0
                     and self.session_publisher.get_num_connections() > 0),
            3.0, "backend subscriptions did not connect")

    def wait_for_result_transport(self, backend):
        self.wait_until(
            lambda: backend.result_publisher.get_num_connections() > 0,
            3.0, "backend result publisher did not connect")


class ReidBackendTest(unittest.TestCase):
    def setUp(self):
        self.harness = ReidBackendHarness()
        self.epochs = EpochSequence(71001, 71002, 71003)
        self.extractor = FakeExtractor()
        self.backend = ReidBackendNode(
            extractor=self.extractor, epoch_factory=self.epochs)
        self.harness.wait_for_transport()
        self.harness.wait_for_result_transport(self.backend)

    def tearDown(self):
        if self.backend is not None:
            self.backend.shutdown()

    def make_detection(self, tracker_id, x, color, **kwargs):
        detection = self.harness.detection(
            tracker_id, x, color, **kwargs)
        # ROS messages use slots, so synthetic render colors stay in the
        # harness map and never enter serialized traffic.
        return detection

    def publish(self, manager_epoch, session_id, revision, state, tracker_id,
                detections, pair_before_ack=True):
        header = self.harness.fresh_header()
        session = self.harness.session_message(
            header, manager_epoch, session_id, revision, state, tracker_id)
        tracker_present = (
            state in (TargetSession.STATE_LOCKED,
                      TargetSession.STATE_COASTING)
            and any(str(item.id).strip() == tracker_id
                    for item in detections))
        session.detection_present = tracker_present
        session.pose_valid = tracker_present
        # Preserve render metadata only in the local Image construction.
        image = self.harness.image_message(header, detections)
        wire_detections = [copy.deepcopy(item) for item in detections]
        array = self.harness.detection_message(header, wire_detections)
        if pair_before_ack:
            self.harness.image_publisher.publish(image)
            self.harness.detection_publisher.publish(array)
            rospy.sleep(0.015)
            self.harness.session_publisher.publish(session)
        else:
            self.harness.session_publisher.publish(session)
            rospy.sleep(0.015)
            self.harness.image_publisher.publish(image)
            self.harness.detection_publisher.publish(array)
        return header, session

    def wait_gallery(self, manager_epoch, session_id, revision, tracker_id,
                     detections, timeout=5.0):
        deadline = time.monotonic() + timeout
        last_result = None
        while time.monotonic() < deadline and not rospy.is_shutdown():
            header, _session = self.publish(
                manager_epoch, session_id, revision,
                TargetSession.STATE_LOCKED, tracker_id, detections)
            last_result = self.harness.wait_result(header)
            self.assertEqual(last_result.manager_epoch, manager_epoch)
            self.assertEqual(last_result.session_id, session_id)
            self.assertEqual(last_result.session_revision, revision)
            self.assertEqual(last_result.enrolled_tracker_id, tracker_id)
            self.assertEqual(list(last_result.candidates), [])
            if last_result.healthy and last_result.gallery_ready:
                return last_result
            rospy.sleep(0.03)
        self.fail("gallery did not become ready: %s" % (
            self.harness.describe_results(),))

    def test_backend_contract(self):
        # Model integrity is checked before OpenCV parses the graph, so these
        # supply-chain failures need neither a valid ONNX fixture nor a GPU.
        with tempfile.TemporaryDirectory(prefix="hand-up-follow-reid-test-") as directory:
            model_path = os.path.join(directory, "untrusted.onnx")
            with open(model_path, "wb") as stream:
                stream.write(b"not-an-onnx-model")
            with self.assertRaisesRegex(
                    ValueError, "expected_model_sha256 is required"):
                OpenCvDnnExtractor(model_path, expected_sha256="")
            with self.assertRaisesRegex(RuntimeError, "SHA256 mismatch"):
                OpenCvDnnExtractor(
                    model_path, expected_sha256="0" * 64)

        # One locked frame contains the authorized person and a bystander.
        # Only the locked tracker may populate the gallery.
        owner = self.make_detection("owner-7", 45.0, "red")
        bystander = self.make_detection("bystander-2", 125.0, "green")
        gallery_result = self.wait_gallery(
            101, 11, 7, "owner-7", [owner, bystander])
        self.assertEqual(gallery_result.reid_epoch, 71001)
        self.assertGreater(gallery_result.gallery_revision, 0)
        self.assertGreater(gallery_result.gallery_size, 0)
        original_gallery_revision = gallery_result.gallery_revision
        original_gallery_size = gallery_result.gallery_size
        # The frame also contained a bystander.  One extractor invocation per
        # stored sample proves only the authorized tracker was enrolled.
        self.assertEqual(len(self.extractor.calls), original_gallery_size)

        # An exact pair arriving before the session ACK must be retained and
        # processed once authority acknowledges that same source frame.
        ack_header, _ = self.publish(
            101, 11, 7, TargetSession.STATE_LOCKED, "owner-7", [owner])
        ack_result = self.harness.wait_result(ack_header)
        self.assertEqual(ack_result.detection_header, ack_header)
        search_gallery_revision = ack_result.gallery_revision

        # A tracker change is an authority transition and therefore requires
        # a newer revision.  Reusing the current revision must be rejected
        # without publishing a result or clearing/rebinding the gallery.
        with self.backend.lock:
            binding_before = self.backend.binding_key
            gallery_before = (
                self.backend.gallery_revision, len(self.backend.gallery),
                self.backend.enrolled_tracker_id)
        tracker_swap_started = time.monotonic()
        tracker_swap_header, _ = self.publish(
            101, 11, 7, TargetSession.STATE_LOCKED,
            "bystander-2", [bystander])
        self.harness.assert_no_result(
            tracker_swap_header, after=tracker_swap_started)
        with self.backend.lock:
            self.assertEqual(self.backend.binding_key, binding_before)
            self.assertEqual(
                (self.backend.gallery_revision, len(self.backend.gallery),
                 self.backend.enrolled_tracker_id),
                gallery_before)
            self.assertEqual(
                self.backend.latest_session.tracker_id, "owner-7")

        # Image and detector topics have independent ROS publishers, so seq is
        # transport-local metadata and normally differs even for the same
        # source frame.  Equal stamp+frame must still be accepted, while the
        # authoritative/result detection_header retains the detector's seq.
        # Advance only the image publisher's transport-local sequence.  ROS
        # rewrites a top-level Header.seq while serializing, so merely editing
        # the message field would not prove that two publishers can disagree.
        sacrificial_image_header = Header()
        sacrificial_image_header.stamp = rospy.Time.now()
        sacrificial_image_header.frame_id = self.harness.CAMERA_FRAME
        self.harness.image_publisher.publish(
            self.harness.image_message(
                sacrificial_image_header, [owner]))
        rospy.sleep(0.03)

        sequence_header = self.harness.fresh_header()
        sequence_session = self.harness.session_message(
            sequence_header, 101, 11, 7,
            TargetSession.STATE_LOCKED, "owner-7")
        self.harness.image_publisher.publish(
            self.harness.image_message(sequence_header, [owner]))
        self.harness.detection_publisher.publish(
            self.harness.detection_message(
                sequence_header, [copy.deepcopy(owner)]))
        rospy.sleep(0.015)
        self.harness.session_publisher.publish(sequence_session)
        sequence_result = self.harness.wait_result(sequence_header)
        self.assertEqual(
            sequence_result.detection_header.seq, sequence_header.seq)
        self.assertEqual(
            sequence_result.detection_header.stamp, sequence_header.stamp)
        self.assertEqual(
            sequence_result.detection_header.frame_id,
            sequence_header.frame_id)
        with self.backend.lock:
            _received, accepted_image, accepted_detections = (
                self.backend.pending[
                    self.backend.header_key(
                        sequence_result.detection_header)])
            self.assertNotEqual(
                accepted_image.header.seq,
                accepted_detections.header.seq)
            self.assertEqual(
                accepted_image.header.stamp,
                accepted_detections.header.stamp)
            self.assertEqual(
                accepted_image.header.frame_id,
                accepted_detections.header.frame_id)
        search_gallery_revision = sequence_result.gallery_revision

        # Equal stamps can be synchronized, but a different coordinate frame
        # is a different source domain and must be rejected even when seq is
        # identical.
        rejected_header = self.harness.fresh_header()
        image_header = copy.deepcopy(rejected_header)
        image_header.frame_id = "wrong_camera"
        rejected_session = self.harness.session_message(
            rejected_header, 101, 11, 7,
            TargetSession.STATE_LOCKED, "owner-7")
        started = time.monotonic()
        self.harness.session_publisher.publish(rejected_session)
        self.harness.image_publisher.publish(
            self.harness.image_message(
                rejected_header, [owner], header_override=image_header))
        self.harness.detection_publisher.publish(
            self.harness.detection_message(
                rejected_header, [copy.deepcopy(owner)]))
        self.harness.assert_no_result(
            rejected_header, after=started)

        # Conversely, the same frame name and seq do not make different
        # timestamps one observation.  Exact-time synchronization must not
        # combine them or produce a result for the acknowledged detection.
        stamp_header = self.harness.fresh_header()
        stamp_image_header = copy.deepcopy(stamp_header)
        stamp_image_header.stamp += rospy.Duration.from_sec(0.001)
        stamp_session = self.harness.session_message(
            stamp_header, 101, 11, 7,
            TargetSession.STATE_LOCKED, "owner-7")
        stamp_started = time.monotonic()
        self.harness.session_publisher.publish(stamp_session)
        self.harness.image_publisher.publish(
            self.harness.image_message(
                stamp_header, [owner],
                header_override=stamp_image_header))
        self.harness.detection_publisher.publish(
            self.harness.detection_message(
                stamp_header, [copy.deepcopy(owner)]))
        self.harness.assert_no_result(
            stamp_header, after=stamp_started)

        # REIDENTIFYING freezes the existing gallery.  The same appearance
        # under a new tracker ID must be the top candidate; an orthogonal
        # bystander remains a lower-scored proposal.
        reacquired = self.make_detection("new-track-44", 45.0, "red")
        distractor = self.make_detection("other-track-9", 125.0, "green")
        search_header, _ = self.publish(
            101, 11, 8, TargetSession.STATE_REIDENTIFYING, "owner-7",
            [reacquired, distractor])
        search_result = self.harness.wait_result(search_header)
        self.assertTrue(search_result.healthy)
        self.assertTrue(search_result.gallery_ready)
        self.assertEqual(
            search_result.gallery_revision, search_gallery_revision)
        self.assertEqual(search_result.enrolled_tracker_id, "owner-7")
        self.assertGreaterEqual(len(search_result.candidates), 2)
        candidates = sorted(
            search_result.candidates,
            key=lambda candidate: candidate.similarity, reverse=True)
        self.assertEqual(candidates[0].tracker_id, "new-track-44")
        self.assertGreater(candidates[0].similarity, 0.99)
        self.assertGreater(
            candidates[0].similarity, candidates[1].similarity)

        # Observe-only keeps similarity diagnostics visible, but every
        # candidate must be ineligible for the manager's quality gate.  This
        # branch is isolated by toggling the otherwise immutable node config;
        # the same production publication path remains under test.
        self.backend.observe_only = True
        observe_header, _ = self.publish(
            101, 11, 8, TargetSession.STATE_REIDENTIFYING, "owner-7",
            [reacquired, distractor])
        observe_result = self.harness.wait_result(observe_header)
        self.backend.observe_only = False
        self.assertTrue(observe_result.healthy)
        self.assertTrue(observe_result.gallery_ready)
        self.assertEqual(
            observe_result.gallery_revision, search_gallery_revision)
        self.assertGreaterEqual(len(observe_result.candidates), 2)
        self.assertTrue(all(
            candidate.quality == 0.0
            for candidate in observe_result.candidates))
        observe_candidates = sorted(
            observe_result.candidates,
            key=lambda candidate: candidate.similarity, reverse=True)
        self.assertEqual(observe_candidates[0].tracker_id, "new-track-44")
        self.assertGreater(observe_candidates[0].similarity, 0.99)
        self.assertIn("observe_only", observe_result.detail)

        # The candidate list is an all-or-nothing competition set.  If more
        # quality-eligible people are visible than the configured bound, the
        # backend must not truncate to a misleading subset or mutate identity
        # state; it publishes a healthy empty heartbeat instead.
        with self.backend.lock:
            cap_state_before = (
                self.backend.gallery_revision, len(self.backend.gallery),
                self.backend.enrolled_tracker_id, self.backend.binding_key,
                self.backend.latest_session.manager_epoch,
                self.backend.latest_session.session_id,
                self.backend.latest_session.revision,
                self.backend.latest_session.tracker_id)
        calls_before_cap = len(self.extractor.calls)
        previous_candidate_cap = self.backend.max_candidates_per_frame
        self.backend.max_candidates_per_frame = 1
        try:
            cap_header, _ = self.publish(
                101, 11, 8, TargetSession.STATE_REIDENTIFYING, "owner-7",
                [reacquired, distractor])
            cap_result = self.harness.wait_result(cap_header)
        finally:
            self.backend.max_candidates_per_frame = previous_candidate_cap
        self.assertTrue(cap_result.healthy)
        self.assertTrue(cap_result.gallery_ready)
        self.assertEqual(list(cap_result.candidates), [])
        self.assertIn("candidate_limit_exceeded", cap_result.detail)
        self.assertEqual(len(self.extractor.calls), calls_before_cap)
        with self.backend.lock:
            self.assertEqual(
                (self.backend.gallery_revision, len(self.backend.gallery),
                 self.backend.enrolled_tracker_id, self.backend.binding_key,
                 self.backend.latest_session.manager_epoch,
                 self.backend.latest_session.session_id,
                 self.backend.latest_session.revision,
                 self.backend.latest_session.tracker_id),
                cap_state_before)

        # Low-quality and malformed boxes do not reach the extractor and can
        # never become candidates.  Bad input is rejected locally; it does not
        # make a healthy model claim an identity.
        tiny = self.make_detection(
            "tiny-track", 40.0, "red", width=1.0, height=1.0)
        non_finite = self.harness.invalid_detection(
            "nan-track", "non_finite")
        negative = self.harness.invalid_detection(
            "negative-track", "negative_size")
        calls_before = len(self.extractor.calls)
        bad_header, _ = self.publish(
            101, 11, 8, TargetSession.STATE_REIDENTIFYING, "owner-7",
            [tiny, non_finite, negative])
        bad_result = self.harness.wait_result(bad_header)
        self.assertTrue(bad_result.healthy)
        self.assertEqual(list(bad_result.candidates), [])
        self.assertEqual(len(self.extractor.calls), calls_before)

        # A new authority session must erase the old person's gallery before
        # it is allowed to enroll its own locked tracker.
        stranger = self.make_detection("stranger-3", 70.0, "blue")
        clear_header, _ = self.publish(
            101, 12, 9, TargetSession.STATE_LOCKED, "stranger-3", [owner])
        clear_result = self.harness.wait_result(clear_header)
        self.assertFalse(clear_result.gallery_ready)
        self.assertEqual(clear_result.gallery_size, 0)
        self.assertNotEqual(
            clear_result.gallery_revision, original_gallery_revision)
        self.assertNotEqual(clear_result.enrolled_tracker_id, "owner-7")
        new_gallery = self.wait_gallery(
            101, 12, 9, "stranger-3", [stranger])
        self.assertEqual(new_gallery.enrolled_tracker_id, "stranger-3")
        self.assertGreater(new_gallery.gallery_size, 0)

        # Inference failure is explicit and fail closed: no stale gallery or
        # candidate survives in the publication envelope.
        self.extractor.fail = True
        failure_header, _ = self.publish(
            101, 12, 10, TargetSession.STATE_REIDENTIFYING,
            "stranger-3", [stranger])
        failure_result = self.harness.wait_result(failure_header)
        self.assertFalse(failure_result.healthy)
        self.assertFalse(failure_result.gallery_ready)
        self.assertEqual(failure_result.gallery_size, 0)
        self.assertEqual(list(failure_result.candidates), [])

        # Reconstructing the production node models a process restart.  It
        # must create a new non-zero reid_epoch, never continuing the prior
        # generation even when ROS topics and authority IDs are reused.
        first_epoch = failure_result.reid_epoch
        self.backend.shutdown()
        self.backend = None
        rospy.sleep(0.10)
        self.extractor = FakeExtractor("rostest-fake-extractor-v1")
        self.backend = ReidBackendNode(
            extractor=self.extractor, epoch_factory=self.epochs)
        self.harness.wait_for_transport()
        self.harness.wait_for_result_transport(self.backend)
        restart_header, _ = self.publish(
            303, 1, 1, TargetSession.STATE_LOCKED, "restart-owner",
            [self.make_detection("restart-owner", 70.0, "red")],
            pair_before_ack=False)
        restart_result = self.harness.wait_result(restart_header)
        self.assertEqual(restart_result.reid_epoch, 71002)
        self.assertNotEqual(restart_result.reid_epoch, first_epoch)
        self.assertNotEqual(restart_result.reid_epoch, 0)
        self.assertEqual(self.epochs.calls, 2)

        # This package is identity-only.  Even throughout failures and
        # restart it must neither publish nor subscribe to a velocity topic.
        rospy.sleep(0.10)
        publishers, subscribers, _services = rosgraph.Master(
            rospy.get_name()).getSystemState()
        publisher_map = dict(publishers)
        subscriber_map = dict(subscribers)
        self.assertEqual(publisher_map.get("/cmd_vel", []), [])
        self.assertEqual(publisher_map.get("/follow/test_cmd_vel", []), [])
        self.assertNotIn(rospy.get_name(), subscriber_map.get("/cmd_vel", []))
        self.assertNotIn(
            rospy.get_name(), subscriber_map.get("/follow/test_cmd_vel", []))


if __name__ == "__main__":
    rospy.init_node("reid_backend_test")
    rostest.rosrun("hand_up_follow", "reid_backend", ReidBackendTest)
