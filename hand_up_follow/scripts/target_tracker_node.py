#!/usr/bin/env python3
import math
import secrets
import threading
import time
import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from yolo_msgs.msg import DetectionArray
from hand_up_follow.msg import TargetObservation, TargetSession


def iou(a, b):
    ix1, iy1, ix2, iy2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    aa = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    ab = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    return inter / (aa + ab - inter) if aa + ab - inter > 0.0 else 0.0


class TargetTracker:
    def __init__(self):
        self.target_class = rospy.get_param("~target_class", "person")
        self.min_conf = float(rospy.get_param("~min_conf", 0.7))
        self.tracking_min_conf = float(rospy.get_param("~tracking_min_conf", 0.10))
        self.width = float(rospy.get_param("~image_width", 640.0))
        self.height = float(rospy.get_param("~image_height", 480.0))
        self.fov = float(rospy.get_param("~camera_horizontal_fov", math.pi / 3.0))
        self.min_height = max(float(rospy.get_param("~min_box_height", 24.0)),
                              float(rospy.get_param("~min_box_height_fraction", 0.05)) * self.height)
        self.iou_min = float(rospy.get_param("~lock_iou_min", 0.25))
        self.grace = float(rospy.get_param("~target_grace_timeout", 0.25))
        self.hard = max(float(rospy.get_param("~target_hard_timeout", 0.7)), self.grace)
        self.rate_hz = max(float(rospy.get_param("~decision_rate", 25.0)), 1.0)
        self.publish_tracker_image = bool(rospy.get_param("~publish_tracker_image", True))
        self.target_lock_required = bool(
            rospy.get_param("~target_lock_required", False))
        self.target_session_timeout = max(
            float(rospy.get_param("~target_session_timeout", 0.5)), 0.05)
        self.future_stamp_tolerance = max(
            float(rospy.get_param("~future_stamp_tolerance", 0.10)), 0.0)
        self.camera_frame = str(rospy.get_param("~camera_frame", "usb_cam"))
        self.detection_timeout = max(
            float(rospy.get_param("~detection_timeout", 0.5)), 0.05)
        roi = rospy.get_param("~roi_norm", [0.33, 0.1, 0.67, 0.8])
        if not isinstance(roi, list) or len(roi) != 4:
            raise rospy.ROSInitException("~roi_norm must contain four values")
        self.roi = (roi[0] * self.width, roi[1] * self.height, roi[2] * self.width, roi[3] * self.height)
        numeric_parameters = (
            self.min_conf, self.tracking_min_conf, self.width, self.height,
            self.fov, self.min_height, self.iou_min, self.grace, self.hard,
            self.rate_hz, self.target_session_timeout,
            self.future_stamp_tolerance, self.detection_timeout,
        ) + tuple(float(value) for value in roi)
        if not all(math.isfinite(value) for value in numeric_parameters):
            raise rospy.ROSInitException("tracker parameters must be finite")
        if (not 0.0 <= self.min_conf <= 1.0
                or not 0.0 <= self.tracking_min_conf <= 1.0
                or self.width <= 0.0 or self.height <= 0.0
                or not 0.0 < self.fov < math.pi
                or self.min_height <= 0.0
                or not 0.0 <= self.iou_min <= 1.0
                or self.grace < 0.0 or self.hard <= 0.0
                or self.rate_hz <= 0.0
                or self.target_session_timeout <= 0.0
                or self.future_stamp_tolerance < 0.0
                or self.detection_timeout <= 0.0
                or not (0.0 <= float(roi[0]) < float(roi[2]) <= 1.0)
                or not (0.0 <= float(roi[1]) < float(roi[3]) <= 1.0)
                or not self.camera_frame):
            raise rospy.ROSInitException("invalid tracker parameter range")
        self.box = None
        self.track_sequence = secrets.randbelow(4294967295)
        self.track_id = 0
        self.confidence = 0.0
        self.last_seen = None
        self.state = TargetObservation.TARGET_NONE
        self.observation_stamp = rospy.Time(0)
        self.last_detection_stamp = rospy.Time(0)
        self.target_session = None
        self.target_session_received_mono = None
        self.latest_image = None
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.shutdown_requested = False
        self.publisher = rospy.Publisher("follow/target_observation", TargetObservation, queue_size=1)
        self.subscriber = rospy.Subscriber("yolo/detections", DetectionArray, self.on_detection, queue_size=1)
        self.session_subscriber = rospy.Subscriber(
            "follow/target_session", TargetSession, self.on_target_session,
            queue_size=1)
        self.image_subscriber = rospy.Subscriber(
            "camera/image_raw", Image, self.on_image, queue_size=1, buff_size=2**24)
        self.image_publisher = rospy.Publisher("follow/tracker_image", Image, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)

    def shutdown(self):
        with self.lock:
            self.shutdown_requested = True
        self.timer.shutdown()

    def on_image(self, message):
        if not self.publish_tracker_image or self.image_publisher.get_num_connections() == 0:
            return
        with self.lock:
            self.latest_image = message

    def candidates(self, message):
        result = []
        confidence_threshold = (
            self.tracking_min_conf if self.target_lock_required else self.min_conf)
        for d in message.detections:
            w, h = float(d.bbox.size.x), float(d.bbox.size.y)
            score = float(d.score)
            cx = float(d.bbox.center.position.x)
            cy = float(d.bbox.center.position.y)
            if (d.class_name != self.target_class
                    or not all(math.isfinite(value)
                               for value in (score, cx, cy, w, h))
                    or not 0.0 <= score <= 1.0
                    or score < confidence_threshold
                    or h < self.min_height or w <= 0):
                continue
            result.append((score, cx, cy,
                           (cx-w/2, cy-h/2, cx+w/2, cy+h/2),
                           str(d.id).strip()))
        return result

    @staticmethod
    def session_is_active(session):
        return (
            session is not None
            and session.active
            and session.manager_epoch != 0
            and session.session_id != 0
            and bool(session.tracker_id)
            and session.state in (
                TargetSession.STATE_LOCKED,
                TargetSession.STATE_UNLOCK_PENDING,
                TargetSession.STATE_COASTING,
                TargetSession.STATE_REIDENTIFYING)
        )

    def on_target_session(self, session):
        publish_none = False
        with self.lock:
            if (self.target_session is not None
                    and session.manager_epoch == self.target_session.manager_epoch
                    and session.session_id == self.target_session.session_id
                    and session.revision < self.target_session.revision):
                return
            previous_epoch = (
                self.target_session.manager_epoch
                if self.target_session is not None else 0)
            previous_session_id = (
                self.target_session.session_id
                if self.target_session is not None else 0)
            previous_tracker_id = (
                self.target_session.tracker_id
                if self.target_session is not None else "")
            previous_state = (
                self.target_session.state
                if self.target_session is not None else TargetSession.STATE_IDLE)
            self.target_session = session
            self.target_session_received_mono = time.monotonic()
            if (not self.session_is_active(session)
                    or session.manager_epoch != previous_epoch
                    or session.session_id != previous_session_id
                    or session.tracker_id != previous_tracker_id
                    or (session.state == TargetSession.STATE_REIDENTIFYING
                        and previous_state
                        != TargetSession.STATE_REIDENTIFYING)):
                self.box = None
                self.last_seen = None
                self.confidence = 0.0
                self.observation_stamp = rospy.Time(0)
                self.state = TargetObservation.TARGET_NONE
                self.track_id = (
                    session.session_id if self.session_is_active(session) else 0)
                publish_none = True
        if publish_none and not rospy.is_shutdown():
            try:
                self.publisher.publish(self.make_none_observation())
            except rospy.ROSException as error:
                # A latched TargetSession callback can race with rostest or
                # roslaunch teardown after the publisher has already closed.
                # The process is stopping, so no downstream stop message can
                # be consumed; avoid turning orderly shutdown into a callback
                # exception while preserving diagnostics for live failures.
                if not rospy.is_shutdown():
                    rospy.logwarn_throttle(
                        2.0, "Cannot publish cleared target observation: %s",
                        error)

    def make_none_observation(self):
        message = TargetObservation()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.camera_frame
        with self.lock:
            message.track_id = self.track_id
        message.state = TargetObservation.TARGET_NONE
        return message

    def current_session_locked(self, now):
        if not self.target_lock_required:
            return None
        if (self.target_session_received_mono is None
                or now - self.target_session_received_mono
                > self.target_session_timeout
                or not self.session_is_active(self.target_session)):
            return None
        if self.target_session.header.stamp == rospy.Time(0):
            return None
        stamp_age = (rospy.Time.now() - self.target_session.header.stamp).to_sec()
        if not -self.future_stamp_tolerance <= stamp_age <= self.target_session_timeout:
            return None
        return self.target_session

    def detection_header_is_current_locked(self, header, now_ros):
        if header.stamp == rospy.Time(0) or header.frame_id != self.camera_frame:
            return False
        age = (now_ros - header.stamp).to_sec()
        if not -self.future_stamp_tolerance <= age <= self.detection_timeout:
            return False
        # Equal stamps are duplicate/replayed frames and must not refresh the
        # monotonic last-seen watchdog.
        if (self.last_detection_stamp != rospy.Time(0)
                and header.stamp <= self.last_detection_stamp):
            return False
        self.last_detection_stamp = header.stamp
        return True

    def on_detection(self, message):
        now = time.monotonic()
        now_ros = rospy.Time.now()
        debug_data = None
        with self.lock:
            if not self.detection_header_is_current_locked(
                    message.header, now_ros):
                rospy.logwarn_throttle(
                    5.0,
                    "Rejected stale, duplicate, future, zero-stamp, or wrong-frame detection array")
                return
            candidates = self.candidates(message)
            session = self.current_session_locked(now)
            if (self.target_lock_required
                    and (session is None
                         or session.state
                         == TargetSession.STATE_REIDENTIFYING)):
                self.box = None
                self.last_seen = None
                self.track_id = (
                    session.session_id if session is not None else 0)
                self.confidence = 0.0
                self.observation_stamp = rospy.Time(0)
                self.state = TargetObservation.TARGET_NONE
                if self.publish_tracker_image and self.image_publisher.get_num_connections() > 0:
                    debug_data = (self.latest_image, list(candidates), None,
                                  self.state, self.confidence, self.track_id,
                                  self.target_session)
            elif self.target_lock_required:
                self.track_id = session.session_id
                match = next(
                    (candidate for candidate in candidates
                     if candidate[4] == session.tracker_id), None)
                if match is not None:
                    self.confidence, _, _, self.box, _ = match
                    self.last_seen = now
                    self.observation_stamp = message.header.stamp
                    self.state = TargetObservation.TARGET_TRACKED
                elif self.box is not None:
                    self.state = TargetObservation.TARGET_COASTING
                if self.publish_tracker_image and self.image_publisher.get_num_connections() > 0:
                    debug_data = (self.latest_image, list(candidates), self.box,
                                  self.state, self.confidence, self.track_id,
                                  self.target_session)
            else:
                if self.last_seen is not None and now - self.last_seen >= self.hard:
                    self.box = None
                    self.last_seen = None
                    self.track_id = 0
                    self.state = TargetObservation.TARGET_NONE
                match = None
                if self.box is None and candidates:
                    inside = [c for c in candidates if self.roi[0] <= c[1] <= self.roi[2] and self.roi[1] <= c[2] <= self.roi[3]]
                    match = max(inside or candidates, key=lambda c: c[0])
                elif self.box is not None and candidates:
                    best = max(candidates, key=lambda c: iou(self.box, c[3]))
                    if iou(self.box, best[3]) >= self.iou_min:
                        match = best
                if match:
                    if self.box is None:
                        self.track_sequence = (self.track_sequence % 4294967295) + 1
                        self.track_id = self.track_sequence
                    self.confidence, _, _, self.box, _ = match
                    self.last_seen = now
                    self.observation_stamp = message.header.stamp
                    self.state = TargetObservation.TARGET_TRACKED
                elif self.box is not None:
                    self.state = TargetObservation.TARGET_COASTING
                if self.publish_tracker_image and self.image_publisher.get_num_connections() > 0:
                    debug_data = (self.latest_image, list(candidates), self.box,
                                  self.state, self.confidence, self.track_id,
                                  self.target_session)
        if debug_data and debug_data[0] is not None:
            self.publish_debug_image(*debug_data)

    def publish_debug_image(self, image_message, candidates, locked_box, state,
                            confidence, track_id, target_session):
        try:
            image = self.bridge.imgmsg_to_cv2(image_message, desired_encoding="bgr8")
        except CvBridgeError as error:
            rospy.logwarn_throttle(5.0, "Cannot convert tracker image: %s", error)
            return

        height, width = image.shape[:2]
        scale_x, scale_y = width / self.width, height / self.height
        rx1, ry1, rx2, ry2 = self.roi
        cv2.rectangle(image, (int(rx1 * scale_x), int(ry1 * scale_y)),
                      (int(rx2 * scale_x), int(ry2 * scale_y)), (255, 255, 255), 2)
        cv2.line(image, (width // 2, 0), (width // 2, height), (255, 0, 255), 2)

        for score, _cx, _cy, box, detector_id in candidates:
            x1, y1, x2, y2 = box
            cv2.rectangle(image, (int(x1 * scale_x), int(y1 * scale_y)),
                          (int(x2 * scale_x), int(y2 * scale_y)), (0, 180, 0), 1)
            short_id = detector_id[-12:] if detector_id else "untracked"
            cv2.putText(image, "{} {:.2f} id={}".format(
                            self.target_class, score, short_id),
                        (int(x1 * scale_x), max(18, int(y1 * scale_y) - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1, cv2.LINE_AA)

        state_names = {
            TargetObservation.TARGET_NONE: "NONE",
            TargetObservation.TARGET_TRACKED: "TRACKED",
            TargetObservation.TARGET_COASTING: "COASTING",
        }
        if locked_box is not None:
            x1, y1, x2, y2 = locked_box
            center_x = int(0.5 * (x1 + x2) * scale_x)
            center_y = int(0.5 * (y1 + y2) * scale_y)
            color = (0, 255, 255) if state == TargetObservation.TARGET_TRACKED else (0, 165, 255)
            cv2.rectangle(image, (int(x1 * scale_x), int(y1 * scale_y)),
                          (int(x2 * scale_x), int(y2 * scale_y)), color, 3)
            cv2.circle(image, (center_x, center_y), 6, color, -1)
            cv2.line(image, (width // 2, center_y), (center_x, center_y), color, 2)
            bearing = -math.atan(math.tan(self.fov / 2.0) *
                                 2.0 * (0.5 * (x1 + x2) - self.width / 2.0) / self.width)
            label = "{} id={} conf={:.2f} bearing={:+.1f}deg".format(
                state_names[state], track_id, confidence, math.degrees(bearing))
        else:
            label = state_names[state]
        session_label = None
        if self.target_lock_required:
            session_name = target_session.state_name if target_session is not None else "STALE"
            session_id = target_session.session_id if target_session is not None else 0
            gesture_names = {
                TargetSession.GESTURE_NONE: "NONE",
                TargetSession.GESTURE_LEFT_ONLY: "LEFT",
                TargetSession.GESTURE_RIGHT_ONLY: "RIGHT",
                TargetSession.GESTURE_BOTH: "BOTH",
                TargetSession.GESTURE_AMBIGUOUS: "AMBIGUOUS",
            }
            gesture = (
                gesture_names.get(target_session.gesture, "UNKNOWN")
                if target_session is not None else "NONE")
            frames = target_session.gesture_frames if target_session is not None else 0
            session_label = "session={} {} gesture={} frames={}".format(
                session_id, session_name, gesture, frames)
        cv2.putText(image, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 255), 2, cv2.LINE_AA)
        if session_label is not None:
            cv2.putText(image, session_label, (12, 55),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 255), 2, cv2.LINE_AA)

        output = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
        output.header = image_message.header
        self.image_publisher.publish(output)

    def on_timer(self, _event):
        if rospy.is_shutdown():
            return
        now = time.monotonic()
        with self.lock:
            if self.shutdown_requested:
                return
            session = self.current_session_locked(now)
            if (self.target_lock_required
                    and (session is None
                         or session.state
                         == TargetSession.STATE_REIDENTIFYING)):
                self.box = None
                self.last_seen = None
                self.track_id = (
                    session.session_id if session is not None else 0)
                self.state = TargetObservation.TARGET_NONE
            elif self.last_seen is None or now - self.last_seen >= self.hard:
                self.box = None
                self.last_seen = None
                self.track_id = (
                    session.session_id
                    if self.target_lock_required and session is not None else 0)
                self.state = TargetObservation.TARGET_NONE
            elif now - self.last_seen > self.grace:
                self.state = TargetObservation.TARGET_COASTING
            message = TargetObservation()
            message.header.stamp = (
                self.observation_stamp
                if self.observation_stamp != rospy.Time(0) else rospy.Time.now())
            message.header.frame_id = self.camera_frame
            message.track_id = self.track_id
            message.state = self.state
            if self.box:
                message.center_x = 0.5 * (self.box[0] + self.box[2])
                message.box_height = self.box[3] - self.box[1]
                # Image u grows right, while REP-103 base_link y grows left.
                message.bearing = -math.atan(math.tan(self.fov / 2.0) * 2.0 * (message.center_x - self.width / 2.0) / self.width)
                message.confidence = self.confidence
        if self.shutdown_requested or rospy.is_shutdown():
            return
        try:
            self.publisher.publish(message)
        except rospy.ROSException:
            # Publisher teardown can race with a timer callback that already
            # left the state lock. Live publisher failures must remain visible.
            if not (self.shutdown_requested or rospy.is_shutdown()):
                raise


def main():
    rospy.init_node("target_tracker_node")
    TargetTracker()
    rospy.spin()


if __name__ == "__main__":
    main()
