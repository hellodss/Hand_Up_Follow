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
from go2_follow.msg import TargetObservation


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
        roi = rospy.get_param("~roi_norm", [0.33, 0.1, 0.67, 0.8])
        self.roi = (roi[0] * self.width, roi[1] * self.height, roi[2] * self.width, roi[3] * self.height)
        self.box = None
        self.track_sequence = secrets.randbelow(4294967295)
        self.track_id = 0
        self.confidence = 0.0
        self.last_seen = None
        self.state = TargetObservation.TARGET_NONE
        self.latest_image = None
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/target_observation", TargetObservation, queue_size=1)
        self.subscriber = rospy.Subscriber("yolo/detections", DetectionArray, self.on_detection, queue_size=1)
        self.image_subscriber = rospy.Subscriber(
            "camera/image_raw", Image, self.on_image, queue_size=1, buff_size=2**24)
        self.image_publisher = rospy.Publisher("follow/tracker_image", Image, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)

    def on_image(self, message):
        if not self.publish_tracker_image or self.image_publisher.get_num_connections() == 0:
            return
        with self.lock:
            self.latest_image = message

    def candidates(self, message):
        result = []
        for d in message.detections:
            w, h = float(d.bbox.size.x), float(d.bbox.size.y)
            if d.class_name != self.target_class or d.score < self.min_conf or h < self.min_height or w <= 0:
                continue
            cx, cy = float(d.bbox.center.position.x), float(d.bbox.center.position.y)
            result.append((float(d.score), cx, cy, (cx-w/2, cy-h/2, cx+w/2, cy+h/2)))
        return result

    def on_detection(self, message):
        candidates = self.candidates(message)
        now = time.monotonic()
        debug_data = None
        with self.lock:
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
                self.confidence, _, _, self.box = match
                self.last_seen = now
                self.state = TargetObservation.TARGET_TRACKED
            elif self.box is not None:
                self.state = TargetObservation.TARGET_COASTING
            if self.publish_tracker_image and self.image_publisher.get_num_connections() > 0:
                debug_data = (self.latest_image, list(candidates), self.box,
                              self.state, self.confidence, self.track_id)
        if debug_data and debug_data[0] is not None:
            self.publish_debug_image(*debug_data)

    def publish_debug_image(self, image_message, candidates, locked_box, state,
                            confidence, track_id):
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

        for score, _cx, _cy, box in candidates:
            x1, y1, x2, y2 = box
            cv2.rectangle(image, (int(x1 * scale_x), int(y1 * scale_y)),
                          (int(x2 * scale_x), int(y2 * scale_y)), (0, 180, 0), 1)
            cv2.putText(image, "{} {:.2f}".format(self.target_class, score),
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
        cv2.putText(image, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 255), 2, cv2.LINE_AA)

        output = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
        output.header = image_message.header
        self.image_publisher.publish(output)

    def on_timer(self, _event):
        now = time.monotonic()
        with self.lock:
            if self.last_seen is None or now - self.last_seen >= self.hard:
                self.box = None
                self.last_seen = None
                self.track_id = 0
                self.state = TargetObservation.TARGET_NONE
            elif now - self.last_seen > self.grace:
                self.state = TargetObservation.TARGET_COASTING
            message = TargetObservation()
            message.header.stamp = rospy.Time.now()
            message.header.frame_id = "camera_link"
            message.track_id = self.track_id
            message.state = self.state
            if self.box:
                message.center_x = 0.5 * (self.box[0] + self.box[2])
                message.box_height = self.box[3] - self.box[1]
                # Image u grows right, while REP-103 base_link y grows left.
                message.bearing = -math.atan(math.tan(self.fov / 2.0) * 2.0 * (message.center_x - self.width / 2.0) / self.width)
                message.confidence = self.confidence
        self.publisher.publish(message)


def main():
    rospy.init_node("target_tracker_node")
    TargetTracker()
    rospy.spin()


if __name__ == "__main__":
    main()
