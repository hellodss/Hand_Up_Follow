# Copyright (C) 2023 Miguel Ángel González Santamarta

# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.

# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.


import math
from typing import List, Dict
from cv_bridge import CvBridge
import rospy

import torch
from ultralytics import YOLO, YOLOWorld, YOLOE
from ultralytics.engine.results import Results
from ultralytics.engine.results import Boxes
from ultralytics.engine.results import Masks
from ultralytics.engine.results import Keypoints

from std_srvs.srv import SetBool, SetBoolResponse
from sensor_msgs.msg import Image
from yolo_msgs.msg import Point2D
from yolo_msgs.msg import BoundingBox2D
from yolo_msgs.msg import Mask
from yolo_msgs.msg import KeyPoint2D
from yolo_msgs.msg import KeyPoint2DArray
from yolo_msgs.msg import Detection
from yolo_msgs.msg import DetectionArray
from yolo_msgs.srv import SetClasses, SetClassesResponse


class YoloNode:
    """
    ROS 1 node for YOLO object detection.

    This node provides real-time object detection using various YOLO models
    (YOLO, YOLOWorld, YOLOE). It subscribes to image topics and publishes
    detection results including bounding boxes, masks, and keypoints.
    """

    def __init__(self) -> None:
        """
        Initialize the YOLO node.

        Load parameters, initialize the model, and create ROS interfaces.
        """
        self.type_to_model = {"YOLO": YOLO, "World": YOLOWorld, "YOLOE": YOLOE}

        self.model_type = rospy.get_param("~model_type", "YOLO")
        self.model = rospy.get_param("~model", "yolov8m.pt")
        self.device = rospy.get_param("~device", "cuda:0")
        self.fuse_model = rospy.get_param("~fuse_model", False)
        self.yolo_encoding = rospy.get_param("~yolo_encoding", "bgr8")
        self.enable = rospy.get_param("~enable", True)
        self.threshold = float(rospy.get_param("~threshold", 0.5))
        self.keypoint_threshold = float(
            rospy.get_param("~keypoint_threshold", 0.5))
        self.iou = rospy.get_param("~iou", 0.5)
        self.imgsz_height = rospy.get_param("~imgsz_height", 640)
        self.imgsz_width = rospy.get_param("~imgsz_width", 640)
        self.half = rospy.get_param("~half", False)
        self.max_det = rospy.get_param("~max_det", 300)
        self.augment = rospy.get_param("~augment", False)
        self.agnostic_nms = rospy.get_param("~agnostic_nms", False)
        self.retina_masks = rospy.get_param("~retina_masks", False)

        if (not math.isfinite(self.threshold)
                or not 0.0 <= self.threshold <= 1.0
                or not math.isfinite(self.keypoint_threshold)
                or not 0.0 <= self.keypoint_threshold <= 1.0):
            raise rospy.ROSInitException(
                "threshold and keypoint_threshold must be finite values in [0,1]")

        if self.model_type not in self.type_to_model:
            raise ValueError(
                "Unsupported model_type '{}'; expected one of {}".format(
                    self.model_type, ", ".join(self.type_to_model)
                )
            )

        rospy.loginfo("[%s] Loading model %s", rospy.get_name(), self.model)

        try:
            self.yolo = self.type_to_model[self.model_type](self.model)
            # Only PyTorch (.pt) models support .to(); exported formats such
            # as TensorRT/ONNX handle the device inside predict() instead.
            if self.model.lower().endswith(".pt"):
                self.yolo.to(self.device)
        except FileNotFoundError:
            rospy.logfatal("Model file '%s' does not exist", self.model)
            raise

        # YOLOE does not support fusing
        if (
            self.fuse_model
            and (isinstance(self.yolo, YOLO) or isinstance(self.yolo, YOLOWorld))
            and self.model.lower().endswith(".pt")
        ):
            try:
                rospy.loginfo("Trying to fuse model...")
                self.yolo.fuse()
            except TypeError as e:
                rospy.logwarn("Error while fusing model: %s", e)

        self._pub = rospy.Publisher("detections", DetectionArray, queue_size=10)
        self.cv_bridge = CvBridge()
        self._enable_srv = rospy.Service("enable", SetBool, self.enable_cb)

        self._has_set_classes = hasattr(self.yolo, "set_classes")
        if self._has_set_classes:
            self._set_classes_srv = rospy.Service(
                "set_classes", SetClasses, self.set_classes_cb
            )

        self._sub = rospy.Subscriber(
            "image_raw",
            Image,
            self.image_cb,
            queue_size=1,
            buff_size=2**24,
        )
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("[%s] Ready", rospy.get_name())

    def shutdown(self) -> None:
        """Release CUDA memory when ROS shuts the node down."""
        if hasattr(self, "yolo"):
            del self.yolo
        if "cuda" in self.device:
            rospy.loginfo("Clearing CUDA cache")
            torch.cuda.empty_cache()

    def enable_cb(
        self,
        request,
    ) -> SetBoolResponse:
        """
        Service callback to enable or disable detection.

        @param request Service request containing enable/disable flag
        @param response Service response
        @return Service response with success status
        """
        self.enable = request.data
        return SetBoolResponse(
            success=True,
            message="YOLO enabled" if self.enable else "YOLO disabled",
        )

    def parse_hypothesis(self, results: Results) -> List[Dict]:
        """
        Parse detection hypotheses from YOLO results.

        Extracts class IDs, class names, and confidence scores from detection results.

        @param results YOLO detection results
        @return List of dictionaries containing class information and scores
        """

        hypothesis_list = []

        if results.boxes:
            box_data: Boxes
            for box_data in results.boxes:
                hypothesis = {
                    "class_id": int(box_data.cls),
                    "class_name": self.yolo.names[int(box_data.cls)],
                    "score": float(box_data.conf),
                }
                hypothesis_list.append(hypothesis)

        elif results.obb:
            for i in range(results.obb.cls.shape[0]):
                hypothesis = {
                    "class_id": int(results.obb.cls[i]),
                    "class_name": self.yolo.names[int(results.obb.cls[i])],
                    "score": float(results.obb.conf[i]),
                }
                hypothesis_list.append(hypothesis)

        return hypothesis_list

    def parse_boxes(self, results: Results) -> List[BoundingBox2D]:
        """
        Parse bounding boxes from YOLO results.

        Converts YOLO bounding box format to ROS BoundingBox2D messages.
        Supports both regular boxes and oriented bounding boxes (OBB).

        @param results YOLO detection results
        @return List of BoundingBox2D messages
        """

        boxes_list = []

        if results.boxes:
            box_data: Boxes
            for box_data in results.boxes:

                msg = BoundingBox2D()

                # Get boxes values
                box = box_data.xywh[0]
                msg.center.position.x = float(box[0])
                msg.center.position.y = float(box[1])
                msg.size.x = float(box[2])
                msg.size.y = float(box[3])

                # Append msg
                boxes_list.append(msg)

        elif results.obb:
            for i in range(results.obb.cls.shape[0]):
                msg = BoundingBox2D()

                # Get boxes values
                box = results.obb.xywhr[i]
                msg.center.position.x = float(box[0])
                msg.center.position.y = float(box[1])
                msg.center.theta = float(box[4])
                msg.size.x = float(box[2])
                msg.size.y = float(box[3])

                # Append msg
                boxes_list.append(msg)

        return boxes_list

    def parse_masks(self, results: Results) -> List[Mask]:
        """
        Parse segmentation masks from YOLO results.

        Converts YOLO mask format to ROS Mask messages containing polygon points.

        @param results YOLO detection results
        @return List of Mask messages
        """

        masks_list = []

        def create_point2d(x: float, y: float) -> Point2D:
            p = Point2D()
            p.x = x
            p.y = y
            return p

        mask: Masks
        for mask in results.masks:

            msg = Mask()

            msg.data = [
                create_point2d(float(ele[0]), float(ele[1]))
                for ele in mask.xy[0].tolist()
            ]
            msg.height = results.orig_img.shape[0]
            msg.width = results.orig_img.shape[1]

            masks_list.append(msg)

        return masks_list

    def parse_keypoints(self, results: Results) -> List[KeyPoint2DArray]:
        """
        Parse keypoints from YOLO results.

        Extracts keypoint positions and confidence scores, filtering by threshold.

        @param results YOLO detection results
        @return List of KeyPoint2DArray messages
        """

        keypoints_list = []

        points: Keypoints
        for points in results.keypoints:

            msg_array = KeyPoint2DArray()

            if points.conf is None:
                continue

            for kp_id, (p, conf) in enumerate(zip(points.xy[0], points.conf[0])):

                if conf >= self.keypoint_threshold:
                    msg = KeyPoint2D()

                    msg.id = kp_id + 1
                    msg.point.x = float(p[0])
                    msg.point.y = float(p[1])
                    msg.score = float(conf)

                    msg_array.data.append(msg)

            keypoints_list.append(msg_array)

        return keypoints_list

    def image_cb(self, msg: Image) -> None:
        """
        Image callback for processing detections.

        Receives images, runs YOLO inference, parses results, and publishes detections.

        @param msg Image message to process
        """

        if self.enable:

            # Convert image + predict
            cv_image = self.cv_bridge.imgmsg_to_cv2(
                msg, desired_encoding=self.yolo_encoding
            )
            results = self.yolo.predict(
                source=cv_image,
                verbose=False,
                stream=False,
                conf=self.threshold,
                iou=self.iou,
                imgsz=(self.imgsz_height, self.imgsz_width),
                half=self.half,
                max_det=self.max_det,
                augment=self.augment,
                agnostic_nms=self.agnostic_nms,
                retina_masks=self.retina_masks,
                device=self.device,
            )
            results: Results = results[0].cpu()

            if results.boxes or results.obb:
                hypothesis = self.parse_hypothesis(results)
                boxes = self.parse_boxes(results)

            if results.masks:
                masks = self.parse_masks(results)

            if results.keypoints:
                keypoints = self.parse_keypoints(results)

            # Create detection msgs
            detections_msg = DetectionArray()

            for i in range(len(results)):

                aux_msg = Detection()

                if (results.boxes or results.obb) and hypothesis and boxes:
                    aux_msg.class_id = hypothesis[i]["class_id"]
                    aux_msg.class_name = hypothesis[i]["class_name"]
                    aux_msg.score = hypothesis[i]["score"]

                    aux_msg.bbox = boxes[i]

                if results.masks and masks:
                    aux_msg.mask = masks[i]

                if results.keypoints and keypoints:
                    aux_msg.keypoints = keypoints[i]

                detections_msg.detections.append(aux_msg)

            # Publish detections
            detections_msg.header = msg.header
            self._pub.publish(detections_msg)

            del results
            del cv_image

    def set_classes_cb(
        self,
        req,
    ) -> SetClassesResponse:
        """
        Service callback to set detection classes (YOLOWorld only).

        Updates the classes that the model should detect.

        @param req Service request containing list of class names
        @param res Service response
        @return Service response
        """

        try:
            rospy.loginfo("Setting classes: %s", req.classes)
            self.yolo.set_classes(req.classes)
            rospy.loginfo("New classes: %s", self.yolo.names)
        except Exception as e:
            rospy.logerr("Error setting classes: %s", e)
        return SetClassesResponse()


def main():
    rospy.init_node("yolo_node")
    YoloNode()
    rospy.spin()
