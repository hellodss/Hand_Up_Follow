# yolo_ros for ROS 1 Noetic

Ultralytics YOLO integration for **ROS 1 Noetic / Ubuntu 20.04**. It supports
object detection, instance segmentation, pose estimation, oriented bounding
boxes, multi-object tracking, and optional RGB-D 3D projection.

This is a ROS 1 port of `mgonzs13/yolo_ros`. It uses `rospy`, `catkin`, ROS 1
messages/services, XML launch files, and the ROS 1 TF2 API.

## Requirements

- Ubuntu 20.04
- ROS Noetic
- Python 3.8
- A camera publishing `sensor_msgs/Image`
- Optional CUDA-capable PyTorch installation for GPU inference

Supported model families depend on the installed Ultralytics version and
include YOLOv5, YOLOv8, YOLOv9, YOLOv10, YOLOv11, YOLOv12, YOLO-World, YOLOE,
and YOLOv26 model names used by the upstream project.

## Installation

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone <this-repository-url> yolo_ros

cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro noetic

# CPU-only PyTorch (skip this and install the matching wheel for CUDA systems).
python3 -m pip install \
  torch==2.0.1+cpu torchvision==0.15.2+cpu \
  --index-url https://download.pytorch.org/whl/cpu

python3 -m pip install -r src/yolo_ros/requirements.txt

catkin_make
source devel/setup.bash
```

For GPU use, install the PyTorch build matching the machine's CUDA version
before installing `requirements.txt`. If PyTorch is not already installed,
Ultralytics may pull a large default wheel and CUDA runtime dependency set.

### Jetson Orin Nano (JetPack 5 / Ubuntu 20.04)

JetPack 5 uses NVIDIA's ARM64 PyTorch build rather than the generic PyPI
package. The following combination is tested on an Orin Nano running L4T
R35.6.4, ROS Noetic, Python 3.8, CUDA 11.4, and cuDNN 8.6:

```bash
sudo apt update
sudo apt install -y \
  nvidia-jetpack-runtime cuda-nvtx-11-4 libopenblas0 python3-pip

# Ubuntu 20.04's pip is too old to recognize newer ARM64 wheel tags.
python3 -m pip install --user pip==25.0.1

python3 -m pip install --user \
  'https://github.com/ultralytics/assets/releases/download/v0.0.0/torch-2.1.0a0+41361538.nv23.06-cp38-cp38-linux_aarch64.whl' \
  'https://github.com/ultralytics/assets/releases/download/v0.0.0/torchvision-0.16.2+c6f3977-cp38-cp38-linux_aarch64.whl'

python3 -m pip install --user -r ~/catkin_ws/src/yolo_ros/requirements.txt

cd ~/catkin_ws
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

Use a local model path to avoid downloading a model every time. FP16 reduces
memory use and is supported by the Jetson GPU:

```bash
roslaunch yolo_bringup yolo.launch \
  model:=/absolute/path/to/yolov8n.pt \
  device:=cuda:0 \
  half:=true \
  input_image_topic:=/camera/color/image_raw
```

For a UVC camera on `/dev/video0`, install `ros-noetic-usb-cam`, start this in
a second terminal, and set `input_image_topic:=/usb_cam/image_raw` above:

```bash
sudo apt install -y ros-noetic-usb-cam v4l-utils
source /opt/ros/noetic/setup.bash
rosrun usb_cam usb_cam_node \
  _video_device:=/dev/video0 \
  _image_width:=640 _image_height:=480 \
  _pixel_format:=yuyv _color_format:=yuv422p \
  _framerate:=30 _io_method:=mmap
```

Verify the CUDA installation independently of ROS:

```bash
python3 -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

## Launch

Run the default YOLOv8 model:

```bash
roslaunch yolo_bringup yolov8.launch device:=cpu
```

Run the generic launch file with a different model and camera topic:

```bash
roslaunch yolo_bringup yolo.launch \
  model:=yolo11m.pt \
  device:=cuda:0 \
  input_image_topic:=/camera/color/image_raw
```

Enable RGB-D 3D detections:

```bash
roslaunch yolo_bringup yolo.launch \
  model:=yolov8m.pt \
  use_3d:=true \
  input_image_topic:=/camera/color/image_raw \
  input_depth_topic:=/camera/aligned_depth_to_color/image_raw \
  input_depth_info_topic:=/camera/aligned_depth_to_color/camera_info \
  target_frame:=base_link
```

Other convenience launch files are:

- `yolov5.launch`
- `yolov8.launch`
- `yolov9.launch`
- `yolov10.launch`
- `yolov11.launch`
- `yolov12.launch`
- `yolov26.launch`
- `yolo-world.launch`
- `yoloe.launch`

## Topics

With the default `namespace:=yolo`:

- `/yolo/detections` (`yolo_msgs/DetectionArray`): raw YOLO detections
- `/yolo/tracking` (`yolo_msgs/DetectionArray`): tracked detections
- `/yolo/detections_3d` (`yolo_msgs/DetectionArray`): detections with 3D data
- `/yolo/dbg_image` (`sensor_msgs/Image`): annotated debug image
- `/yolo/dgb_bb_markers` (`visualization_msgs/MarkerArray`): 3D boxes
- `/yolo/dgb_kp_markers` (`visualization_msgs/MarkerArray`): 3D keypoints

Input topics are remapped through launch arguments. The default RGB input is
`/camera/rgb/image_raw`.

## Services

Enable or disable inference without stopping the node:

```bash
rosservice call /yolo/enable "data: false"
```

For YOLO-World/YOLOE models that expose `set_classes`:

```bash
rosservice call /yolo/set_classes "classes: ['person', 'forklift']"
```

## Main parameters

- `model_type`: `YOLO`, `World`, or `YOLOE`
- `model`: model name or local `.pt` path
- `device`: `cpu`, `cuda:0`, and other Ultralytics device forms
- `threshold`: confidence threshold, default `0.5`
- `iou`: NMS IoU threshold, default `0.7`
- `imgsz_height`, `imgsz_width`: inference image size
- `half`: enable FP16 inference
- `max_det`: maximum detections per image
- `augment`, `agnostic_nms`, `retina_masks`: Ultralytics inference options
- `use_tracking`: start the tracking node
- `use_3d`: start the RGB-D projection node
- `use_debug`: start annotated image/marker output
- `depth_image_units_divisor`: raw depth-to-metre divisor, usually `1000`

ROS 2 QoS parameters are intentionally absent because ROS 1 transport does
not provide the ROS 2 QoS policy model. Subscribers use bounded ROS 1 queues.

## Docker

```bash
docker build -t yolo_ros_noetic .
docker run -it --rm --net=host yolo_ros_noetic
```

The container uses `ros:noetic-ros-core` and builds the packages with
`catkin_make`.

## ROS 1 port notes

ROS 2 Lifecycle state transitions do not exist in `rospy`. Nodes therefore
load their resources at startup and release GPU memory on shutdown. Topic,
service, message, and parameter semantics otherwise remain aligned with the
upstream implementation wherever ROS 1 provides an equivalent API.

## License

GPL-3.0. See [LICENSE](LICENSE).
