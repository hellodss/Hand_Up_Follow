# go2_follow

ROS1 Noetic visual-following nodes. The package consumes YOLO detections and ends at
`geometry_msgs/Twist` on `/cmd_vel`; it contains no Unitree SDK or robot driver.

## Start only decision and control nodes

```bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch go2_follow follow.launch
```

## Start USB camera, TensorRT YOLO and following

```bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch go2_follow visual_range_follow.launch
```

The end-to-end launch uses `/dev/video0`, 640x480 and `yolov8n.engine` by default.
The fixed TensorRT network input is configured separately as 416x320 through
`inference_width` and `inference_height`; these values must match the exported engine.
Override launch arguments when needed, for example:

```bash
roslaunch go2_follow follow_with_vision.launch video_device:=/dev/video1 use_debug:=false
```

Before connecting a physical base, confirm `/cmd_vel` signs and tune the values in
`config/visual_range.yaml`. The controller stops on stale commands, target loss and shutdown.
It starts disarmed by default, so perception and decisions can be inspected without moving:

```bash
rosservice call /follow/set_armed "data: true"
rosservice call /follow/set_armed "data: false"
```

Emergency stop always disarms the controller. It must be cleared before arming again:

```bash
rosservice call /follow/set_emergency_stop "data: true"
rosservice call /follow/set_emergency_stop "data: false"
```

Inspect the complete runtime explanation with:

```bash
rostopic echo /follow/status
```

The status includes policy, mode, selected source, input ages, target distance and
bearing, requested/output velocities, armed state, emergency-stop state and stop reason.

Behavior modes have distinct semantics: `IDLE` means no active target, `FOLLOW` is
continuous tracking, `APPROACH` is a temporary task-target approach, `HOLD` is a
task-arrival stop, and `ACTION` is reserved for a stopped interaction executor. Target
source and safety state are independent. Thus `visual_range` uses FOLLOW for its visual
target, while `uwb_primary` uses FOLLOW for UWB and APPROACH for its visual task target.

Version 0.2 changes the numeric mode constants and message MD5. Stop all older nodes and
rebuild the full workspace before launch; external publishers, subscribers and recorded
bags using the older messages are not wire-compatible.

Target loss uses three states: `TARGET_TRACKED`, `TARGET_COASTING`, and `TARGET_NONE`.
Short detector misses coast with limited, decaying velocity; a loss longer than
`target_hard_timeout` or a stale command bypasses smoothing and stops immediately.
The launch `image_width` and `image_height` arguments are shared by the camera, YOLO,
and decision node so ROI calculations stay consistent at non-default resolutions.

## Target localization and replaceable range source

`target_tracker_node` converts the locked YOLO box into a bearing. `range_sensor_node`
publishes the replaceable `RangeState` interface. `target_localization_node` combines
both and publishes atomic `/follow/visual_target` plus TF `base_link -> visual_target`.
`behavior_manager_node` publishes atomic `/follow/selected_target` plus TF
`base_link -> selected_target`, so pose, validity, source and mode stay synchronized.
The default constant 1.2 m range is
for structural tests only. A real UWB, depth camera, or lidar adapter should publish
`/follow/range` with `available=true` and a current timestamp.

`follow.launch` is the logic-only entry for rosbag and synthetic inputs;
`follow_with_vision.launch` remains a compatibility alias.

## Start UWB-primary following with visual approach

Without UWB hardware, the default launch starts an `available=false` placeholder and
therefore remains safely stopped until vision selects a target:

```bash
roslaunch go2_follow uwb_primary_follow.launch
```

With a real adapter publishing `go2_follow/UwbState` on `/uwb/state`, disable the
placeholder to avoid two publishers on the same topic:

```bash
roslaunch go2_follow uwb_primary_follow.launch use_uwb_placeholder:=false
```

`uwb_target_adapter_node` converts distance and orientation to `/follow/owner_target`.
The behavior manager selects it in FOLLOW, switches to `/follow/visual_target` after a
stable visual acquisition, and falls back to the owner target after visual loss.

## Tracker debug image

When subscribed, `/follow/tracker_image` shows the ROI, image center line, detector
candidates, locked target center, tracking state, confidence, and estimated bearing.
View it with an RViz Image display or:

```bash
rqt_image_view /follow/tracker_image
```
