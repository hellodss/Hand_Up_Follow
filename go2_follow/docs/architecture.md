# Go2 视觉跟随系统：架构与主要优化说明

## 1. 文档目的

本文说明 `/home/sfnj/follow_ws` 中 `go2_follow` 包的当前 ROS1 Noetic 架构、相较参考单体程序的主要优化、节点之间的数据关系，以及后续接入 UWB、深度相机或其他测距传感器的方法。

当前系统最终输出止于标准 ROS 速度话题 `/cmd_vel`，不包含 Unitree SDK 或 Go2 真机驱动。

---

## 2. 总体架构

系统将视觉检测、目标跟踪、距离测量、坐标融合、行为决策和速度控制拆为独立 ROS 节点。

```mermaid
flowchart LR
    CAM["/usb_cam<br/>USB相机"]
    YOLO["/yolo/yolo_node<br/>TensorRT检测"]
    TRACKER["/target_tracker_node<br/>目标筛选与IoU锁定"]
    RANGE["/range_sensor_node<br/>可替换测距源"]
    LOCALIZATION["/target_localization_node<br/>方向与距离融合"]
    TF["动态TF<br/>base_link → follow_target"]
    POSE["/follow/target_pose<br/>PoseStamped"]
    DECISION["/follow_decision_node<br/>状态机与米制速度决策"]
    CONTROLLER["/follow_controller_node<br/>限幅、平滑与安全watchdog"]
    BASE["/cmd_vel<br/>底盘Bridge或仿真"]

    CAM -->|/usb_cam/image_raw| YOLO
    YOLO -->|/yolo/detections| TRACKER
    TRACKER -->|/follow/target_observation| LOCALIZATION
    RANGE -->|/follow/range| LOCALIZATION
    LOCALIZATION --> TF
    LOCALIZATION --> POSE
    LOCALIZATION -->|/follow/target_valid| DECISION
    TRACKER -->|/follow/target_observation| DECISION
    POSE --> DECISION
    DECISION -->|/follow/command| CONTROLLER
    CONTROLLER --> BASE
```

---

## 3. Launch 启动结构

完整系统入口：

```bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch go2_follow follow_with_vision.launch
```

Launch 调用关系：

```text
follow_with_vision.launch
├── usb_cam/usb_cam_node
├── include yolo_bringup/launch/yolo.launch
│   ├── /yolo/yolo_node
│   └── /yolo/debug_node（use_debug=true时）
└── include go2_follow/launch/follow.launch
    ├── /range_sensor_node
    ├── /target_tracker_node
    ├── /target_localization_node
    ├── /follow_decision_node
    └── /follow_controller_node
```

只启动跟随逻辑，不启动相机与 YOLO：

```bash
roslaunch go2_follow follow.launch
```

该方式适合 rosbag、模拟检测、外部相机和独立 YOLO 节点测试。

---

## 4. 节点职责

### 4.1 `target_tracker_node`

输入：

- `/yolo/detections`，类型 `yolo_msgs/DetectionArray`

输出：

- `/follow/target_observation`，类型 `go2_follow/TargetObservation`

职责：

- 筛选目标类别，默认 `person`。
- 过滤低置信度和过小检测框。
- 优先获取 ROI 内的候选目标。
- 通过 IoU 关联保持同一目标，降低多人场景下的目标跳变。
- 将图像水平坐标转换为近似方位角。
- 维护 `TARGET_TRACKED`、`TARGET_COASTING` 和 `TARGET_NONE` 三种目标状态。

坐标符号遵循 ROS REP-103：

```text
base_link +x：前方
base_link +y：左方
图像 +u：右方
```

因此图像右侧目标对应负方位角和负 `angular.z`。

### 4.2 `range_sensor_node`

输出：

- `/follow/range`，类型 `go2_follow/RangeState`

职责：

- 为目标定位提供距离数据。
- 屏蔽 UWB、深度相机、激光雷达等硬件差异。
- 当前测试阶段使用固定距离 `1.2m`。

当前固定距离只用于验证节点、TF 和转向链路，不适合真实前后移动。

### 4.3 `target_localization_node`

输入：

- `/follow/target_observation`
- `/follow/range`

输出：

- `/follow/target_pose`，类型 `geometry_msgs/PoseStamped`
- `/follow/target_valid`，类型 `std_msgs/Bool`
- 动态 TF：`base_link → follow_target`

融合计算：

```python
target_x = distance * cos(bearing)
target_y = distance * sin(bearing)
```

只有目标和距离都有效时才发布目标 Pose 与动态 TF。目标丢失或距离消息超时后，`target_valid=false`，不会继续刷新陈旧 TF。

### 4.4 `follow_decision_node`

输入：

- `/follow/target_pose`
- `/follow/target_valid`
- `/follow/target_observation`

输出：

- `/follow/command`，类型 `go2_follow/FollowCommand`

职责：

- 使用 `base_link` 下的米制目标坐标计算距离误差和方向误差。
- 执行 `FOLLOW → APPROACH → HOLD` 状态机。
- 对短暂目标丢失输出受限、逐渐衰减的速度。

主要计算：

```python
distance = hypot(target_x, target_y)
heading = atan2(target_y, target_x)
distance_error = distance - desired_distance

vx = k_distance * distance_error
wz = k_heading * heading
```

### 4.5 `follow_controller_node`

输入：

- `/follow/command`

输出：

- `/cmd_vel`，类型 `geometry_msgs/Twist`

职责：

- 速度限幅。
- 正常运动时执行低通滤波和加速度限制。
- 命令超时、确认目标丢失、HOLD 或节点退出时立即输出零速度。
- 不再直接订阅 UWB，避免控制层与传感器硬件耦合。

---

## 5. 消息与话题

| 话题 | 消息类型 | 发布者 | 订阅者 |
|---|---|---|---|
| `/usb_cam/image_raw` | `sensor_msgs/Image` | `usb_cam` | `yolo_node` |
| `/yolo/detections` | `yolo_msgs/DetectionArray` | `yolo_node` | `target_tracker_node` |
| `/follow/target_observation` | `go2_follow/TargetObservation` | `target_tracker_node` | `target_localization_node`、`follow_decision_node` |
| `/follow/range` | `go2_follow/RangeState` | `range_sensor_node` 或真实传感器适配器 | `target_localization_node` |
| `/follow/target_pose` | `geometry_msgs/PoseStamped` | `target_localization_node` | `follow_decision_node` |
| `/follow/target_valid` | `std_msgs/Bool` | `target_localization_node` | `follow_decision_node` |
| `/follow/command` | `go2_follow/FollowCommand` | `follow_decision_node` | `follow_controller_node` |
| `/cmd_vel` | `geometry_msgs/Twist` | `follow_controller_node` | 底盘 Bridge 或仿真 |

### `RangeState.msg`

```text
std_msgs/Header header
float32 range
float32 variance
bool available
string source
```

### `TargetObservation.msg`

```text
uint8 TARGET_NONE=0
uint8 TARGET_TRACKED=1
uint8 TARGET_COASTING=2

std_msgs/Header header
uint8 state
float32 bearing
float32 confidence
float32 center_x
float32 box_height
```

---

## 6. 主要优化点

### 6.1 从单体程序改为 ROS 节点化

参考项目通过共享字典和后台线程传递数据。当前系统改为 ROS 消息和话题，使每个模块可以单独启动、替换、录包和测试。

### 6.2 检测、跟踪、定位、决策和控制解耦

原来的 bbox 直接控制速度被拆分为：

```text
检测框 → 目标方位 → 目标坐标 → 跟随决策 → 速度输出
```

每层具有明确的数据语义，便于定位问题和替换算法。

### 6.3 距离传感器可替换

UWB 被视为一种距离传感器，而不是控制器的一部分。未来以下传感器只需适配为 `RangeState`：

- UWB
- 深度相机
- 双目相机
- 激光雷达
- 超声波或其他测距模块

定位、决策和控制节点不需要修改。

### 6.4 引入动态目标 TF

目标被表达为：

```text
base_link → follow_target
```

跟随算法从像素经验控制升级为米制坐标控制，并可通过 RViz、TF 工具、导航系统直接使用。

### 6.5 平滑性和安全性兼顾

目标状态分为：

```text
TRACKED：正常跟踪
COASTING：短暂漏检，受限并衰减
NONE：确认丢失，立即停车
```

默认参数：

```yaml
target_grace_timeout: 0.25
target_hard_timeout: 0.70
lost_velocity_decay: 0.85
lost_max_vx: 0.10
lost_max_wz: 0.30
command_timeout: 0.5
```

这样避免单帧漏检造成频繁走停，同时防止长时间使用陈旧目标继续运动。

### 6.6 分辨率参数统一

`image_width` 和 `image_height` 会同时传给：

- `usb_cam`
- YOLO
- `target_tracker_node`

修改相机分辨率后，ROI 和方位计算不会继续使用错误的 640×480 参数。

TensorRT 固定网络输入尺寸与相机/检测框坐标尺寸相互独立。当前
`yolov8n.engine` 的输入为 416×320，通过 `inference_width` 和
`inference_height` 传给 YOLO；相机及 tracker 仍使用 640×480。更换 engine 时，
必须同步修改推理尺寸参数，不能直接复用相机分辨率。

### 6.7 移除 Unitree SDK 耦合

系统不依赖：

- Unitree SDK
- `SportClient`
- `ObstaclesAvoidClient`
- WebRTC
- Go2 驱动

最终输出为标准 `/cmd_vel`，可连接真机 Bridge 或仿真底盘。

---

## 7. 当前测试配置与限制

当前配置：

```yaml
range_source: constant
constant_range: 1.2
desired_distance: 1.2
camera_horizontal_fov: 1.0471975512
base_frame: base_link
target_frame: follow_target
```

固定测距等于期望跟随距离，因此默认 `linear.x` 接近零，主要验证目标左右方位和旋转输出。

当前限制：

- 固定距离不能反映真人前后运动。
- 方位角根据图像宽度和近似水平 FOV 计算，最终应改用标定后的 `CameraInfo` 内参。
- 当前 TF 是机器人局部坐标。如果未来接入定位和导航，可进一步将目标转换到 `odom` 或 `map`。
- 在真实测距接入前，不建议让机器人执行实际前后跟随。

---

## 8. 接入真实 UWB 或其他测距传感器

真实传感器适配器需要发布：

```text
话题：/follow/range
类型：go2_follow/RangeState
```

示例语义：

```yaml
header:
  stamp: 当前测量时间
range: 1.85
variance: 0.04
available: true
source: "uwb"
```

接入时停止当前固定距离节点，或在 launch 中增加开关，启动真实适配器。其他节点无需修改。

传感器适配器应满足：

- 使用真实测量时间戳。
- 无效、超时或硬件断开时设置 `available=false`。
- `range` 单位为米。
- `variance` 表示测距方差，未知时可使用保守估计。

---

## 9. 调试与验证命令

查看测距：

```bash
rostopic echo /follow/range
```

查看目标观察：

```bash
rostopic echo /follow/target_observation
```

查看目标位姿和有效性：

```bash
rostopic echo /follow/target_pose
rostopic echo /follow/target_valid
```

查看动态 TF：

```bash
rosrun tf tf_echo base_link follow_target
```

查看控制链路：

```bash
rostopic echo /follow/command
rostopic echo /cmd_vel
```

查看节点图：

```bash
rqt_graph
```

---

## 10. 已完成验证

- `catkin_make` 编译通过。
- `rosdep check` 依赖通过。
- 完整 launch 解析通过。
- 动态 `/tf` 发布验证通过。
- 目标在图像右侧时，`base_link` 下目标 `y<0`，输出右转角速度 `wz<0`。
- 固定距离 1.2m 的测试目标被计算为约 `(x=1.188, y=-0.171)m`。
- 短暂漏检进入 COASTING 并保持目标有效。
- 长时间丢失后 `target_valid=false`，`/cmd_vel` 立即归零。

---

## 11. 后续建议

1. 接入真实 UWB 适配节点，并保留固定距离节点作为测试工具。
2. 标定相机内参，使用 `CameraInfo.fx/cx` 替代近似水平 FOV。
3. 对测距和方位加入时间同步、异常值剔除和滤波。
4. 在 RViz 中添加 `TF`、`Pose` 和 Marker 显示目标。
5. 真机测试前加入独立急停、速度仲裁和底盘级 watchdog。
6. 若接入 Mesh Navigation，将目标 Pose 转换到 `odom/map`，再生成规划目标。
