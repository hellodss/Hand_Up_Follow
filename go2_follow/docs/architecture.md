# Go2 跟随系统策略化架构

系统使用一条长期主干，通过策略配置选择感知源。第一阶段实现 `visual_range`；
`uwb_primary` 的配置契约已保留，等 owner-target 适配器和转换测试完成后启用。

```mermaid
flowchart LR
  CAM[usb_cam] --> YOLO[yolo_node]
  YOLO -->|detections| TRACK[target_tracker]
  TRACK -->|TargetObservation| LOC[target_localization]
  RANGE[range adapter] -->|RangeState| LOC
  LOC -->|TrackedTarget: visual_target| BM[behavior_manager]
  OWNER[future owner-target adapter] -.->|TrackedTarget: owner_target| BM
  BM -->|SelectedTarget: target + source + mode| DEC[follow_decision]
  DEC -->|FollowCommand| CTRL[follow_controller]
  CTRL -->|Twist| BASE[cmd_vel]
  LOC --> TF1[base_link → visual_target]
  BM --> TF2[base_link → selected_target]
```

## Launch 结构

```text
visual_range_follow.launch
├── usb_cam_node
├── yolo_bringup/yolo.launch
└── follow.launch
    ├── range_sensor_node
    ├── target_tracker_node
    ├── target_localization_node
    └── follow_core.launch
        ├── behavior_manager_node
        ├── follow_decision_node
        └── follow_controller_node
```

完整入口：

```bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch go2_follow visual_range_follow.launch
```

`follow.launch` 是逻辑链入口；`follow_with_vision.launch` 是旧命令兼容别名。

## 接口和行为

- `TargetObservation`：tracker 输出方位、置信度及 TRACKED/COASTING/NONE。
- `RangeState`：UWB、深度相机、雷达或测试常量提供距离。
- `TrackedTarget`：同一消息包含 `pose/state/source/valid/confidence/variance`。
- `SelectedTarget`：同一消息包含策略、行为模式和完整目标。
- `FollowCommand`：控制器使用的速度意图与安全状态。

原先 pose、valid、observation 分别回调，可能拼接不同时刻的数据。现在定位与策略输出均为
原子消息，决策节点只有一个输入。

`visual_range` 中相机决定身份和方位，测距源提供距离，定位节点计算
`x=d*cos(bearing)`、`y=d*sin(bearing)`。策略层决定 APPROACH/HOLD，决策层计算速度，控制层
负责限幅、平滑和 watchdog。

目标进入死区立即 HOLD；再次离开死区立即恢复 APPROACH。旧实现固定 HOLD 3 秒并冷却 30 秒
的逻辑已移除。短暂漏检仍使用受限并衰减的 COASTING；确认丢失或超时立即停车。

`uwb_primary` 后续把完整 owner pose 适配为 `/follow/owner_target`：FOLLOW 使用 owner target，
视觉可靠时切到 visual target 做精确 APPROACH，完成后回到 owner target。来源选择和状态转换只由
`behavior_manager_node` 完成。

功能在短期分支开发，先同步至 Jetson 编译和运行测试，通过后才提交并推送 GitHub，最后合并回 `main`。
