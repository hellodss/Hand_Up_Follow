# Go2 跟随系统策略化架构

系统使用一条长期主干，通过策略配置选择感知源。当前已实现 `visual_range` 和
`uwb_primary` 两套策略，共用定位、决策与控制接口。

```mermaid
flowchart LR
  CAM[usb_cam] --> YOLO[yolo_node]
  YOLO -->|detections| TRACK[target_tracker]
  TRACK -->|TargetObservation| LOC[target_localization]
  RANGE[range adapter] -->|RangeState| LOC
  LOC -->|TrackedTarget: visual_target| BM[behavior_manager]
  UWB[UwbState] --> ADAPTER[uwb_target_adapter]
  ADAPTER -->|TrackedTarget: owner_target| BM
  BM -->|SelectedTarget: target + source + mode| DEC[follow_decision]
  DEC -->|FollowCommand| CTRL[follow_controller]
  CTRL -->|Twist| BASE[cmd_vel]
  STATUS[follow_status] --> DIAG[follow/status]
  BM --> STATUS
  DEC --> STATUS
  CTRL --> STATUS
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

UWB 主导入口：

```bash
roslaunch go2_follow uwb_primary_follow.launch
```

没有硬件时默认启动 `available=false` 占位节点。真实 UWB 发布 `/uwb/state` 时使用
`use_uwb_placeholder:=false`。

## 接口和行为

- `TargetObservation`：tracker 输出方位、置信度及 TRACKED/COASTING/NONE。
- `RangeState`：UWB、深度相机、雷达或测试常量提供距离。
- `TrackedTarget`：同一消息包含 `pose/state/source/valid/confidence/variance`。
- `SelectedTarget`：同一消息包含策略、行为模式和完整目标。
- `FollowCommand`：控制器使用的速度意图与安全状态。

原先 pose、valid、observation 分别回调，可能拼接不同时刻的数据。现在定位与策略输出均为
原子消息，决策节点只有一个输入。

`visual_range` 中相机决定身份和方位，测距源提供距离，定位节点计算
`x=d*cos(bearing)`、`y=d*sin(bearing)`。有效目标始终属于持续 `FOLLOW`；进入距离死区时
速度自然变为零，但不会被误标为一次性 `APPROACH` 任务。目标丢失后进入 `IDLE`。

短暂漏检仍使用受限并衰减的 COASTING；确认丢失或超时立即停车。

`uwb_primary` 将 UWB 的距离和方向转换为 `/follow/owner_target`：FOLLOW 使用 owner target；
视觉连续有效 `visual_acquire_time` 后切到 visual target 做精确 APPROACH；视觉丢失后回退到
owner target。到达视觉目标死区时 HOLD，但目标再次移动会立即恢复 APPROACH，不使用固定冷却。
来源选择和状态转换只由 `behavior_manager_node` 完成。

## 行为模式语义

行为模式、目标来源和安全权限是三组独立状态：

| 模式 | 含义 | 是否允许输出 `/cmd_vel` |
|---|---|---|
| `IDLE` | 没有有效目标或任务 | 否 |
| `FOLLOW` | 持续跟随普通目标 | 是 |
| `APPROACH` | 临时接近任务目标 | 是 |
| `HOLD` | 已到达任务目标，稳定停车 | 否 |
| `ACTION` | 执行声音、姿态或其他交互 | 否 |

`visual_range` 的视觉目标是普通跟随目标，因此使用 `FOLLOW`。`uwb_primary` 的 UWB owner
target 使用 `FOLLOW`，而该策略中的视觉目标被视为临时任务目标，因此使用 `APPROACH`。
`ACTION` 当前只定义了接口和安全停车语义，动作执行器将在独立任务层中接入。

目标来源通过 `VISUAL_RANGE`、`UWB` 或 `NONE` 单独表达；`armed` 与 `emergency_stop` 仍由
控制安全层独立处理。模式常量在尚未接入正式底盘时版本化为：

```text
IDLE=0, FOLLOW=1, APPROACH=2, HOLD=3, ACTION=4
```

## 安全启停与诊断

控制器默认 `armed_on_start: false`。未解锁时仍执行感知、策略和速度计算，但最终 `/cmd_vel`
保持为零。`/follow/set_armed` 用于解锁或上锁，`/follow/set_emergency_stop` 用于急停；急停会
同时清除 armed，且急停未解除时拒绝重新解锁。

`/follow/status` 汇总策略、模式、目标来源、各输入有效性与年龄、目标距离/方位、请求速度、
实际输出速度和停车原因。常见 `stop_reason` 为 `disarmed`、`emergency_stop`、
`selected_target_stale`、`no_valid_target`、`hold` 和 `action`。`mode_name` 与
`selected_source_name` 提供可直接阅读的状态名称。

功能在短期分支开发，先同步至 Jetson 编译和运行测试，通过后才提交并推送 GitHub，最后合并回 `main`。

## 协议迁移与当前限制

本阶段重排了 `SelectedTarget` 与 `FollowCommand` 的模式数值，并增加 `FollowStatus` 字段，ROS 消息
MD5 已改变。部署时必须停止全部旧节点、重新编译整个工作区，并同步升级外部生产者与消费者；
旧 rosbag 不能直接作为新消息回放。尤其禁止让绕过 ROS MD5 校验的旧桥接继续发送模式数字。

TF 只用于显示和调试。目标失效后，TF 缓存仍可能短暂查到旧的 `selected_target`，控制逻辑必须
以 `/follow/selected_target` 的时间戳、`valid` 和 `mode` 为准，不能仅凭 TF 驱动机器人。

当前 `uwb_primary` 尚未实现身份识别或显式任务触发，稳定检测到的 `person` 会被当作视觉任务目标。
在接入真机前需要增加 task trigger/identity gate。`ACTION` 也只是安全停车状态；未来动作执行器
必须独立遵守 armed 与 emergency-stop，不能只依赖底盘控制器。
