# Go2 跟随系统策略化架构

系统使用一条长期主干，通过策略配置选择感知源。当前已实现 `visual_range` 和
`uwb_primary` 两套策略，共用定位、决策与控制接口。

```mermaid
flowchart LR
  CAM[usb_cam] --> YOLO[yolo_node]
  YOLO -->|detections| TRACK[target_tracker]
  TRACK -->|TargetObservation| LOC[target_localization]
  RANGE[range adapter] -->|RangeState| LOC
  LOC -->|uwb_primary task candidate| TASK[task_manager]
  LOC -->|visual_range direct FOLLOW| BM[behavior_manager]
  API[start / cancel / complete] --> TASK
  TASK -->|TaskState + TaskTarget: same task_id/revision| BM[behavior_manager]
  UWB[UwbState] --> ADAPTER[uwb_target_adapter]
  ADAPTER -->|TrackedTarget: owner_target| BM
  BM -->|SelectedTarget: target + source + mode| DEC[follow_decision]
  BM -->|arrival feedback| TASK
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
        ├── follow_controller_node
        └── follow_status_node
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

该入口在上述共用感知与控制链之外启动 `task_manager_node` 和 UWB adapter；
`visual_range_follow.launch` 不启动任务管理器，因此普通纯视觉 FOLLOW 行为保持不变。

没有硬件时默认启动 `available=false` 占位节点。真实 UWB 发布 `/uwb/state` 时使用
`use_uwb_placeholder:=false`。

## 接口和行为

- `TargetObservation`：tracker 输出方位、置信度及 TRACKED/COASTING/NONE。
- `RangeState`：UWB、深度相机、雷达或测试常量提供距离。
- `TrackedTarget`：同一消息包含 `pose/state/source/valid/confidence/variance`。
- `TaskState`：任务 ID/revision、tracker 锁代次、生命周期、动作名、时长和转换原因。
- `TaskTarget`：任务 ID/revision 与其授权的视觉 `TrackedTarget` 原子绑定。
- `SelectedTarget`：同一消息包含策略、行为模式和完整目标。
- `FollowCommand`：控制器使用的速度意图与安全状态。

原先 pose、valid、observation 分别回调，可能拼接不同时刻的数据。现在定位与策略输出均为
原子消息，决策节点只有一个输入。

`visual_range` 中相机决定身份和方位，测距源提供距离，定位节点计算
`x=d*cos(bearing)`、`y=d*sin(bearing)`。有效目标始终属于持续 `FOLLOW`；进入距离死区时
速度自然变为零，但不会被误标为一次性 `APPROACH` 任务。目标丢失后进入 `IDLE`。

短暂漏检仍使用受限并衰减的 COASTING；确认丢失或超时立即停车。

`uwb_primary` 将 UWB 的距离和方向转换为 `/follow/owner_target`。没有显式 start 时，视觉候选
不能抢占控制，系统只选择 owner target 做 FOLLOW；owner 也无效时进入 IDLE。`visual_range`
策略仍将视觉作为普通 FOLLOW 目标，不受任务门控影响。

显式 start 后，`task_manager_node` 为任务分配非零 `task_id`。稳定视觉候选被封装为
`TaskTarget`，并与 `TaskState` 使用相同 `task_id + revision` 发布。`behavior_manager_node` 只有在任务处于
活动态、状态与目标均新鲜且任务 ID、revision、track ID 全部一致时，才允许视觉目标进入 APPROACH；
来自旧任务或旧状态的延迟消息不能重新打开门控。start 必须绑定调用当时已有的新鲜 TRACKED 候选；NONE、COASTING 或陈旧候选
会被拒绝，不能先留下授权再等待之后出现的任意人。

ACQUIRING、APPROACHING 或 HOLDING 中的短暂漏检仍可使用 COASTING 及受限衰减速度。超过
`task_visual_loss_timeout` 的硬丢失会使任务进入 FAILED 并关闭门控，不会在同一任务下重新锁定
另一个路人。进入 ACTION 后底盘已经锁定为零，视觉目标不再暴露给动作层，退出只由完成、取消、
急停或超时控制。任务关闭后才恢复常规 UWB FOLLOW。

到达距离和角度死区时先进入 HOLDING，只有连续保持 `task_hold_confirm_time` 才进入 ACTION；
离开死区会回到 APPROACHING。ACTION 当前只是预留交互状态，决策层和底盘控制层都会保持
`/cmd_vel=0`，尚不会实际播放声音或执行姿态动作。

## 显式任务状态机

任务管理器一次只接受一个活动任务。正常状态流为：

```text
IDLE -> ACQUIRING -> APPROACHING -> HOLDING -> ACTION -> COMPLETED -> IDLE
            |              |           |          |
            +--------------+-----------+----------+-> FAILED
            +--------------+-----------+----------+-> CANCELLED
```

| TaskState | 含义 | 视觉门控 |
|---|---|---|
| `IDLE` | 没有活动任务 | 关闭 |
| `ACQUIRING` | 确认 start 时绑定的 TRACKED 候选持续稳定 | 仅绑定候选 |
| `APPROACHING` | 接近本任务视觉目标 | 打开 |
| `HOLDING` | 已进到达区，确认稳定停留 | 打开但底盘停车 |
| `ACTION` | 等待交互动作完成，不再输出视觉目标 | 关闭且底盘停车 |
| `COMPLETED` | 动作成功完成 | 关闭 |
| `FAILED` | 获取、视觉丢失、动作或总任务超时 | 关闭 |
| `CANCELLED` | 调用方或急停取消 | 关闭 |

总任务超时覆盖所有活动状态；另有视觉消息/硬丢失超时和 ACTION 超时。终态保留
`task_terminal_state_hold` 供诊断查看，然后回到 IDLE。急停会取消活动任务，但任务取消不能替代
底盘的 `/follow/set_emergency_stop`。

正式服务 API 为：

| 服务 | 请求的关键字段 | 语义 |
|---|---|---|
| `/follow/task/start` (`StartTask`) | `request_id`, `action`, `timeout` | 仅在已有新鲜 TRACKED 候选时创建任务；相同 `request_id` 用于幂等重试，不同任务在忙时被拒绝 |
| `/follow/task/cancel` (`CancelTask`) | `task_id`, `reason` | 只取消 ID 匹配的活动任务 |
| `/follow/task/complete` (`CompleteTask`) | `task_id`, `action_success`, `detail` | 只在 ACTION 且 ID 匹配时接受；动作成功到 COMPLETED，失败到 FAILED |

早期原型在 `/follow/start_visual_task`、`/follow/cancel_task`、
`/follow/complete_action` 使用空请求的 `std_srvs/Trigger`，只能表示“操作当前任务”，无法携带
期望 `task_id`、幂等键、动作或逐任务超时。本版本不再注册这些旧 Trigger 服务；自动化和外部集成
必须使用上述自定义服务，并从响应及
`/follow/task_state` 读取结果。

## 行为模式语义

行为模式、目标来源和安全权限是三组独立状态：

| 模式 | 含义 | 是否允许输出 `/cmd_vel` |
|---|---|---|
| `IDLE` | 没有有效目标或任务 | 否 |
| `FOLLOW` | 持续跟随普通目标 | 是 |
| `APPROACH` | 临时接近任务目标 | 是 |
| `HOLD` | 已到达任务目标，稳定停车 | 否 |
| `ACTION` | 预留的停止交互阶段 | 否 |

`visual_range` 的视觉目标是普通跟随目标，因此使用 `FOLLOW`。`uwb_primary` 的 UWB owner
target 使用 `FOLLOW`；只有显式任务门控授权的视觉目标才能使用 `APPROACH`。`ACTION` 当前只
定义接口和安全停车语义，动作执行器将在独立任务层中接入。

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
实际输出速度、任务 ID/状态/action/detail/消息年龄/任务时长/剩余时间和停车原因。`/follow/task_state` 是任务生命周期的
权威话题；`/follow/task_target` 是带同一 `task_id + revision` 的授权目标。常见 `stop_reason` 为
`disarmed`、`emergency_stop`、`task_state_stale`、`selected_target_stale`、
`no_valid_target`、`hold` 和 `action`。`mode_name`、`selected_source_name` 与
`task_state_name` 提供可直接阅读的状态名称。

功能在短期分支开发，先同步至 Jetson 编译和运行测试，通过后才提交并推送 GitHub，最后合并回 `main`。

## 协议迁移与当前限制

上一阶段重排了 `SelectedTarget` 与 `FollowCommand` 的模式数值。本阶段新增 `TaskState`、
`TaskTarget` 和三个自定义服务，给 `TargetObservation`、`TrackedTarget`、`SelectedTarget` 增加
锁代次/任务关联字段，并再次扩展 `FollowStatus`；相应 ROS 类型的 MD5 已改变。部署时
必须停止全部旧节点、清理并重新编译整个工作区，同时升级所有外部生产者、消费者和服务客户端。
旧的 Trigger 客户端不能调用自定义服务，使用旧 `FollowStatus` 或旧任务目标类型的 rosbag 也不能
直接回放。`uwb_primary` 要求新鲜的任务状态心跳；没有该话题时会进入 IDLE，而不会让视觉抢占或
在不确定任务状态下继续移动。这是新的安全语义。尤其禁止让绕过 ROS MD5 校验的旧桥接继续发送
模式数字或无 task_id 的视觉目标。

TF 只用于显示和调试。目标失效后，TF 缓存仍可能短暂查到旧的 `selected_target`，控制逻辑必须
以 `/follow/selected_target` 的时间戳、`valid` 和 `mode` 为准，不能仅凭 TF 驱动机器人。

显式 start 只授权“本次 tracker 锁代次中的视觉候选”，并不证明人的真实身份。`track_id` 会在
tracker 硬丢失/重新锁定时改变，任务还会拒绝异常位置跳变；但遮挡、目标交叉时的 IoU 连续性仍不
等于 ReID。硬丢失后终止任务可避免在同一 `task_id` 下静默切换到另一个人，但需要身份保证时仍应
接入独立身份模块。`task_id` 用于进程内防止跨任务串线，不应
当作永久身份或跨重启数据库主键。

`ACTION` 也只是安全停车状态；未来声音或姿态执行器必须对 action 名称使用白名单，并独立遵守
armed 与 emergency-stop，不能只依赖底盘控制器。
