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
  API[start / cancel] --> TASK
  TASK -->|TaskState + TaskTarget: same task_id/revision| BM[behavior_manager]
  TASK -->|ACTION edge: task_id + revision + action| ACTION[action_executor]
  SAFETY[SafetyState + cmd_vel] --> ACTION
  ACTION -->|CompleteTask: task + safety revisions| TASK
  ACTION -->|ActionStatus| STATUS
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
        ├── task_manager_node（按配置启用）
        ├── action_executor_node（按配置启用）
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

该入口在上述共用感知与控制链之外启动 `task_manager_node`、`action_executor_node` 和 UWB adapter；
`visual_range_follow.launch` 不启动任务管理器，因此普通纯视觉 FOLLOW 行为保持不变。

UWB 入口默认传入 `use_action_executor:=true action_backend:=dry_run`。纯视觉、逻辑测试入口默认
`use_action_executor:=false`。执行器在 `follow_core.launch` 中是 required 节点；显式启用后若它
退出，roslaunch 会关闭同组系统，避免任务停留在无法确认的 ACTION。

没有硬件时默认启动 `available=false` 占位节点。真实 UWB 发布 `/uwb/state` 时使用
`use_uwb_placeholder:=false`。

## 接口和行为

- `TargetObservation`：tracker 输出方位、置信度及 TRACKED/COASTING/NONE。
- `RangeState`：UWB、深度相机、雷达或测试常量提供距离。
- `TrackedTarget`：同一消息包含 `pose/state/source/valid/confidence/variance`。
- `TaskState`：任务 ID/revision、tracker 锁代次、生命周期、动作名、时长和转换原因。
- `TaskTarget`：任务 ID/revision 与其授权的视觉 `TrackedTarget` 原子绑定。
- `SafetyState`：控制器发布的 armed、急停与安全状态心跳；执行器另外核验 `/cmd_vel`。
- `ActionStatus`：动作任务 ID/revision、后端、一次性派发计数、安全门控和执行结果。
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
另一个路人。进入 ACTION 后底盘已经锁定为零，视觉目标不再暴露给动作层。动作执行器只读取
动作名与任务键，不读取或驱动视觉目标；退出由具有相同 `task_id + revision` 的完成报告、取消、
急停或超时控制。任务关闭后才恢复常规 UWB FOLLOW。

到达距离和角度死区时先进入 HOLDING，只有连续保持 `task_hold_confirm_time` 才进入 ACTION；
离开死区会回到 APPROACHING。ACTION 中决策层和底盘控制层保持 `/cmd_vel=0`；当前接入的
`dry_run` 动作后端只验证一次性派发和完成握手，尚不会实际播放声音或执行姿态动作。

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
| `ACTION` | 等待白名单交互动作完成，不再输出视觉目标 | 关闭且底盘停车 |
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
| `/follow/task/complete` (`CompleteTask`) | `task_id`, `revision`, `safety_revision`, `action_success`, `detail` | 只在 ACTION、ID/revision 匹配且对应新鲜 SafetyState 仍 armed/无急停时接受；动作成功到 COMPLETED，失败到 FAILED |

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
| `ACTION` | 停止移动并执行白名单交互动作 | 否 |

`visual_range` 的视觉目标是普通跟随目标，因此使用 `FOLLOW`。`uwb_primary` 的 UWB owner
target 使用 `FOLLOW`；只有显式任务门控授权的视觉目标才能使用 `APPROACH`。`ACTION` 当前只
由独立动作层消费；当前 `dry_run` 后端仅验证流程，不产生物理动作。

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

上一阶段新增 `TaskState`、`TaskTarget` 与任务服务；本阶段新增 `SafetyState`、`ActionStatus`，
并给 `CompleteTask` 请求加入 task revision 与 SafetyState revision。相应 ROS 类型的 MD5 已改变。部署时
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

## ACTION 执行器与一次性语义

`TaskState` 是动作请求的权威来源，不再增加一个可能与任务状态不同步的 ActionRequest 话题。
执行器只在观察到活动任务进入 ACTION 的边沿时认领 `(task_id, revision, action)`。相同状态的
25 Hz 心跳、迟到消息或重复回调不会再次派发。执行结果通过带相同 task ID/revision 的
`CompleteTask` 回写；任务管理器拒绝旧任务 revision，也核对新鲜 SafetyState 的 revision、armed 和急停状态，
执行器还把派发时的安全 revision 绑定到本次执行；revision 变化会取消动作。因此在同一 ROS
进程链可观察到的安全状态变化中，旧执行器或延迟回调不能关闭任务。ROS 与未来机器人硬件接口之间
仍不是分布式事务，物理后端还必须依赖机器人侧仲裁、neutral 确认和 TTL watchdog。

派发前同时要求：action 在 `action_allowed_actions` 白名单中、执行器 enabled、后端 ready、
`SafetyState` 与 `/cmd_vel` 新鲜、armed 为真、急停为假，而且速度低于
`action_zero_velocity_threshold` 并连续保持 `action_zero_guard_time`。任一条件在运行中失效，
执行器取消并报告失败；它不能依赖“模式应该已经停车”这一假设。`/follow/action_status` 持续公开
BLOCKED/CLAIMED/RUNNING/REPORTING/SUCCEEDED/FAILED/CANCELLED 以及门控细节。

执行器将已认领/终结的键原子持久化到 `action_journal_path`，并对同路径持有进程级文件锁，防止两个
执行器实例共享 journal 后重复派发。若进程启动时只看到锁存的 ACTION，
却没有在本进程观察到合法的 HOLDING→ACTION 新 revision 边沿，则保持 BLOCKED、不派发也不冒充完成；
任务随后由 ACTION 超时、取消或人工处置关闭。这样不会在进程重启后自动重放可能已经发生的物理动作。默认路径是
`/home/sfnj/.ros/go2_follow/action_executor_journal.json`；目录必须可写，而且多台机器人不能共享同一
journal 文件。条目数量由 `action_journal_max_entries` 限制。

当前唯一实现的 backend 是 `dry_run`：等待短暂配置时长后完成任务，但不调用音频、灯光、姿态或
Unitree 运动接口。目标 Jetson 当前没有 `unitree_sdk2py`、`go2_webrtc_driver`/WebRTC 音频依赖，
因此本阶段没有真实 `Hello()` 或音频播放后端，也不会把 dry-run 报告描述为机器人真实动作成功。
未来接入物理后端时必须独立做硬件安全审查，默认 disabled，并保持相同白名单、零速门控、急停、
超时、取消和 journal 约束。
