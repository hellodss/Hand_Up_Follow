# Hand-Up Follow：通用 ROS1 人员跟随框架

`hand_up_follow` 是一个与具体机器人底盘解耦的 ROS1 人员跟随框架。核心节点使用标准消息、TF 和
可重映射的 `geometry_msgs/Twist` 接口；视觉检测、测距、UWB owner target 以及底盘驱动都作为
可替换适配器接入。仓库中的 usb_cam + YOLO Pose 启动文件是参考 bringup，不是核心框架的硬依赖。

系统使用一条长期主干，通过配置选择 <code>visual_range</code> 或
<code>uwb_primary</code> 策略。第一阶段在两种策略共用的视觉链前增加
Pose + ByteTrack + 手势目标会话，只有会话管理器授权后的视觉目标才能进入行为层。第二阶段在
不改变默认行为的前提下增加可选 ReID proposal/reacquisition 协议和全局停车屏障。

> 当前状态（2026-08-20）：**感知/会话链、ReID 协议与 OSNet 后端、planner backend 路由边界、
> 隔离的 odom-frame `PlannerGoal` 目标层、SCAN-Planner 3A/3B shadow，以及 3C token-bound
> candidate 均已完成对应的隔离软件验收**。Jetson 已对当前源码完成 clean rebuild；20/20 个注册
> rostest 入口串行全量通过（`catkin_test_results`：59 tests、0 errors、0 failures、0 skipped），
> 生成的 40 份测试 XML 均可解析。任务层同时修复了 TaskState/TaskTarget
> 跨话题 revision 交接期间 HOLDING 被误判为离开保持区的问题；只有连续、同 revision 的新鲜 HOLD
> 证据才会进入 ACTION。
> `0.5.0` 的 `hand_up_follow` 包迁移也已在移走旧 `build/devel` 后完成干净构建与同一套全量回归；
> 验证时旧 `go2_follow` 包、Python 模块和生成物均不可见。
> 固定 revision 的 SCAN 已在独立 `/home/sfnj/scan_ws` 中编译并运行真实节点 shadow smoke；
> B-spline、采样 Path、隔离 raw Twist、资源采样及 planner/controller 断流诊断均通过，
> 但 SCAN 仍无任何运动权威。
> 第三阶段 3C 已增加独立的 token-bound SCAN 候选链：patched planner 只产生绑定轨迹，adapter tracker
> 只产生 `PlannerCommand`，最终只允许经过 router/controller 到 `/follow/test_cmd_vel`。该链默认整体关闭，
> 不启动原生 controller，也不允许发布真实 `/cmd_vel`。另行显式运行、未注册到 CTest 的真实 patched-overlay
> candidate smoke 也通过（2 tests、0 errors、0 failures、0 skipped）：它使用 30 Hz 合成 odom、sensor pose
> 与单点点云，在显式 arm 后仍只输出 `/follow/test_cmd_vel`，并验证 goal/odom/sensor 断流及对
> bridge/tracker/planner 的 SIGKILL 均在 0.25 s 上限内产生零 Twist。这不是实际传感器或全栈场景验收。
> Pose TensorRT engine 已实际加载，真实相机下 `/yolo/tracking` 与 `/follow/tracker_image` 约 30 Hz，
> 并观测到 opaque ByteTrack ID、Pose 关键点、手势 `LOCKED` 会话及授权目标。验证期间
> `armed=false`，控制输出重映射到 `/follow/test_cmd_vel` 且持续为零，真实 `/cmd_vel` 无发布者。
>
> 仓库已提供 OpenCV-DNN CPU ReID backend、可复现的 OSNet-x0.25 MSMT17 模型供应链和严格模型
> SHA-256 校验；模型已在 Jetson 上完成 PyTorch/OpenCV 一致性及真实 ONNX 推理验证。默认仍为
> `use_reid=false`、`reid_observe_only=true`、`reid_auto_relink=false`。隔离实验已采集一段本人和一位旁人的
> 初步分数，并在 `armed=false`、测试速度话题下连续完成 4 次同会话自动重关联；但这不是充分标定，
> **仍缺少多人同框、相似衣服、遮挡和不同光照的标注样本，也不提供生物身份或永久身份保证**。
>
> 这不代表任何真实底盘的物理运动或真实测距已经验收。当前 constant range 仍只用于链路测试；接入
> 任意物理平台前还必须选择并标定测距传感器、完成对应底盘适配器/硬件 watchdog 和受控场地测试。

## 统一 Catkin 工作空间

推荐部署结构现已收敛为**一个 Catkin 工作空间、两个独立 Git checkout**。SCAN 不是复制进
`hand_up_follow` 的单个包：上游规划核心仍保留 `plan_env -> path_searching -> bspline_opt ->
traj_utils -> scan_planner` 五个 ROS 包，`hand_up_follow_scan_adapter` 继续负责协议与安全隔离，新的
`hand_up_follow_scan_bringup` 只负责组合启动。

```text
/home/sfnj/follow_unified_ws/
├── src/
│   ├── Hand_Up_Follow/                 # 本仓库
│   │   ├── hand_up_follow/
│   │   ├── hand_up_follow_scan_adapter/
│   │   ├── hand_up_follow_scan_bringup/
│   │   └── yolo_ros/
│   └── SCAN-Planner/                   # 独立 Git checkout，固定 revision + 审计 patch
├── build/
└── devel/
```

统一工作空间只允许一份 patched ROS1 SCAN。`authority_mode=false` 保留 3B legacy/shadow 行为，
`authority_mode=true` 才进入 3C token-bound planner-only 行为；同一 source space 中不得再放第二份 clean
SCAN，也不得使用本机 ROS2/Humble 版本。工具会给 `src/simulator` 放置受管的 `CATKIN_IGNORE`，并用固定
白名单只编译本仓库六个包和 SCAN 五个规划包，不构建上游 simulator/robot-description 工具。

在已经把本仓库 clean clone 到上述 `src/Hand_Up_Follow` 后执行：

```bash
source /opt/ros/noetic/setup.bash
cd /home/sfnj/follow_unified_ws/src/Hand_Up_Follow/hand_up_follow_scan_adapter
python3 tools/scan_unified_workspace.py static-check
python3 tools/scan_unified_workspace.py prepare-scan \
  --workspace /home/sfnj/follow_unified_ws
python3 tools/scan_unified_workspace.py build \
  --workspace /home/sfnj/follow_unified_ws
python3 tools/scan_unified_workspace.py runtime-check \
  --workspace /home/sfnj/follow_unified_ws
```

构建后只需 source 一层：

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_unified_ws/devel/setup.bash
```

完整 3B 与 3C 分别由下面两个 default-off bringup 入口组合；一次只能启用其中一个：

```bash
# 3B：完整视觉链 + shadow adapter + legacy SCAN runtime
roslaunch hand_up_follow_scan_bringup visual_range_scan_shadow_full.launch \
  enabled:=true

# 3C：完整视觉链 + authority bridge/tracker + patched planner-only runtime
roslaunch hand_up_follow_scan_bringup visual_range_scan_candidate_full.launch \
  enabled:=true
```

3B 的 raw Twist 仍固定隔离在 `/follow/scan/raw_cmd_vel`；3C 不启动上游 legacy controller，唯一核心
Twist 仍固定在 `/follow/test_cmd_vel` 且默认 disarmed。历史 `/home/sfnj/follow_ws`、`scan_ws` 和
`scan_candidate_ws` 保留为回归/回滚证据，不与统一工作空间混合 source，也不会被统一工具修改。

Jetson 已对提交 `951f621` 的统一布局完成一次 clean build：Catkin 仅遍历预期 11 个包，来源/ABI/链接、
两套 default-off launch 展开和 20/20 注册入口均通过；精确汇总为 59 tests、0 errors、0 failures、
0 skipped，40 份 XML 全部可解析。后续更新 `Hand_Up_Follow` checkout 后必须重新执行 `build`；只有成功
clean rebuild 才会刷新 workspace 内记录的 follow revision，旧构建不能通过 `verify`。

## 数据流

系统只有一个长期运行架构，但启动时通过 `behavior_policy` 在 `visual_range` 与 `uwb_primary`
之间二选一；它们不是串行阶段，也不会自动融合成第三种策略。两种策略共用相机、YOLO、
ByteTrack、手势会话和 ReID 前端，区别在于 `behavior_manager` 采用哪一种目标选择规则。

### 两种并列的跟随策略

~~~mermaid
flowchart TB
  CONFIG{"启动配置<br/>behavior_policy"}
  VISUAL["/follow/visual_target<br/>会话授权视觉目标"]
  UWB["UwbState<br/>距离 + 方向"] --> UWBADAPTER["uwb_target_adapter"]
  UWBADAPTER --> OWNER["/follow/owner_target"]
  VISUAL -.->|"uwb_primary：持续候选"| TASK["task_manager"]
  START["/follow/task/start"] -.->|"显式绑定当前新鲜目标"| TASK

  VR["分支 A · visual_range（视觉主导）<br/>behavior_manager<br/>视觉目标 → 普通 FOLLOW"]
  UP["分支 B · uwb_primary（UWB 主导）<br/>behavior_manager<br/>UWB owner → 普通 FOLLOW<br/>视觉任务 → APPROACH / HOLD / ACTION"]

  CONFIG -->|"visual_range"| VR
  CONFIG -->|"uwb_primary"| UP
  VISUAL --> VR
  OWNER --> UP
  TASK -->|"TaskState + TaskTarget"| UP
  VR --> SELECTED["/follow/selected_target"]
  UP --> SELECTED
  SELECTED --> SHARED["共享规划、router、controller<br/>与 armed / 急停 / watchdog 安全门"]
~~~

`visual_range` 把授权视觉目标作为持续 `FOLLOW` 目标。`uwb_primary` 的普通跟随目标始终来自
`/follow/owner_target`；授权视觉目标不能自动抢占 UWB，只能在显式 start 后由 `task_manager`
形成一次有界的接近/保持/动作任务。图中的两个策略框代表同一个 `behavior_manager_node.py` 的
互斥配置，不是两个同时运行的节点。

### 两种策略共用的视觉授权前端

~~~mermaid
flowchart LR
  CAM["usb_cam<br/>/usb_cam/image_raw"] --> POSE["yolo_node<br/>YOLO Pose"]
  POSE -->|"/yolo/detections<br/>含关键点"| BYTE["tracking_node<br/>ByteTrack"]
  BYTE -->|"/yolo/tracking<br/>opaque epoch:native_id"| SESSION["target_session_manager<br/>手势与会话权威"]
  BYTE -->|同一 raw tracking| TRACK["target_tracker<br/>只跟随会话 tracker_id"]
  SESSION -->|"/follow/target_session"| TRACK
  TRACK -->|"/follow/target_observation"| LOC["target_localization"]
  RANGE["range_sensor_node<br/>constant 1.2 m 仅测试"] -->|"/follow/range<br/>RangeState"| LOC
  LOC -->|"/follow/visual_candidate<br/>未授权候选"| SESSION
  BYTE -.->|"同源 stamp + frame_id"| REID["reid_backend_node<br/>OSNet / OpenCV-DNN CPU"]
  SESSION -.->|"TargetSession 上下文"| REID
  REID -.->|"/follow/reid_result<br/>仅身份提案"| SESSION
  SESSION -->|"授权后发布"| VISUAL["/follow/visual_target<br/>已授权目标"]
~~~

<code>/follow/visual_candidate</code> 是内部候选，不能直接接到行为或控制节点。
会话管理器同时检查 tracker ID、会话 ID、时间戳、frame、置信度、方差和位置跳变后，才重新发布
<code>/follow/visual_target</code>。`target_localization`、会话管理器和行为管理器发布的
`visual_candidate`、`visual_target`、`selected_target` TF 只用于显示与诊断。

### 选中目标之后的共享规划与安全控制

~~~mermaid
flowchart TB
  SELECTED["/follow/selected_target"] -->|"默认：两种策略均可用"| DEC["follow_decision<br/>direct_p"]
  DEC -->|"PlannerCommand"| DIRECTSAFE["planner_router + follow_controller<br/>bootstrap / direct_p 配置"]
  DIRECTSAFE --> OUTPUT["cmd_vel_topic<br/>仅硬件验收后连接"]
  OUTPUT --> BASE["底盘接口"]

  SELECTED -.->|"opt-in"| GOAL["tracking_goal_manager<br/>odom-frame PlannerGoal"]
  ODOM["/odom + exact-time TF"] -.-> GOAL
  GOAL -.-> GBRIDGE["3B scan_goal_bridge<br/>当前 wrapper：visual_range<br/>PlannerGoal → 原生 PoseStamped"]
  GBRIDGE -.-> SCAN["clean SCAN runtime<br/>shadow only"]
  SCAN -.->|"无 token / 无运动权威"| SDIAG["Path + diagnostics<br/>隔离 raw Twist；不进入 router"]

  GOAL -.-> ABRIDGE["3C scan_authority_bridge<br/>当前 wrapper：visual_range<br/>CANCEL / APPLY ScanGoal"]
  ABRIDGE -.-> PATCH["patched planner<br/>planner only"]
  PATCH -.->|"bound trajectory + status"| CAND["trajectory tracker<br/>goal-bound PlannerCommand"]
  CAND -.->|"goal_bound opt-in；default-off"| CANDSAFE["planner_router + follow_controller<br/>3C candidate 配置"]
  CANDSAFE --> TESTOUT["/follow/test_cmd_vel<br/>固定隔离；不连接底盘"]
~~~

3B 是旁路观察链，只生成 Path、诊断和隔离 raw Twist，永远不进入 router。3C 是独立的
token-bound 候选后端，但默认整体关闭，当前 wrapper 只允许到 `/follow/test_cmd_vel`，不能把它
理解为已经接通真实底盘。现有两个 SCAN wrapper 都基于 `visual_range`；UWB 主模式目前仍使用共享的
`direct_p` 主干，不能从图中推断 UWB 已接入 SCAN。图中两处 `planner_router + follow_controller`
代表同一组节点在互斥 launch 配置下的两种接线，不是同时运行两套控制器。

关键授权路径必须保持为：

~~~text
raw /yolo/tracking
  → target_session_manager
  → /follow/target_session
  → target_tracker
  → target_localization
  → /follow/visual_candidate
  → target_session_manager
  → /follow/visual_target
  → visual_range：behavior_manager
    或 uwb_primary 显式任务：task_manager
      → TaskState + TaskTarget
      → behavior_manager
~~~

ROS 1 本身没有发布者身份认证，因此部署时还必须限制 ROS
Master/网络访问，避免额外节点绕过会话管理器直接伪造权威话题。

参考视觉 bringup 使用 `usb_cam`、`yolo_bringup` 和 `yolo_msgs/DetectionArray`。替换检测器时可以发布
兼容的 DetectionArray；完全不同的感知栈也可以从 `TargetObservation`/`TrackedTarget` 适配层接入。
核心行为和控制节点不依赖摄像头品牌、YOLO 模型或具体底盘 SDK。

## 规划后端路由

控制链已经在 `follow_decision` 与 `follow_controller` 之间建立独立的 planner backend 边界。默认
`planner_backend:=direct_p` 保留原有距离/方位 P 控制行为，但 decision 只发布内部
`PlannerCommand`；`planner_router_node` 是 `/follow/command` 的唯一发布者，最终命令仍经过原有
controller 的 armed、急停、超时、限速和加速度门控。

~~~text
/follow/selected_target
  → follow_decision（direct_p）
  → /follow/planner/direct_p/command
  → planner_router
  → /follow/command
  → follow_controller
  → cmd_vel_topic
~~~

`command_topic` 继续表示 router 的最终输出，现有 launch 调用语义不变；`planner_command_topic` 表示
当前后端的内部输入。后端通过 `planner_backend` 显式选择；与当前选择不匹配的 backend 标识、过期/
未来时间戳、错误 goal generation、非有限速度和无效命令均在 router 处 fail-closed。第一阶段的
`direct_p` generation 固定为 `0`，`planner_shadow_backend` 也必须保持 `none`。当前 router 内的
shadow 仲裁仍未实现；SCAN 的 3A/3B shadow 计算继续在隔离的 adapter 分支上运行，不进入 router。

`PlannerCommand` 与 `FollowCommand` 现在都端到端表达 `vx/vy/wz`。安全默认仍是
`planner_authority_mode:=bootstrap`、`planner_allow_vy:=false`、controller `max_vy:=0`，所以
`direct_p` 行为不变，任何非零横向速度都会 fail-closed。只有专用 SCAN candidate wrapper 显式选择
`goal_bound`、开启 `vy`，并在 tracker、router、controller 三层分别限幅后，横向命令才可能到达隔离的
`/follow/test_cmd_vel`。

`goal_bound` 模式不只检查 backend 名称和新鲜度，还要求 `PlannerCommand` 精确绑定当前
`PlannerGoal` 的 manager epoch、revision、goal sequence 和 generation，并验证 backend epoch、command
sequence 与 trajectory sequence 单调递增。重复 goal heartbeat 不能延长旧 command 的墙钟 TTL，越界
`vx/vy/wz`、旧代次、乱序、同序冲突或轨迹重放都会立即撤权。其他规划器可按同一合同接入，默认运动
算法仍是 `direct_p`。

第二阶段增加默认关闭的 `tracking_goal_manager_node`。它在目标测量时间使用 TF 将已授权的
`/follow/selected_target` 转换到连续的 `odom` 规划坐标系，结合机器人当时的位姿生成与人物保持安全
间距的 `PlannerGoal`，并校验目标、里程计、时间戳、TF、跳变及 authority generation。输入无效或超时
时仍持续发布带原因的 invalid heartbeat。所有核心 launch 都把 manager 与 router 显式接到同一个可重映射
`planner_goal_topic`；但默认 `bootstrap + direct_p` 不授予 goal-bound 后端权威，因此单独启用 manager
仍不会改变默认控制行为。专用 3C wrapper 才同时启用 manager、goal-bound router 和 SCAN candidate。

默认安全边界还会拒绝超过 `planner_goal_max_target_distance` 的目标和超过
`planner_goal_max_coordinate_abs` 的异常坐标。超过 `planner_goal_max_target_jump` 的单次位置跳变不会
立即成为有效目标；只有同一 authority 在 `planner_goal_jump_confirm_timeout` 窗口内给出连续一致的新位置
才会确认该跳变，否则保持 invalid。manager 还会在 `/odom` 消息的时间戳上比较其 pose 与同一时刻
`odom -> child_frame_id` TF；位置或偏航差异超过 `planner_goal_odom_tf_position_tolerance` 或
`planner_goal_odom_tf_yaw_tolerance` 时拒绝 goal。`planner_goal_max_revoke_latency` 则约束启动配置中的
发布周期与 TF 等待预算，保证撤销有效目标的最坏响应时间不会因参数组合而被放大。

~~~text
/follow/selected_target + /odom + TF
  → tracking_goal_manager（use_tracking_goal_manager:=true 时）
  → /follow/planner/goal
      ├── bootstrap/direct_p：不作为命令权威
      └── 3C goal_bound：作为 token-bound candidate 的授权输入
~~~

所有入口都可透传 `odom_topic` 和 `planner_goal_topic`；默认分别为 `/odom` 与
`/follow/planner/goal`。例如只验证目标生成时可使用
`use_tracking_goal_manager:=true cmd_vel_topic:=/follow/test_cmd_vel`，但在接入真实里程计及
`odom -> base_link` 历史 TF 前，goal 会按设计保持 invalid；未显式选择 `goal_bound` 时 controller 仍只接受
默认 direct_p 链路的命令。

第三阶段 3A 通过独立的 `hand_up_follow_scan_adapter` 包建立 SCAN-Planner shadow 边界，
3B 则在独立 catkin overlay 中实际编译和运行固定 revision。SCAN 源码不 vendor 到核心仓库；
核心 `hand_up_follow` 的 CMake、
package 和 launch 均不查找这个可选依赖。adapter-owned wrapper 默认
`scan_shadow_enabled:=false`；即使开启，也强制 `planner_backend:=direct_p`、
`planner_shadow_backend:=none`、`use_tracking_goal_manager:=true`，并把现有 controller 输出隔离到
`/follow/test_cmd_vel`。这里不能把 `planner_shadow_backend` 设置为 `scan_planner`，因为当前 router 对
非 `none` shadow 配置会 fail-closed，真正的多后端仲裁属于后续阶段。

SCAN 的跟随目标、轨迹、冻结状态和原始速度分别隔离在 `/follow/scan/goal`、
`/follow/scan/planning/bspline`、`/follow/scan/planning/execution_frozen` 和
`/follow/scan/raw_cmd_vel`。shadow monitor 只记录健康状态和对比数据，不把 raw Twist 包装成有效
`PlannerCommand`，也不连接 `/follow/command` 或 `/cmd_vel`。外部 runtime 只能显式启动
`scan_planner_node` 与 `closed_loop_controller`；planner 参数由 adapter-owned YAML 加载，controller
参数由 runtime launch 写入，各自在对应节点私有命名空间。固定 revision 仍使用遗留全局参数
`/body_pose_topic`，runtime launch 只把它指向同一 `/odom`；
禁止 include 上游 `advanced_param.xml` 或 `run.launch`，因为前者的 `clear_params` 会让外部 frame 覆盖
产生时序歧义，后者还会
启动仿真、机器人描述和 gait 节点，并暴露未隔离的 `cmd_vel`。shadow 统一使用 `odom` planning frame。
3B clean upstream 不具备 goal generation、撤销协议、单调 watchdog 或安全 `vy` 全链路，因此始终不得
取得运动权威；这些能力只在后述 3C patched candidate 中出现。

3B 新增的 `scan_trajectory_observer_node` 用固定的消息 MD5 和有界解码校验原生
`scan_planner/Bspline`，以 de Boor 采样发布 `/follow/scan/shadow/trajectory`，并在
`/follow/scan/shadow/runtime_diagnostics` 报告轨迹、odom、FSM 心跳、冻结状态和 raw Twist
新鲜度。它不发布 `PlannerCommand` 或 `Twist`。原生 B-spline 没有 Header、frame、goal
generation 或 cancel ACK，`DataDisp` 也不能表示真实 FSM 状态；因此采样 Path 和健康诊断
只是观测数据，不是轨迹权威。对 inflated occupancy 的订阅默认关闭，避免为视觉化
额外触发约 400 万 voxel 的 20 Hz 全图遍历。

### 3B 正式视觉锁定与 SCAN Path 联调

完整视觉链不需要额外的 `camera-only` 入口。正式组合由两个现有 launch 组成：
`visual_range_scan_shadow.launch` 负责
`usb_cam -> YOLO Pose/ByteTrack -> TargetSession 举手锁定 -> target localization ->
behavior -> PlannerGoal -> shadow adapter`，`scan_runtime.launch` 负责 clean SCAN planner、
隔离的原生 controller 和 B-spline。两者必须接到同一组真实（或外部测试台提供的）`odom`、sensor pose
与 cloud；`scan_runtime.launch` 本身不会启动相机，visual wrapper 本身也不会隐式启动外部 SCAN overlay。

终端一按 Noetic、`follow_ws`、clean `scan_ws` 的顺序 source 后启动 SCAN：

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
source /home/sfnj/scan_ws/devel/setup.bash
roslaunch hand_up_follow_scan_adapter scan_runtime.launch \
  odom_topic:=/odom sensor_type:=lidar \
  sensor_pose_topic:=/lidar/odom cloud_topic:=/lidar/points
```

终端二使用相同 ROS master 启动完整视觉与 shadow 链：

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch hand_up_follow_scan_adapter visual_range_scan_shadow.launch \
  scan_shadow_enabled:=true \
  odom_topic:=/odom \
  sensor_pose_topic:=/lidar/odom cloud_topic:=/lidar/points
```

YOLO/ByteTrack 只提供 Pose 检测与跟踪 ID，真正的运动目标授权来自 `target_session_manager_node`：单手
满足确认时间/帧数后才产生授权目标。RViz 的 Fixed Frame 设为 `odom`，Path 使用
`/follow/scan/shadow/trajectory`。正式配置中的 `constant_range: 1.2` 仍只是测距占位；若在测试台使用 3 m
固定人物距离，应传入单独的测试 YAML，不能同时保留第二个 `/follow/range` 发布者。完整 shadow 联调中
`/follow/test_cmd_vel` 有 core controller 发布者，但默认 disarmed 且为零；SCAN 原生 Twist 只允许出现在
`/follow/scan/raw_cmd_vel`，真实 `/cmd_vel` 必须无发布者。

3C 的正式组合则是 default-off 的 `visual_range_scan_candidate.launch` 与 planner-only
`scan_candidate_runtime.launch`。它输出 token-bound `ScanTrajectory` 和隔离的 candidate command，当前没有
发布可直接给 RViz 使用的 `nav_msgs/Path`；因此不能把 3B 的无 token Path 描述为 3C 权威轨迹。

### 3B 隔离 RViz 路径演示

在独立 ROS master 中按 Noetic、`follow_ws`、`scan_ws` 的顺序 source 后，可以启动一个不接运动权威的
合成演示：

```bash
roslaunch hand_up_follow_scan_adapter scan_shadow_rviz_demo.launch
```

该入口复用正式的 `range_sensor_node -> target_localization -> behavior_manager ->
tracking_goal_manager` 链，而不是直接伪造 PlannerGoal。默认持续输出 `3.0 m` 测距和正前方目标，正式配置
中的保持距离仍为 `1.2 m`、容差 `±0.15 m`，因此初始人物目标约为 `(3.0, 0)`，规划终点约为
`(1.8, 0)`。假激光点簇位于 lidar 坐标系左前方 `(x=1.0, y=+0.2)`。

RViz 的 Fixed Frame 设为 `odom`，添加以下显示：

- `PointCloud2`：`/follow/scan/demo/cloud`
- `Path`：`/follow/scan/demo/trajectory`
- `Pose`：`/follow/scan/demo/native_goal`
- `Odometry`：`/follow/scan/demo/odom`

Jetson 实测得到 75 个障碍点和 114 点 Path；路径横向范围为 `[-0.240, 0.006] m`，终点约为
`(1.797, 0.002)`，与障碍中心最小距离为 `0.388 m`。这只证明固定合成输入下能显示绕行几何，不能代替
真实激光、定位或避障性能验收。演示不启动 core router/follow controller，`/cmd_vel`、
`/follow/command`、`/follow/test_cmd_vel` 均无发布者；原生速度只保留在无权威的
`/follow/scan/raw_cmd_vel`。

`scan_runtime.launch` 将原生 controller 的速度输出固定重映射到
`/follow/scan/raw_cmd_vel`，不提供改写为 `/cmd_vel` 或 `/follow/test_cmd_vel` 的 launch 参数。默认还要求
传入的 sensor pose 已是 `odom` 中的真实传感器位姿，其 `child_frame_id` 与点云/深度的配置 frame
一致、测量时间差不超过阈值；上游源码内硬编码的特定安装外参默认关闭，不能代替本机 URDF/TF 标定。
固定上游 controller 在正常 shadow pipeline 中稳定，但实测显式 `rosnode kill` 的 ROS shutdown
路径会触发 `boost::lock_error` 并以 -6 退出。该 teardown 缺陷也必须在任何 active 接入前修复。

3C 不修改已验收的 clean `/home/sfnj/scan_ws`。`scan_candidate_overlay.py` 只接受独立、绝对路径且
basename 固定为 `scan_candidate_ws` 的工作区，并要求上游 commit、origin、六个改动文件以及 bundled
authority patch 的完整 SHA-256/字节 diff 全部精确匹配。candidate runtime 只启动 patched
`scan_planner_node`，不启动遗留 `closed_loop_controller`，也不消费未绑定的
`/move_base_simple/goal`。patched planner 只接受带 adapter epoch/sequence 的 `ScanGoal`，并只发布绑定
同一 PlannerGoal authority 的 `ScanTrajectory` 和 `ScanPlannerStatus`；原生 B-spline 继续仅供诊断。

adapter 的 `scan_authority_bridge_node` 实施 `CANCEL_ALL/CANCEL/APPLY` 握手。改变 authority 或目标时必须
先收到 cancel ACK，才能下发新 APPLY；已接受 lease 只重放完全相同的 envelope 和 sequence，不能用
重放伪造新计划。仅由 `max_dispatch_interval` 到期触发的重派发会等待匹配的 `ACTIVE` trajectory；
尚处 `PLANNING` 时不会被这个时间条件取消，但超过位置/偏航阈值的目标变化仍可取消 `PLANNING`
并进入新一轮握手。`scan_trajectory_tracker_node` 独立校验 goal、status、trajectory、odom 和配置的传感器
lease，以单调墙钟执行绑定 B-spline，输出有序 `PlannerCommand`；专用 visual candidate wrapper 强制要求
新鲜 sensor measurement 与匹配的 sensor pose。heading gate 时 tracker 是
`/follow/scan/planning/execution_frozen` 的唯一发布者；新鲜 `true` 只暂停本 tracker 的执行时钟，有限墙钟
上限到期、话题断流或 tracker 退出都不能单独维持命令权威。

专用 visual candidate wrapper 将 goal manager 提升到 `50 Hz`，并把 manager、router command/goal 与
controller 的关键 lease 固定为 `0.15 s`；adapter 的最长前置 lease 为 `0.20 s`、worker 为 `50 Hz`。
启动校验按“lease + worker period”而不是只按 lease 核对 `0.25 s` 撤权上限。

`visual_range_scan_candidate.launch` 默认整体关闭；显式开启时才启动完整核心与 candidate adapter，固定
`planner_backend:=scan_planner`、`planner_authority_mode:=goal_bound`、横向速度低速限幅和 literal
`/follow/test_cmd_vel`。它没有可把输出改成 `/cmd_vel` 的参数，controller 仍默认 disarmed。本轮
Jetson clean current-tree 回归已通过 20/20 个注册入口和全部 59 个测试；synthetic 矩阵覆盖
cancel/apply barrier、token/trajectory 绑定、status dropout、graph 单发布者、急停和默认 direct_p
兼容。显式 opt-in 且未注册到 CTest 的 real-candidate smoke 也已在精确 patched overlay 上通过，
但其 odom、sensor pose 和单点点云仍是合成输入。

这仍只是 isolated candidate，不是 physical active。真实传感器/odom/TF 与完整视觉栈的并发资源、热功耗
和障碍场景尚未验收，机器人侧 TTL watchdog 与独立近障硬停车尚未实现，3B 发现的 upstream shutdown
缺陷仍未解决；planner-only candidate smoke 不启动该 legacy controller，不能覆盖这项缺陷。因此任何部署
launch 都不得把 3C 输出接到真实 `/cmd_vel`。

## Pose、ByteTrack 与手势会话

默认配置使用 YOLO Pose 关键点和 ByteTrack。检测阈值为 0.15，关键点阈值独立为 0.35；
跟踪节点即使遇到空检测帧也会推进 ByteTrack 的 lost age。

会话状态机为：

~~~text
IDLE → LOCK_PENDING → LOCKED ↔ COASTING
                         ├→ UNLOCK_PENDING → RELEASED → IDLE
                         └→ REIDENTIFYING ──确认重关联──→ LOCKED
                                  └──超时/后端或上下文失效──→ RELEASED
~~~

| 状态 | 含义 | 是否有视觉运动授权 |
|---|---|---|
| <code>IDLE</code> | 等待锁定手势 | 否 |
| <code>LOCK_PENDING</code> | 同一候选持续做单手手势 | 否 |
| <code>LOCKED</code> | 已绑定一个 ByteTrack opaque ID | 是 |
| <code>UNLOCK_PENDING</code> | 已看到双手手势，正在确认解锁 | **否，进入该状态立即撤销运动** |
| <code>COASTING</code> | 同一 ID 短暂漏检，仍保留会话 | 仅在运动目标源仍新鲜时有限衰减 |
| <code>REIDENTIFYING</code> | 原 tracker ID 硬丢失后等待可选 ReID 身份提案 | **否，全局停车** |
| <code>RELEASED</code> | 会话已释放，短暂保留诊断状态 | 否 |

锁定要求同一个人只举左手或只举右手，持续至少 **0.8 s 且 8 帧**。双手持续至少
**1.0 s 且 8 帧**会释放当前会话；锁定后的 0.75 s 冷却期内不接受解锁手势。第一次有效双手帧
就进入 <code>UNLOCK_PENDING</code>，该状态虽然仍属于会话生命周期的 active 状态，但不在
<code>MOTION_STATES</code> 中，因此管理器在等待 1.0 s 确认期间立即发布无效视觉目标并停车。
双手手势中断超过 0.2 s 后可回到 <code>LOCKED</code>。

### 四种标识的职责

- ByteTrack <code>tracker_id</code> 是字符串
  <code>&lt;随机进程 epoch&gt;:&lt;native_id&gt;</code>。它只在当前 tracking_node
  进程内有意义，必须按 opaque string 精确比较，不能转整数，也不能跨重启复用。
- <code>manager_epoch</code> 是 target_session_manager 每次启动随机生成的非零 uint64，
  用来区分会话权威进程的不同代次。
- <code>session_id</code> 是每次手势锁定生成的非零 uint32，会被写入
  TargetObservation/TrackedTarget 的 <code>track_id</code>，也是手工 release 必须提交的当前会话令牌。
- <code>revision</code> 只在权威会话状态改变时递增；同一状态的心跳保持相同 revision。
  消费 TargetSession 时必须连同 manager_epoch 和 session_id 判断顺序，不能只比较 revision。

这些标识用于防止 tracker/manager 重启、旧消息和旧会话串线，不代表人的真实身份。
授权后的 TrackedTarget 没有携带完整会话三元组；它的权威性来自
target_session_manager 对候选的检查和重新发布。因此下游只应消费
<code>/follow/visual_target</code>，不能把同 session_id 的任意候选自行视为已授权。

### 三个容易混淆的时间窗口

| 时间 | 所属层 | 实际语义 |
|---|---|---|
| **0.25 s** | tracker/session grace | 短漏检后进入 COASTING，可使用最后一次方位做受限、衰减输出 |
| **0.70 s** | tracker/localizer/selected target | 运动目标源硬超时；输出 NONE/无效目标，行为层停车，但会话仍为同一 ID 保留 |
| **2.00 s** | session hard retention | 同一 opaque ByteTrack ID 一直未恢复则 RELEASED；之后必须重新做手势锁定 |

ByteTrack 的 <code>track_buffer=60</code> 按标称 30 FPS 约为 2 s，和会话的 2 s
墙钟硬超时配合。若目标短暂离开视野后 ByteTrack 仍恢复为**同一个 opaque ID**，会话可从
COASTING 回到 LOCKED，不需要再次举手；如果 ByteTrack 分配了新 ID，则不会静默换人。
超过 2 s 后，无论旧 ID 是否又出现，都必须重新完成 0.8 s 单手锁定。

ByteTrack 是基于运动与框匹配的多目标跟踪器，**不是 ReID，也不证明真实身份**。人员交叉、
长遮挡或外观相似时仍可能发生 ID switch。epoch 前缀只能防止 tracking_node 重启后的数值 ID
碰撞，不能解决身份识别问题。

## 第二阶段：可选 ReID proposal/reacquisition 协议

第二阶段由 **ReID 提案协议、权威校验、安全状态机和可选 OSNet 推理后端**组成。实际流程为：

~~~text
相机/检测 + 当前 TargetSession 上下文
  → reid_backend_node（精确 Image/Detection 同步、gallery、OSNet embedding）
  → /follow/reid_result 身份提案
  → target_session_manager 校验上下文、精确源帧和多帧证据
  → 可选重新绑定 tracker_id
  → 等待严格晚于重关联源帧的新定位候选后才恢复运动授权
~~~

`ReidResult` 不是授权消息。每个结果必须同时绑定：随机非零 `reid_epoch`、当前
`manager_epoch + session_id + revision`、`gallery_revision`、`model_fingerprint`、
`enrolled_tracker_id`，以及 backend 实际处理的 `detection_header`。会话管理器只接受 frame、时间戳、
新鲜度和 source/result skew 合法的递增消息；源检测帧必须仍在管理器的精确缓存中，每个候选
tracker ID 也必须真实存在于该帧。旧 epoch、旧会话/revision、旧 gallery/model、缓存外来源、重复或
回退源帧都会被拒绝。搜索期间 backend、模型、gallery 或 enrollment 上下文改变会直接释放会话，
不能把新上下文静默拼接到旧身份确认上。

默认阈值先以 `quality >= 0.40` 筛选候选。有至少两个合格候选时，第一名必须满足
`similarity >= 0.82` 且相对第二名 `margin >= 0.10`；只有一个合格候选时同样要求
`similarity >= 0.82`。重新绑定还要求同一 tracker ID 来自 **5 个独立、严格递增的源检测帧**，
源时间跨度至少 0.30 s，任意相邻帧间隔不超过 0.30 s。低分、低质量、低 margin、空候选和单帧
诊断都不能授予运动。确认后管理器先发布无效目标并丢弃旧 bbox；即使 tracker ID 已更新，也必须
收到严格晚于最后 ReID 源帧、同时受最新检测水位约束的新视觉定位，才能重新发布授权目标。

进入 `REIDENTIFYING` 会立即撤销 `/follow/visual_target`，tracker 清空旧观察，行为管理器同时锁止
视觉和 UWB 选择，控制链持续停车。该 inhibit 只允许同一 `manager_epoch + session_id` 的更高
revision 权威非 REIDENTIFYING 状态清除；乱序、相同 revision 冲突、跨 epoch 消息或 manager
失联都不能自行恢复运动。因此 backend 延迟、崩溃或恶意重放的结果是保持停车或释放会话，而不是
换人继续移动。

`reid_backend_node` 只订阅图像、ByteTrack 结果和 TargetSession，只发布 `/follow/reid_result`；它不发布
目标或速度，也不调用 armed 服务。LOCKED/COASTING 期间仅从当前授权 tracker 低频建立 gallery，进入
REIDENTIFYING 后冻结 gallery 并比较候选余弦相似度。跨 Image 与 DetectionArray 话题以完全一致的
`stamp + frame_id` 标识同一测量；ROS publisher 各自维护的 `seq` 允许不同。进入检测权威链后，
backend 仍必须等待会话管理器回显 DetectionArray 的完整 `seq + stamp + frame_id`，才会处理该帧。
模型文件缺失、SHA 不符、输出维度/有限性错误、authority 变化、推理故障或超过每帧候选上限都会
fail-closed；候选超限时整帧返回空提案，不能把截断后的集合误当作完整 runner-up 集合。

所有生产配置都默认 `reid_enabled: false`、`reid_auto_relink: false`、`observe_only: true`，所有 launch
入口对应默认 `use_reid:=false`、`reid_auto_relink:=false`、`reid_observe_only:=true`。前者关闭时，
目标硬丢失仍完全保持第一阶段的直接 RELEASED 行为；只打开 `use_reid` 时可以观察 proposal 诊断，
但 observe-only 会把所有候选质量强制置零，不能改变 tracker 绑定。自动重关联必须同时显式设置
`reid_observe_only:=false reid_auto_relink:=true`；在更完整的真人正负样本、相似衣服和多人遮挡阈值标定
完成前禁止用于真实底盘。gallery 只存在于当前进程内，不跨重启恢复；backend 只保留内存中的数值
embedding，不保存人物裁剪图或原始相机图像。只有显式启动 rosbag、截图或外部日志工具时才会产生
相应图像文件。

## Launch 结构

~~~text
并列启动入口（一次只选一个）
├── visual_range_follow.launch
│   ├── config/visual_range.yaml
│   ├── behavior_policy=visual_range
│   └── 普通 FOLLOW 目标：会话授权 visual_target
└── uwb_primary_follow.launch
    ├── config/uwb_primary.yaml
    ├── behavior_policy=uwb_primary
    ├── 普通 FOLLOW 目标：UWB owner_target
    └── 额外开启：uwb_target_adapter + task_manager + action_executor(dry_run)

两种入口共用的节点主干
├── usb_cam_node
├── yolo_bringup/yolo.launch
│   ├── yolo_node（YOLO Pose）
│   ├── tracking_node（ByteTrack）
│   └── debug_node（按配置启用）
└── follow.launch
    ├── target_session_manager_node（required）
    ├── reid_backend_node（use_reid_backend=true 时 required）
    ├── range_sensor_node
    ├── target_tracker_node（target_lock_required=true）
    ├── target_localization_node（输出 visual_candidate）
    └── follow_core.launch
        ├── behavior_manager_node（按所选 policy 运行）
        ├── tracking_goal_manager_node（可选，PlannerGoal 隔离输出）
        ├── follow_decision_node（direct_p，输出内部 PlannerCommand）
        ├── planner_router_node（/follow/command 唯一发布者）
        ├── follow_controller_node
        ├── follow_status_node
        ├── task_manager_node（仅 uwb_primary）
        └── action_executor_node（仅 uwb_primary，默认 dry_run）
~~~

实现上，`uwb_primary_follow.launch` include `visual_range_follow.launch` 来复用上述相机和共享节点，
并覆盖配置、开启 UWB/task/action 开关；这只是 launch 复用关系，不表示 UWB 主模式从属于视觉主模式。
运行时仍是上图所示的两个并列、互斥策略。

生产相机入口默认 <code>use_tracking:=true use_target_lock:=true</code>。低层
<code>follow.launch</code> 为兼容逻辑测试仍默认关闭 target lock，不能把该默认值当作真机部署建议。
<code>follow_with_vision.launch</code> 是旧命令兼容别名。ReID 默认关闭；`use_reid:=true` 会同时启用
协议和真实 backend，但 backend 默认 observe-only，且 manager 的自动重关联门仍关闭。

### 当前测距链路（仍保留）

`follow.launch` 仍会启动 `hand_up_follow/scripts/range_sensor_node.py`，由它在 `/follow/range` 发布
`RangeState`；`target_localization_node` 再把该距离与视觉方位融合成二维 `TrackedTarget`。当前三份默认
配置使用 `range_source: constant` 和 `constant_range: 1.2`，所以这个节点只是 10 Hz 的链路测试占位；
只有 `range_source` 恰为 `constant` 时它才将 `available` 置为 true。把参数名改成 `lidar`、`depth` 或
`uwb` 并不会读取真实硬件。

启用 `visual_range_scan_candidate.launch` 时，它会包含完整的 `visual_range_follow.launch`，因此这个测距
节点同样存在。SCAN bridge/tracker 不直接订阅 `RangeState`，而是消费上游融合后生成的 `PlannerGoal`；
`/follow/scan/cloud` 是环境障碍地图输入，不能替代人物测距。接入真实测距驱动前还需要增加一个明确的
placeholder 启停开关或替换该节点，保证 `/follow/range` 只有一个权威发布者，不能让固定 1.2 m 与真实
传感器同时发布。

视觉主导入口：

~~~bash
source /path/to/catkin_ws/devel/setup.bash
roslaunch hand_up_follow visual_range_follow.launch
~~~

UWB 主导入口：

~~~bash
source /path/to/catkin_ws/devel/setup.bash
roslaunch hand_up_follow uwb_primary_follow.launch
~~~

UWB 入口还会启动 task_manager、dry_run action_executor 和 UWB adapter。没有 UWB 硬件时默认
是 <code>available=false</code> 占位节点；真实 UWB 发布 <code>/uwb/state</code> 时传入
<code>use_uwb_placeholder:=false</code>。dry_run 只验证任务握手，不会播放声音或执行机器人姿态动作。

安全观察真实 ReID 分数时继续使用测试速度话题，并保持控制器未解锁：

~~~bash
roslaunch hand_up_follow visual_range_follow.launch \
  use_reid:=true reid_observe_only:=true reid_auto_relink:=false \
  cmd_vel_topic:=/follow/test_cmd_vel
~~~

模型二进制不进入普通 Git。仓库根目录提供固定权重、上游 revision、预处理和校验值的可复现工具：

~~~bash
python3 tools/reid/download_model.py
python3 tools/reid/fetch_upstream.py
python3 tools/reid/export_onnx.py --opencv-smoke-test
~~~

目标文件为 `hand_up_follow/models/reid/osnet_x0_25_msmt17_n1_256x128_opset12.onnx`，Jetson 验证 SHA-256 为
`f667c7c3ecca106f3b093699e97ed43ed87a16a216464880bb6468cdf85bede7`。启动时必须提供并匹配这个 SHA；
空 SHA 或错误模型会使 backend 保持 `unhealthy`，不建立 gallery、不产生候选并记录错误；backend
进程真正退出时，`required=true` 才会终止该 launch。该静态模型输入为 `[1,3,256,128]`，输出为
512 维 L2 embedding。Jetson OpenCV-DNN CPU 单裁剪实测 P50 约 17.9 ms、P95 约 27.0 ms。

### Jetson 上生成 Pose TensorRT engine

TensorRT engine 与 Jetson 的架构、TensorRT/CUDA 版本和导出环境耦合，必须在目标 Jetson 上生成，
不要在笔记本生成 engine 后直接复制。先把 <code>yolov8n-pose.pt</code> 放到 Jetson，然后执行：

~~~bash
POSE_MODEL_DIR="$(rospack find hand_up_follow)/models/pose"
mkdir -p "$POSE_MODEL_DIR"
cd "$POSE_MODEL_DIR"
yolo export model=yolov8n-pose.pt format=engine imgsz=320,416 device=0 half=True
~~~

三个生产入口的默认模型路径均为：

~~~text
$(rospack find hand_up_follow)/models/pose/yolov8n-pose.engine
~~~

默认 launch 的网络输入是 height=320、width=416；重新导出不同尺寸时必须同步修改
<code>inference_height</code> 和 <code>inference_width</code>。本次 Jetson 生成的 engine 已完成加载、
推理和真实相机验证，SHA256 为
<code>91a81ec929877ee2b31d462f26de0b6abc151daa8a0ab905b0a6876adb2d5acd</code>；重新导出后必须
重新执行这些验证，不能沿用本次结论。

### 观察与人工操作

~~~bash
# 会话状态、opaque tracker ID、manager epoch、session ID 和 revision
rostopic echo /follow/target_session

# 候选、授权目标、最终行为目标
rostopic echo /follow/visual_candidate
rostopic echo /follow/visual_target
rostopic echo /follow/selected_target

# 处理后的跟踪画面
rqt_image_view /follow/tracker_image

# 三层 TF（只用于显示/诊断）
rosrun tf tf_echo base_link visual_candidate
rosrun tf tf_echo base_link visual_target
rosrun tf tf_echo base_link selected_target
~~~

人工 release 必须先从 <code>/follow/target_session</code> 读取当前非零 session_id，再精确提交：

~~~bash
rosservice call /follow/target/release \
  "{session_id: 123456, reason: 'operator_release'}"
~~~

把示例 123456 替换为当前值；0、旧 ID 或不匹配 ID 会被拒绝。目标会话不会自动解锁底盘。
控制器的 armed 与手势会话正交，默认 <code>armed_on_start: false</code>：

~~~bash
rosservice call /follow/set_armed "data: true"
rosservice call /follow/set_armed "data: false"
~~~

只有在传感器、目标方向、急停和底盘接口均已人工确认后才能 armed。当前
<code>range_source: constant</code>、<code>constant_range: 1.2</code> 只是无 UWB/深度传感器时的
链路测试数据，不是真实深度估计，**不得作为真机跟随的测距源**。

## 接口和行为

- `TargetSession`：会话权威心跳，携带 manager_epoch、session_id、revision、opaque tracker ID、
  手势、LOCKED/COASTING/REIDENTIFYING/RELEASED 状态和只读 ReID 诊断。
- `ReidCandidate`：backend 对精确检测帧中某个 tracker ID 的 similarity/quality 提案，不是授权。
- `ReidResult`：绑定 backend epoch、会话三元组、gallery/model/enrollment 和检测源帧的提案 envelope。
- `ReleaseTargetSession`：按当前非零 session_id 人工释放目标；错误或旧 ID 不影响当前会话。
- `TargetObservation`：tracker 输出方位、置信度及 TRACKED/COASTING/NONE。
- `RangeState`：UWB、深度相机、雷达或测试常量提供距离。
- `TrackedTarget`：同一消息包含 `pose/state/source/valid/confidence/variance`。
- `TaskState`：任务 ID/revision、tracker 锁代次、生命周期、动作名、时长和转换原因。
- `TaskTarget`：任务 ID/revision 与其授权的视觉 `TrackedTarget` 原子绑定。
- `SafetyState`：控制器发布的 armed、急停与安全状态心跳；执行器另外核验 `/cmd_vel`。
- `ActionStatus`：动作任务 ID/revision、后端、一次性派发计数、安全门控和执行结果。
- `SelectedTarget`：同一消息包含策略、行为模式和完整目标。
- `PlannerGoal`：`odom` 中带 manager epoch/revision/sequence/generation 的移动跟随点权威。
- `PlannerCommand`：规划后端输出；goal-bound 模式还绑定 goal 与 backend/command/trajectory 顺序令牌。
- `FollowCommand`：router 给控制器的 `vx/vy/wz` 速度意图与安全状态；bootstrap 默认禁用 `vy`。

原先 pose、valid、observation 分别回调，可能拼接不同时刻的数据。现在定位与策略输出均为
原子消息，决策节点只有一个输入。

`visual_range` 中 Pose + ByteTrack + 手势会话选择被跟踪框并提供方位，测距源提供距离，定位节点计算
`x=d*cos(bearing)`、`y=d*sin(bearing)`。有效目标始终属于持续 `FOLLOW`；进入距离死区时
速度自然变为零，但不会被误标为一次性 `APPROACH` 任务。定位结果先发布为
`/follow/visual_candidate`，只有会话管理器授权后才成为 `/follow/visual_target`。运动目标源超过
0.7 s 没有有效更新后行为进入 `IDLE`，即使会话仍在 2 s 的 ID 保留窗口内也不会继续移动。

0.25 s 内的短暂漏检仍使用受限并衰减的 COASTING；0.7 s 运动目标超时立即停车。

`uwb_primary` 将 UWB 的距离和方向转换为 `/follow/owner_target`。没有显式 start 时，已通过
手势会话授权的视觉目标仍
不能抢占控制，系统只选择 owner target 做 FOLLOW；owner 也无效时进入 IDLE。`visual_range`
策略将会话授权后的视觉目标作为普通 FOLLOW 目标，不受显式 task 门控影响，但始终受 target
session 门控。

显式 start 后，`task_manager_node` 为任务分配非零 `task_id`。稳定且已由 target session 授权的
视觉目标被封装为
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

## Jetson 软件回归与硬件边界

3B 基线在 Jetson 已完成工作区全量编译和 17 个注册 rostest 入口的串行全量回归：
`catkin_test_results` 为 41 tests、0 errors、0 failures、0 skipped。planner router 回归覆盖正常透传、输入断流、后端/
generation/frame/时间戳错误、无效或非有限速度，以及 bootstrap 默认拒绝非零 `vy`。PlannerGoal 回归
覆盖目标测量时刻的精确 TF、standoff 几何、generation/sequence、模式撤权、跳变确认、独立 odom
断流、odom/TF 位置与偏航不一致，并验证冻结 ROS `/clock` 时缺失精确 TF 仍会按墙钟预算持续发布
invalid heartbeat。ReID 回归覆盖默认关闭的兼容行为、
协议重放/乱序、epoch/session/revision 与 gallery/model 变化、缓存源帧、阈值/margin、五帧确认、
检测权威链完整 Header（含 forged seq）、跨话题 seq 差异、候选上限、observe-only、模型 SHA、
REIDENTIFYING 全局停车、旧 candidate
屏障、重关联后新定位恢复，以及 backend/search timeout。真实固定哈希 ONNX 另在 Jetson 上完成加载、
有限 512 维单位向量和 CPU 延迟冒烟。该记录说明软件与模型运行时验收结果，不应被解释为真人身份
精度或物理动作验收。四个注册 SCAN adapter 回归分别验证 PlannerGoal bridge 的
authority/order/TTL、shadow raw Twist 的输入与图隔离、固定 overlay 工具合同，以及原生
B-spline 有界解码、采样、过期和冻结时钟语义。

3C 已将注册入口扩展到 20 个。新增回归的验收矩阵要求覆盖核心 goal-bound router 的三轴速度、
authority/generation barrier、乱序、同序冲突、重放锁存与墙钟 TTL，以及 adapter bridge/tracker 握手、
跨话题两种到达顺序和从 candidate `PlannerCommand` 经 router/controller 到 `/follow/test_cmd_vel` 的
单发布者隔离。本轮 Jetson clean current-tree 验收中，20/20 个注册入口全部通过；
`catkin_test_results` 的精确汇总为 59 tests、0 errors、0 failures、0 skipped，40 份结果 XML 均可解析。
`PlannerCommand/FollowCommand/PlannerStatus` 及 adapter authority 消息均已改变或新增，因此验收前已
移走旧 `build/devel` 生成物、完成全量重编，并只 source 新工作区，未复用旧消息 MD5。

3C 的真实 patched-overlay candidate smoke 因依赖可选 `/home/sfnj/scan_candidate_ws` 而保持显式运行，
不注册到 CTest。完成 token-chain 修复后，本轮结果为 2 tests、0 errors、0 failures、0 skipped；
harness 核验精确 patch/overlay，以 30 Hz 发布合成 odom、sensor pose 和单点点云，显式 arm 后仅允许
Twist 到
`/follow/test_cmd_vel`。goal、odom、sensor pose/cloud 断流，以及对 authority bridge、trajectory tracker
和 patched planner 的 SIGKILL，均在 0.25 s 上限内观察到零 Twist。tracker 重启会产生新的
`backend_epoch`，因此恢复时必须先推进 `PlannerGoal` revision/generation，再由新 bridge epoch 完成
`CANCEL_ALL/APPLY` 绑定；不能让新 tracker 继承旧 capability。

最终版本的显式 smoke 连续运行 3 次，每次均为 2 tests、0 errors、0 failures、0 skipped。每个 SIGKILL
场景都先独立完成 0.25 s 内的下游归零断言，然后才清理该已死亡测试节点遗留的 ROS Master 注册；
bridge/tracker 恢复还必须确认替代进程已真实重建出站 TCPROS 连接后才接受运动，planner 则在最后被杀且
有意不再重启。这是规避 ROS1 同一 XML-RPC URI 被复用时陈旧 publisher link 的 smoke-only 编排，
不是生产环境单节点自动重启承诺。production adapter launch 的 bridge/tracker 均为 `required=true`、
fail-fast 且不独立 respawn，单独的 patched-planner runtime 同样没有配置 respawn；若未来需要进程级自动
恢复，supervisor 必须实现等价的注册清理或整组重启屏障。

另外，3B clean runtime 的显式 real-overlay smoke 不注册到 CTest，因为它需要可选
`/home/sfnj/scan_ws`。
本次已实际构建并启动固定 SCAN revision：无输入时 raw Twist 全零；合成输入时观察到
9 条 B-spline、65 点 Path 和约 100 Hz 的隔离 raw Twist。两次 5 秒稳态采样中，5 个节点
约使用 333--343 MiB RSS 和六核容量的 56--63% CPU，planner 占主要负载。故障注入证明
planner 死亡后原 controller 仍会继续旧 raw 轨迹，但 observer 会失活；controller 死亡后
raw/frozen 心跳失活、shadow 命令撤销且速度全零。三个运动权威话题全程无 SCAN
发布者。这些数据不包含真实激光、YOLO、完整 follow 栈或联合热/功耗，也不代表真实
避障性能或 active 控制验收。

第一阶段相机、Pose engine、ByteTrack、手势时序和授权门控已经通过真实相机观察；第二阶段已完成
协议、后端和模型运行时，并完成一次本人/一位旁人的初步分数采样及 4 次隔离自动重关联。该样本量
仍不足以标定多人同框、相似衣服、遮挡和光照下的误关联率。仓库仍使用 constant range 测试距离，
且没有真实物理底盘适配器、机器人侧 watchdog 或物理停车距离验收。这些硬件阻塞项必须在受控场地
逐项完成，不能用 59 个当前软件测试、合成 shadow smoke 或合成 candidate smoke 替代。

## 项目未来计划

整体方向可行，但依赖顺序需要稍作调整：UWB 驱动可以独立并行开发；局部路径规划不能先于
`odom`、传感器外参和障碍物感知落地。当前 `follow_decision` 只是根据目标距离误差与方位误差计算
`vx/wz` 的直接 P 控制，并没有生成路径、维护代价地图或判断碰撞。计划中的“替换 P 控制”应理解为
新增可配置的局部规划后端，而不是删除现有安全控制链。

### 1. 添加 UWB 驱动与标准适配层

UWB 厂商协议、串口/CAN/USB 通信和设备重连应放在独立硬件驱动包中；核心框架只消费归一化后的
测量，避免与某一型号绑定。标准数据至少应包含真实采样时间戳、传感器 frame、tag/owner 标识、
距离与方位、质量或方差、状态、序号和超时信息，并对 NaN、越界、乱序、旧数据和断流 fail-closed。

- 仅提供单一距离的 UWB 不能独立确定目标二维方向，应作为 `RangeState` 输入，与视觉方位配合。
- 支持 AoA，或通过多基站/多标签定位得到二维位置的 UWB，才适合作为 `uwb_primary` 的完整目标源。
- 天线安装偏移、角度正负、单位和时间基准需要独立标定；adapter 应保留传感器原始采样时间，不能用
  ROS 接收时刻冒充测量时刻。
- 占位 UWB 节点继续保留给软件回归，但硬件 profile 不得把 placeholder 当作可用数据。

### 2. 从直接 P 控制升级为局部路径规划与避障

第一版保留 `direct_p` 作为调试、回归和无障碍台架后端，以 `scan_planner` 作为 Go2 三维复杂环境的
首选高级后端，并允许其他 planner 通过同一接口接入。局部规划器
不直接发布真实 `/cmd_vel`，其结果仍需包装成 `FollowCommand`，经过现有目标授权、ReID inhibit、
armed、急停、输入超时、限速和最终控制 watchdog。这样更换规划算法不会绕过已经建立的安全边界。

```mermaid
flowchart LR
    T[授权目标 selected_target] --> G[移动跟随点生成器]
    O[/odom + TF/] --> G
    G --> P[局部规划后端]
    S[LaserScan / PointCloud2] --> C[滚动局部代价地图]
    O --> C
    C --> P
    P --> A[planner command adapter]
    A --> F[FollowCommand]
    F --> K[现有 follow_controller 安全门]
    K --> V[隔离或真实 cmd_vel]
```

当前已提供默认关闭的 `tracking_goal_manager`：它在目标消息的测量时间把目标转换到 `odom`，生成与
人物保持 `planner_goal_standoff_distance` 的跟随点，而不是把人体中心当作导航终点；目标、odom、TF
或授权失效时输出 invalid heartbeat。默认 bootstrap/direct_p 不把它作为命令权威；只有专用 3C wrapper
将同一 `PlannerGoal` 接入 token-bound candidate，而且仍止于 `/follow/test_cmd_vel`。接入真实平台前还应
评估位置滞回、目标速度预测和下游重规划节流，避免移动目标导致规划器频繁取消与重建。被跟随者仍应
保留人体安全半径，不能为了到达目标而从障碍层中完全删除。

局部避障还必须增加独立的障碍物输入和滚动局部代价地图；当前人物测距不能替代环境感知。第一版可用
2D 激光雷达，或经过地面、自体和噪声过滤的深度点云，并明确机器人 footprint、膨胀半径、盲区、
最大速度/加速度和停止距离。没有后向感知时，硬件 profile 默认不应允许倒车。

SCAN-Planner 作为三维复杂环境的首选高级后端，但以固定 revision 的独立 adapter 接入，不能让核心包
依赖其仿真、显示或机器人描述节点。DWA/TEB 可作为平坦室内的对照或后续可选 adapter，MPC 留作更
后期实验方向。框架的 `planner_backend` 接口不与单一实现或已经归档的 ROS1 Navigation 深度耦合，
为以后替换实现或迁移 ROS2/Nav2 保留边界。ROS Navigation 对局部规划器的标准输入包括里程计、
传感器数据和目标，并输出安全速度命令；DWA 与 TEB 的适用语义可参考
[ROS Navigation](https://github.com/ros-planning/navigation) 和
[TEB local planner](https://github.com/rst-tu-dortmund/teb_local_planner)。

### 3. 建立 `odom` 坐标与时空基准

`odom` 是局部规划的前置条件，而不只是后续优化项。底盘 adapter 或状态估计器应提供唯一、连续的
`odom -> base_footprint/base_link` TF，并同步发布带速度和协方差的 `/odom`。二维规划优先使用平面化
的 `base_footprint`；`base_link` 继续表示机体本体，并通过 URDF/静态 TF 连接相机、UWB 和避障传感器。
同一条 TF 边只能有一个发布权威，不能用静态 identity TF 冒充真实里程计。

| 坐标 | 当前局部规划是否需要 | 作用 |
| --- | --- | --- |
| `base_link` | 必需 | 机器人机体和相对目标的主体坐标 |
| `base_footprint` | 建议 | 去除俯仰、横滚和升沉对二维规划的影响 |
| `odom` | 必需 | 短期连续、允许长期漂移的局部规划参考系 |
| `map` | 暂不需要 | SLAM、重定位、持久地图、跨房间和全局路径使用 |
| `world` | 不建议加入核心 TF | 仅在仿真真值、动捕或外部绝对坐标系统有明确语义时由适配层提供 |

当前不需要新建名为 `world` 的坐标。REP-105 中 `odom` 本身就是连续的局部 world-fixed frame；
`robot_localization` 的 `world_frame` 是选择 `odom` 或 `map` 的配置概念，并不要求存在 `/world` TF。
只有未来加入 SLAM、全局重定位或固定地点导航时，才增加标准的
`map -> odom -> base_footprint -> base_link`。若使用地理坐标或多机器人共享全球参考，再评估 `earth`；
不要同时创建含义重叠的 `world`、`map` 和 `odom`。坐标语义以
[REP-105](https://www.ros.org/reps/rep-0105.html) 为准。

真实规划接入前，还需修正当前视觉定位中“相机与 `base_link` 重合且同向”的简化假设：图像应使用
`camera_optical_frame`，相机、UWB 和避障传感器应有真实外参，并在测量时间戳上通过 tf2 转换。
目标 TF 继续只用于可视化；带时间戳、有效性、session 和 mode 的目标消息才是运动权威。

### 推荐实施顺序与验收门

实际工程顺序建议为：

1. UWB 驱动与标准 adapter 可独立并行开发，先完成时间戳、质量、断连和标定契约。
2. 接入真实 `/odom`、`odom -> base_footprint/base_link` 和全部传感器静态外参。
3. 接入激光或深度障碍物数据，建立 rolling local costmap、footprint 和碰撞膨胀参数。
4. 在真实 odom/TF 上验证现有 `tracking_goal_manager` 的安全跟随点、超时、跳变抑制与 generation，
   再补充目标短时预测和下游重规划节流。
5. SCAN-Planner 的 clean shadow 基线、3C token-bound 隔离候选链和独立 patched overlay 合成 smoke
   已建立。下一步用真实激光、odom 和完整视觉栈验证并发资源/热功耗、故障注入及障碍性能；全程仍只
   输出 `/follow/test_cmd_vel`，且不能用 planner-only smoke 代替 upstream shutdown 缺陷的修复与验收。
6. 受控低速场地通过后才连接底盘，随后用同一场景比较 direct_p 与其他 planner；确有全局导航需求时再加 `map` 和
   global planner。

每一阶段至少验证：目标、odom、TF、障碍传感器或 planner 任一超时都在设定 TTL 内归零；规划器不能
绕过现有安全门；速度与加速度限制在规划器和最终控制器之间保持一致；静态墙、突然出现的障碍、横穿
行人、窄通道、目标急停/转向和短时遮挡场景零碰撞。还应持续记录规划频率与 P95 延迟、最低障碍间距、
跟随距离误差、速度抖动、重规划次数和失败率，并用固定 rosbag/仿真场景与现有 P 控制基线比较。

后续可补充的优化包括：视觉/UWB/odom 的硬件时间同步，带协方差的目标滤波与速度预测，遥控/跟随/
急停的速度仲裁，独立于规划器的近障硬停车和机器人侧 TTL watchdog，以及 `/diagnostics` 中的 odom、
TF、costmap、规划耗时和停车原因。局部规划解决的是短视距避障；若需要绕出 U 形障碍、跨房间或按
固定路线行进，才进入全局地图与全局规划阶段。

## 协议迁移与当前限制

### 从 `go2_follow` 迁移到 `hand_up_follow`

`0.5.0` 将 ROS 包由 `go2_follow` 重命名为 `hand_up_follow`。话题、服务名称和消息字段保持不变，
但 ROS datatype 的包前缀已经改变，例如 `go2_follow/TrackedTarget` 变为
`hand_up_follow/TrackedTarget`。这是破坏性迁移：必须停止全部旧节点，清理工作区的 `build`、
`devel`（以及存在时的 `install`）后全量重编，并重新 source 新工作区。所有外部 Python import、
launch、消息/服务客户端及 rosbag 回放流程也必须同时升级；旧、新 datatype 不能在同一权威话题上混用。
Git 忽略的本地模型不会随包目录自动迁移：应把 ReID ONNX 放到 `hand_up_follow/models/reid/`，把目标
平台生成的 Pose engine 放到 `hand_up_follow/models/pose/`，并在启动前重新校验文档给出的 SHA-256；
也可以通过 launch 的 `model:=` 与 `reid_model_path:=` 显式指定其他绝对路径。

现有任务/动作层包含 `TaskState`、`TaskTarget`、`SafetyState`、`ActionStatus` 和任务服务；
目标会话与第二阶段协议又新增 `TargetSession`、`ReidCandidate`、`ReidResult` 与
`ReleaseTargetSession`，并修改跟踪、定位、行为和 launch 接线。
部署时
必须停止全部旧节点、清理并重新编译整个工作区，同时升级所有外部生产者、消费者和服务客户端。
旧的 Trigger 客户端不能调用自定义服务，使用旧 `FollowStatus` 或旧任务目标类型的 rosbag 也不能
直接回放。`uwb_primary` 要求新鲜的任务状态心跳；没有该话题时会进入 IDLE，而不会让视觉抢占或
在不确定任务状态下继续移动。这是新的安全语义。尤其禁止让绕过 ROS MD5 校验的旧桥接继续发送
模式数字或无 task_id 的视觉目标。

TF 只用于显示和调试：localizer 发布 `base_link → visual_candidate`，target session manager
只在候选已授权时发布 `base_link → visual_target`，behavior manager 在选中目标时发布
`base_link → selected_target`。目标失效后，TF buffer 仍可能在缓存期内返回旧变换，而且 TF
没有 valid、session state、mode 或 armed 语义。控制逻辑必须以当前的 `/follow/visual_target`、
`/follow/selected_target`、`/follow/target_session` 和 `SafetyState` 为准；**旧 TF 不能作为运动授权**。

显式 start 只使用“当前手势会话授权的视觉目标”，并不证明人的真实身份。0.7 s 运动目标超时不会
改变 session_id；同一 opaque ByteTrack ID 在 2 s 内恢复时可继续原会话。超过 2 s 会话释放后，
必须通过新手势产生新 session_id。目标会话与任务层都会拒绝异常位置跳变，但遮挡、目标交叉时的
框匹配连续性仍不等于真实身份 ReID。第二阶段的 OSNet backend 只能比较当前会话 gallery 与候选的
外观相似度；在现场阈值、误接受率和多人遮挡测试完成前仍不提供身份保证。`session_id` 和 `task_id`
都只用于各自权威进程内的防串线，不应当作永久身份、账号或跨重启数据库主键。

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
`~/.ros/hand_up_follow/action_executor_journal.json`；目录必须可写，而且多台机器人不能共享同一
journal 文件。条目数量由 `action_journal_max_entries` 限制。

当前唯一实现的 backend 是 `dry_run`：等待短暂配置时长后完成任务，但不调用音频、灯光、姿态或
任何平台专用运动接口。仓库当前不包含真实硬件 action backend，也不会把 dry-run 报告描述为机器人
真实动作成功。未来无论接入 Unitree、轮式底盘还是其他平台适配器，都必须独立做硬件安全审查，
默认 disabled，并保持相同白名单、零速门控、急停、超时、取消和 journal 约束。
