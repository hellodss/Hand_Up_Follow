# go2_follow

ROS1 Noetic visual-following nodes. The package consumes YOLO detections and ends at
`geometry_msgs/Twist` on `/cmd_vel`; it contains no Unitree SDK or robot driver.

## Start the logic and synthetic-input pipeline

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
bearing, requested/output velocities, armed state, emergency-stop state, task state
and stop reason. The canonical task lifecycle is also available on
`/follow/task_state`; the independent action lifecycle is published on
`/follow/action_status`.

Behavior modes have distinct semantics: `IDLE` means no active target, `FOLLOW` is
continuous tracking, `APPROACH` is a temporary task-target approach, `HOLD` is a
task-arrival stop, and `ACTION` is reserved for a stopped interaction executor. Target
source, task state and safety state are independent. Thus `visual_range` uses FOLLOW
for its visual target, while `uwb_primary` uses FOLLOW for UWB. Under `uwb_primary`,
vision can become an APPROACH target only after an explicit visual task has started.

Version 0.2 changed the numeric mode constants and message MD5. Version 0.3 added
`TaskState`/`TaskTarget` and the task services. Version 0.4 adds `SafetyState` and
`ActionStatus`, and adds task/safety revisions to `CompleteTask`. Stop all older nodes and
rebuild the full workspace before launch; external publishers, subscribers and recorded
bags using changed message definitions are not wire-compatible.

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

Without UWB hardware, the default launch starts an `available=false` placeholder. With
no explicit visual task it remains safely stopped even if a person is visible:

```bash
roslaunch go2_follow uwb_primary_follow.launch
```

With a real adapter publishing `go2_follow/UwbState` on `/uwb/state`, disable the
placeholder to avoid two publishers on the same topic:

```bash
roslaunch go2_follow uwb_primary_follow.launch use_uwb_placeholder:=false
```

`uwb_target_adapter_node` converts distance and orientation to `/follow/owner_target`.
With no active task, the behavior manager ignores visual candidates and selects the UWB
owner in FOLLOW. This prevents an arbitrary detected person from taking control merely
by remaining in view.

## Explicit visual tasks

The task manager exposes three task-ID-aware services:

```bash
rosservice call /follow/task/start \
  "request_id: 1101
action: 'hello'
timeout: 30.0"
rosservice call /follow/task/cancel \
  "task_id: 1
reason: 'operator_cancelled'"
# Replace 1/4/7 below with the current task/action and SafetyState revisions.
rosservice call /follow/task/complete \
  "task_id: 1
revision: 4
safety_revision: 7
action_success: true
detail: 'hello_done'"
rostopic echo /follow/task_state
```

Only one task may be active. Start is accepted only when a fresh
`TARGET_TRACKED` visual candidate already exists; NONE and COASTING candidates are
rejected, so consent cannot be left open for a later passer-by. `StartTask` uses
`request_id` for idempotent retries, allocates a process-randomized monotonic `task_id` and
binds that candidate to the new task. `CancelTask` and `CompleteTask` only mutate the
matching task; complete is accepted only in ACTION when `task_id` and `revision`
match and the supplied `safety_revision` still names a fresh armed/non-estopped
`/follow/safety_state`. Callers must read both topics immediately before completion.
The old prototype used empty-request `std_srvs/Trigger` calls at
`/follow/start_visual_task`, `/follow/cancel_task` and `/follow/complete_action`. They
could only mean “operate on the current task” and could not provide task-ID matching or
per-request options. External integrations must migrate to the custom services above
and must not assume Trigger had equivalent semantics.

The normal state flow is:

```text
IDLE -> ACQUIRING -> APPROACHING -> HOLDING -> ACTION -> COMPLETED -> IDLE
```

Before ACTION, an unstable acquisition or hard target loss enters FAILED. A total-task
timeout or ACTION timeout also enters FAILED. A cancel enters CANCELLED, and an emergency
stop cancels an active task. Terminal states remain visible briefly
before returning to IDLE. `TaskState` and `TaskTarget` both carry `task_id` and a monotonic
`revision`; consumers must only combine a target with the matching active state, preventing a delayed target
from an older task from reopening the visual gate.

During APPROACHING, short COASTING remains bounded by the existing lost-target velocity
limits. The task binds a nonzero tracker lock-generation `track_id`; a hard visual loss,
lock-generation change, or abnormal target-position jump ends the task instead of acquiring
another person under the same `task_id`. This is continuity gating, not biometric identity
or ReID. After the task closes, normal UWB FOLLOW may resume. Reaching the target
must remain in HOLD for `task_hold_confirm_time` before entering ACTION.

ACTION is a stopped interaction state. Both the decision and base controller keep
`/cmd_vel` at zero. The UWB launch now starts a separate `action_executor_node` using
the only currently available backend, `dry_run`. It waits for a fresh safety heartbeat,
armed state, cleared emergency stop, fresh zero velocity and the configured guard time;
then it claims the exact `(task_id, revision, action)` once and reports completion through
`/follow/task/complete`. Repeated TaskState heartbeats do not repeat the action. A small
on-disk journal and its exclusive process lock also prevent a completed/claimed key from being replayed after a process
restart. A latched ACTION first seen after executor startup stays blocked unless this process
observed its valid HOLDING-to-ACTION revision edge. The journal path must be writable and
unique to one robot.

`dry_run` only validates this handshake and waits for `action_dry_run_duration`; it does
not play audio, call `SportClient.Hello()`, or command a posture. The current Jetson has no
installed `unitree_sdk2py` or `go2_webrtc_driver` backend, so no physical Unitree action is
available in this release. Unknown/non-ready backends fail closed instead of being treated
as success. Inspect or disable the executor with:

```bash
rostopic echo /follow/action_status
rosservice call /follow/action/set_enabled "data: false"
rosservice call /follow/action/set_enabled "data: true"
```

The UWB test configuration enables execution on startup only because its backend is
`dry_run`; a future physical backend must start disabled and be explicitly enabled after
its robot-side safety review. To retain manual completion during integration, launch with
`use_action_executor:=false` and call `/follow/task/complete` with the current task ID,
task revision and safety revision.
The UWB launch treats `task_manager_node` as required; if its heartbeat disappears,
the behavior manager fails closed instead of continuing from a stale task state.

## Tracker debug image

When subscribed, `/follow/tracker_image` shows the ROI, image center line, detector
candidates, locked target center, tracking state, confidence, and estimated bearing.
View it with an RViz Image display or:

```bash
rqt_image_view /follow/tracker_image
```
