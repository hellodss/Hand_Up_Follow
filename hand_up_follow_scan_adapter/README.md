# hand_up_follow_scan_adapter

Optional ROS 1 adapter for evaluating SCAN-Planner behind the
`hand_up_follow` planner boundary. Stage 3A established the adapter boundary;
Stage 3B adds the pinned external runtime, bounded trajectory observer, and an
explicit real-overlay smoke harness. Those two stages remain shadow-only.
Stage 3C adds a separately patched, generation-bound candidate that may reach
only `/follow/test_cmd_vel` through the core router/controller. It remains an
isolated candidate, not physical motion authority.

## Safety boundary

- The adapter is disabled by default and the core remains
  `planner_backend:=direct_p`, `planner_shadow_backend:=none`.
- In the 3A/3B shadow path, SCAN-Planner's native `cmd_vel` is hard-remapped to
  `/follow/scan/raw_cmd_vel` and is
  only observed by the shadow monitor.
- Shadow output is not converted into a valid `PlannerCommand` and is not
  connected to `/follow/command` or `/cmd_vel`.
- In the 3C path, the patched runtime starts only `scan_planner_node`.
  `scan_trajectory_tracker_node` is the sole candidate controller and publishes
  `PlannerCommand`, never `Twist`; only the existing core controller may publish
  the literal `/follow/test_cmd_vel` selected by the dedicated wrapper.
- No adapter launch exposes a parameter that routes SCAN to `/cmd_vel`.
- The core package does not depend on or locate this package. All integration
  wrappers are owned here.

The upstream `run.launch` must not be used for this integration because it
also starts simulator, robot-description and gait nodes and exposes an
unisolated `cmd_vel`.

## Unified Catkin workspace (recommended deployment)

The preferred deployment is now one Catkin workspace containing two separate
Git work trees:

```text
follow_unified_ws/src/
  Hand_Up_Follow/   # core, adapter, bringup, YOLO packages
  SCAN-Planner/     # exact ROS1 pin plus the audited authority patch
```

SCAN remains five packages rather than being flattened into this adapter.
`tools/scan_unified_workspace.py` imports the exact SCAN pin, applies the same
audited six-file patch, installs a tool-owned `src/simulator/CATKIN_IGNORE`,
and builds a fixed whitelist of the six repository packages plus the five
planner packages. It rejects extra source entries, duplicate layouts, dirty
repositories, stale message ABI, unverified binaries, and any workspace whose
basename is not exactly `follow_unified_ws`.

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

The launch-only `hand_up_follow_scan_bringup` package provides default-off
complete compositions. `visual_range_scan_shadow_full.launch` selects the
legacy/shadow mode and keeps native Twist on `/follow/scan/raw_cmd_vel`.
`visual_range_scan_candidate_full.launch` selects patched planner-only mode,
never starts the native controller, and keeps the core output literal on
`/follow/test_cmd_vel`. Never enable both together.

The older `follow_ws` + `scan_ws` and `follow_ws` + `scan_candidate_ws`
procedures below remain supported as immutable regression and rollback paths.
The unified helper never edits or deletes them.

## Legacy independent overlays

The fail-fast overlay helpers and full Jetson procedure are documented in
[`docs/scan_overlay.md`](docs/scan_overlay.md). The clean Stage-3B workspace is
the dedicated `/home/sfnj/scan_ws`; the patched Stage-3C candidate uses the
separate `/home/sfnj/scan_candidate_ws`. The helpers validate the audited
revision, clean source, complete undeclared dependency set, fixed five-package
build whitelist, build artifacts, overlay source order, and static launch
safety contract. It never installs packages, edits upstream source, starts ROS
nodes, or removes an existing workspace.

Check the host and import the pinned source with explicit actions:

```bash
cd /path/to/hand_up_follow_scan_adapter
python3 tools/scan_overlay.py host-check
python3 tools/scan_overlay.py prepare --workspace /home/sfnj/scan_ws
```

Build only the five planner packages (`plan_env`, `path_searching`,
`bspline_opt`, `traj_utils`, and `scan_planner`) for deployment. The simulator
tree and its Armadillo/OpenGL dependencies are not part of the production
adapter. Source the SCAN workspace only in terminals that explicitly start
`scan_runtime.launch`. Build the fixed whitelist with:

```bash
python3 tools/scan_overlay.py build \
  --workspace /home/sfnj/scan_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash
```

The pinned upstream manifests do not completely declare all system
dependencies, so the helper explicitly verifies Eigen, PCL, OpenCV and the
required ROS `tf`/`cv_bridge` packages instead of treating `rosdep` as
sufficient evidence.

## Token-bound isolated candidate (Stage 3C)

Do not patch or reuse the clean `scan_ws`. `tools/scan_candidate_overlay.py`
accepts only an absolute workspace whose basename is exactly
`scan_candidate_ws`. It verifies the same pinned upstream commit plus the exact
bundled authority patch: the patch SHA-256, changed-file set, and complete Git
binary diff must all match. After a successful build it also writes an atomic
build attestation containing the planner binary SHA-256 and the exact MD5 of
all three generated authority messages; `verify` requires that attestation,
the candidate ABI marker, and two patch-only strings embedded in the
executable. A stale clean-upstream binary or a binary built against stale
message headers therefore cannot pass verification. Build/devel roots,
escaping output links, and a symlinked planner binary are rejected before any
build or verification step. The candidate `build`
action first runs the whitelist clean target and refuses to attest the result
unless the old planner executable was removed and rebuilt. The SCAN-derived patch is
Apache-2.0, as documented
in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md). Read-only preflight and
explicit preparation are:

```bash
python3 tools/scan_candidate_overlay.py patch-check
python3 tools/scan_candidate_overlay.py static-runtime-check
python3 tools/scan_candidate_overlay.py prepare \
  --workspace /home/sfnj/scan_candidate_ws
python3 tools/scan_candidate_overlay.py build \
  --workspace /home/sfnj/scan_candidate_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash
```

The candidate protocol is deliberately split across three owners:

```text
PlannerGoal
  -> scan_authority_bridge (CANCEL_ALL / CANCEL / APPLY)
  -> /follow/scan/authority_goal (ScanGoal)
  -> patched scan_planner_node
  -> /follow/scan/planning/bound_trajectory (ScanTrajectory)
     + /follow/scan/planning/authority_status (ScanPlannerStatus)
  -> scan_trajectory_tracker
  -> /follow/planner/scan_planner/command (PlannerCommand)
  -> planner_router (goal_bound)
  -> follow_controller
  -> /follow/test_cmd_vel
```

The bridge requires cancel acknowledgement before a changed authority can be
applied. An accepted lease is refreshed only by replaying the exact same
envelope and sequence; replay never means a new plan. A redispatch caused only
by `max_dispatch_interval` waits for a matching `ACTIVE` trajectory and does
not cancel an APPLY that is still `PLANNING`. A goal pose or yaw change beyond
its threshold can still cancel that `PLANNING` APPLY and begin a fresh
handshake. The tracker accepts only matching manager epoch, goal
revision/sequence/generation, planner epoch, and monotonic trajectory/status
ordering. Goal, planner status, trajectory, odom, or configured sensor lease
loss publishes an invalid zero command immediately.

The tracker is the sole publisher of
`/follow/scan/planning/execution_frozen`. A fresh `true` heartbeat means only
that its own monotonic trajectory clock is paused by the heading gate. It has a
bounded wall-time freeze budget, cannot refresh command authority by itself,
and is followed by a final `false` on orderly shutdown. If the tracker dies,
the frozen topic stops and the router/controller watchdogs must zero the test
output within their own 0.25 s budgets.

The production candidate wrapper fixes the router command TTL, router/manager
goal TTL, and final controller TTL to `0.15 s`, and raises the goal manager to
`50 Hz`. Adapter goal, dispatch, planner-status, odom, sensor and sensor-pose
leases remain at most `0.20 s` with a `50 Hz` worker. Startup validation uses
lease plus worker period—not the lease alone—against the `0.25 s` safety
ceiling.

Both candidate wrappers default to off. `scan_candidate.launch` starts only
the bridge and tracker when explicitly enabled; it never pulls in an external
SCAN package. `visual_range_scan_candidate.launch` defaults to starting no
nodes at all. When explicitly enabled it fixes the core to `goal_bound`, enables
bounded `vy`, selects the candidate topic, starts the tracking goal manager,
requires both a fresh sensor measurement and matching sensor pose, and
hard-codes `/follow/test_cmd_vel`. The final controller is still disarmed until
`/follow/set_armed` is called.

The lower-level `scan_candidate.launch` keeps `require_sensor=false` and
`require_sensor_pose=false` only so its no-SCAN synthetic contract tests remain
self-contained. Those defaults are not a deployment profile; the visual
candidate wrapper overrides both to `true`, and a real-candidate experiment
must not weaken them.

The patched runtime is a separate, explicitly sourced process:

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
source /home/sfnj/scan_candidate_ws/devel/setup.bash
python3 /home/sfnj/follow_ws/src/hand_up_follow_scan_adapter/tools/scan_candidate_overlay.py \
  runtime-check --workspace /home/sfnj/scan_candidate_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash
roslaunch hand_up_follow_scan_adapter scan_candidate_runtime.launch \
  odom_topic:=/odom sensor_type:=lidar \
  sensor_pose_topic:=/lidar/odom cloud_topic:=/lidar/points
```

In a second terminal on the same ROS master, start the default-off visual/core
wrapper explicitly:

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch hand_up_follow_scan_adapter visual_range_scan_candidate.launch \
  scan_candidate_enabled:=true \
  odom_topic:=/odom \
  sensor_pose_topic:=/lidar/odom cloud_topic:=/lidar/points
```

Together these two launches are the complete camera/YOLO/session/goal-bound
candidate flow; neither launch is a separate `camera-only` pipeline. The 3C
contract publishes token-bound `ScanTrajectory` and `PlannerCommand`, not a
RViz `nav_msgs/Path`. Use the non-authoritative Stage-3B observer when the task
is specifically to inspect sampled geometry in RViz, and do not describe that
Path as a 3C authority signal.

`scan_candidate_runtime.launch` starts exactly the patched planner, with
literal `fsm/authority_mode=true`, `odom` planning frame, bounded authority/
odom/sensor/frozen leases, and explicit token-topic remaps. It does not start
the native `closed_loop_controller`; native B-spline remains diagnostic-only
and the legacy unbound goal is remapped to a disabled topic.

The two new registered adapter tests do not require `scan_planner`. Their
matrix covers cancel/apply barriers, exact replay, bound trajectory tracking,
both cross-topic arrival orders, status dropout, router/controller isolation,
graph single-publisher ownership, disarm/arm, and emergency stop. On the
Jetson, a clean current-tree rebuild and serial run passed all 20/20 registered
rostest entries: the exact `catkin_test_results` summary was 59 tests,
0 errors, 0 failures, 0 skipped, with all 40 result XML files parseable.

The real patched-overlay candidate smoke remains explicit and unregistered
because `scan_candidate_ws` is optional:

```bash
rostest hand_up_follow_scan_adapter scan_candidate_overlay_smoke.test
```

After the token-chain recovery fixes, the Jetson run against the exact patched
overlay passed 2 tests, 0 errors, 0 failures, and 0 skipped. The harness streamed
synthetic odometry, sensor pose, and a single-point cloud at 30 Hz, explicitly
armed the controller, and
kept its only Twist output at `/follow/test_cmd_vel`. Goal, odometry, and
sensor-pose/cloud dropouts, plus SIGKILL of the bridge, tracker, and patched
planner, each produced a zero Twist within the 0.25 s ceiling. A respawned
tracker has a new `backend_epoch`, so recovery deliberately advanced the
`PlannerGoal` revision and generation and then established a new bridge
adapter epoch; it did not let the new tracker inherit the retired capability.

The final harness passed three consecutive runs, each with 2 tests, 0 errors,
0 failures, and 0 skipped. For every SIGKILL case it first proves downstream
zero output within 0.25 seconds and only then removes that dead test node's
stale ROS Master registrations. For bridge/tracker recovery it additionally
verifies the replacement's outgoing TCPROS connection before accepting
motion; the planner is killed last and intentionally is not respawned. This is
smoke-only orchestration for ROS 1 stale publisher-link aliasing when a rospy
process reuses the same XML-RPC URI, not a promise of independent production
node restart. The production adapter launch keeps bridge and tracker
`required=true`, fail-fast, and without independent respawn; the separate
patched-planner runtime also configures no respawn. Any future supervisor that
promises process-level recovery must provide an equivalent registration
cleanup or whole-group restart barrier.

Changing `PlannerCommand`, `FollowCommand`, `PlannerStatus`, or any `Scan*`
message changes ROS wire MD5 values. Move aside old `build/devel` artifacts,
perform a clean full build, and source only the new result before testing.

Stage 3C is not permission to connect a robot. Real sensor/odom/TF and complete
vision-stack concurrency, thermal/resource behavior, obstacle scenarios,
independent near-obstacle hard stop, robot-side TTL watchdog, physical stopping
distance, and the legacy upstream-controller shutdown defect all remain active
blockers. The candidate smoke used synthetic support streams and did not test
those conditions. Keep `/cmd_vel` unconnected throughout this stage.

## Shadow run

The official full visual shadow flow is the pair below, not an additional
`camera-only` launch. `visual_range_scan_shadow.launch` starts usb_cam, YOLO
Pose/ByteTrack, hand-gesture session authority, the core target/goal chain, and
the shadow adapter; `scan_runtime.launch` supplies the separately built clean
SCAN planner/controller. Start the core and the default-off adapter wrapper:

```bash
roslaunch hand_up_follow_scan_adapter visual_range_scan_shadow.launch \
  scan_shadow_enabled:=true \
  sensor_pose_topic:=/lidar/odom \
  cloud_topic:=/lidar/points
```

In another terminal, after sourcing the external SCAN workspace, explicitly
start its isolated runtime with real odometry and sensor topics:

```bash
roslaunch hand_up_follow_scan_adapter scan_runtime.launch \
  odom_topic:=/odom \
  sensor_type:=lidar \
  sensor_pose_topic:=/lidar/odom \
  cloud_topic:=/lidar/points
```

`scan_runtime.launch` hard-codes the current shadow contract to the `odom` planning
frame and SCAN single-goal mode (`navi_mode=1`), and starts only
`scan_planner_node` plus `closed_loop_controller`. Its sliding-map TF child is
named `follow_scan_sliding_map` to avoid colliding with another SCAN instance.
Planner defaults copied
from the pinned revision live in adapter-owned `config/scan_runtime.yaml` and
are loaded inside the planner's private namespace; the upstream launch files
are not included. It does not start SCAN's simulator, robot model, gait
publisher or RViz. Camera
intrinsics and all sensor topics must be set for the actual hardware. With the
default fail-closed profile, the shadow monitor requires fresh odometry,
sensor pose, lidar/depth data and raw command heartbeats before reporting the
non-authoritative comparison path ready. By default `sensor_pose_topic` must
already be the actual sensor pose in `odom`, its `child_frame_id` must equal
the configured `sensor_frame`, and its timestamp must remain within 0.10 s of
the cloud/depth measurement. SCAN's pinned, hardware-specific extrinsic matrix
is disabled; `apply_upstream_hardcoded_extrinsic:=true` is only for an exactly
verified upstream mounting and must not be used as a generic TF substitute.

The controller's native `cmd_vel` remap is deliberately hard-coded to
`/follow/scan/raw_cmd_vel` rather than exposed as a launch argument. Editing it
to `/cmd_vel` or `/follow/test_cmd_vel` violates the shadow safety boundary.
Some upstream visualization markers still carry legacy `world`/`map` labels;
they are diagnostic-only and must not be used as TF or goal authority.

Expected isolation throughout the shadow stages:

```text
/follow/planner/goal -> scan_goal_bridge -> /follow/scan/goal
SCAN planner -> /follow/scan/planning/bspline
SCAN controller -> /follow/scan/raw_cmd_vel -> scan_shadow_monitor

direct_p -> planner_router -> follow_controller -> /follow/test_cmd_vel
```

### Isolated synthetic RViz demo

`scan_shadow_rviz_demo.launch` is a reusable Stage-3B visualization exercise
for the clean `scan_ws` overlay. Run it on a dedicated ROS master after
sourcing Noetic, `follow_ws`, and `scan_ws` in that order:

```bash
roslaunch hand_up_follow_scan_adapter scan_shadow_rviz_demo.launch
```

The launch does not start a camera, YOLO, the core planner router, the core
follow controller, an action executor, or any arming service. Its synthetic
input node publishes only odometry plus exact-stamp `odom -> base_link` TF,
the matching lidar pose, a lidar point cluster, and a visual target bearing.
It deliberately does not publish `RangeState`, `PlannerGoal`, a planner
command, or any velocity. Instead, the existing core nodes perform the data
path used by the demo:

```text
synthetic TargetObservation + range_sensor_node (constant 3.0 m)
  -> target_localization -> behavior_manager -> tracking_goal_manager
  -> Stage-3B goal bridge -> clean SCAN -> sampled shadow Path
```

The core `range_sensor_node` is the sole `/follow/range` publisher in this
launch. The default 3.0 m measurement and zero target bearing produce a target
3.0 m straight ahead. The goal manager continues to load
`planner_goal_standoff_distance` from the core configuration—currently
1.2 m—so the expected initial goal is about 1.8 m ahead. No launch override
duplicates that safety policy.

Synthetic topics are isolated below `/follow/scan/demo`; the safety-fixed
native raw Twist remains `/follow/scan/raw_cmd_vel`. In REP-103 coordinates,
`+x` is forward and `+y` is left. The default lidar cluster is therefore at
`x=1.0`, `y=+0.2` m, left-front of the stationary synthetic robot. Useful
topics are:

| RViz display or check | Topic | Type |
| --- | --- | --- |
| Fixed frame | `odom` | TF frame |
| Obstacle points | `/follow/scan/demo/cloud` | `sensor_msgs/PointCloud2` |
| Sampled shadow path | `/follow/scan/demo/trajectory` | `nav_msgs/Path` |
| Native SCAN goal | `/follow/scan/demo/native_goal` | `geometry_msgs/PoseStamped` |
| Synthetic odometry | `/follow/scan/demo/odom` | `nav_msgs/Odometry` |
| Test range heartbeat | `/follow/range` | `hand_up_follow/RangeState` |
| Runtime health | `/follow/scan/demo/runtime_diagnostics` | `diagnostic_msgs/DiagnosticArray` |

Set RViz Fixed Frame to `odom`, then add `PointCloud2`, `Path`, `Pose`, and
optionally `Odometry` displays using the topics above. Do not subscribe to the
inflated occupancy output for this demo: the pinned publisher performs an
expensive full-grid traversal whenever that output has a subscriber.

The range, bearing, and obstacle center are explicit demo inputs:

```bash
roslaunch hand_up_follow_scan_adapter scan_shadow_rviz_demo.launch \
  constant_range:=3.0 target_bearing:=0.0 \
  obstacle_center_x:=1.0 obstacle_center_y:=0.2
```

`/cmd_vel`, `/follow/command`, and `/follow/test_cmd_vel` must have no
publishers while this standalone demo owns its dedicated ROS master. The only
Twist publisher is SCAN's native controller on the hard-coded
`/follow/scan/raw_cmd_vel`; it remains observation-only and cannot be remapped
by this launch. Stop the whole launch together rather than independently
killing the legacy native controller, whose upstream shutdown defect is noted
below.

The Jetson synthetic run with those defaults produced a 75-point cloud and a
114-sample Path ending near `(1.797, 0.002)`. The path's lateral range was
`[-0.240, 0.006] m`, and its minimum distance from the obstacle center was
`0.388 m`; all three forbidden motion topics had zero publishers. This is a
repeatable visualization check, not a real-sensor or obstacle-avoidance
performance claim.

## Sampled shadow trajectory and runtime health

When `scan_shadow_enabled:=true`, `scan_trajectory_observer_node` validates
the pinned native B-spline wire contract and evaluates it with de Boor's
algorithm. It publishes a diagnostic-only sampled path on
`/follow/scan/shadow/trajectory` and health information on
`/follow/scan/shadow/runtime_diagnostics`. An empty Path revokes a previously
shown path when the trajectory becomes malformed or reaches either its ROS
execution deadline or independently calculated wall-time deadline. This
keeps visualization honest even when `/clock` freezes.
Fresh `execution_frozen=true` heartbeats pause both observer execution clocks,
matching the pinned controller's rotate-in-place behavior; a stale frozen
heartbeat never extends the trajectory.

The native `scan_planner/Bspline` message has no Header, frame, planner epoch,
goal generation or cancel acknowledgement. The sampled Path frame therefore
comes from this adapter's hard-coded `odom` runtime contract; it is not frame
evidence from SCAN. Diagnostics always report `motion_authority=false`,
`goal_binding=unavailable_upstream` and
`fsm_state=unobservable_upstream`. The pinned `DataDisp` message is useful
only as a wall-receipt FSM-process heartbeat: its five numeric fields are
never assigned by the upstream source and must not be interpreted as an FSM
state. A B-spline update cadence warning also does not invalidate a one-shot
trajectory that remains inside its knot-derived duration.

Inflated occupancy observation is disabled by default. The pinned map
publisher traverses the complete inflated grid whenever it has a subscriber,
which is roughly four million voxels with the current 10 x 10 x 5 m, 0.05 m
configuration and can materially load Jetson. Enable it only for a short,
intentional measurement:

```bash
roslaunch hand_up_follow_scan_adapter scan_shadow.launch \
  scan_shadow_enabled:=true observe_occupancy:=true
```

Even then, occupancy freshness means only a recent wall-time message in the
configured `odom` frame. The pinned publisher leaves its timestamp at zero
and can continue publishing without a new sensor integration, so this signal
does not prove that the map contains fresh obstacle measurements.

Stopping or invalidating a goal cannot cancel an upstream SCAN trajectory at
the clean Stage-3B revision. The monitor therefore revokes shadow validity on
timeout, but the raw command remains non-authoritative. Stage 3C adds those
generation-aware acknowledgement, cancel, monotonic watchdog and lateral
velocity contracts only in its separate patched candidate; it does not upgrade
or grant authority to this legacy shadow path.
The pinned controller's normal planning pipeline remained stable during the
Phase-3B smoke, but an explicit `rosnode kill`/Ctrl-C shutdown can terminate
`closed_loop_controller` with `boost::lock_error` and exit code -6. That
upstream shutdown defect must also be fixed before active integration.

## Explicit real-overlay smoke test

The real SCAN acceptance harness is installed but deliberately not registered
with CTest because `scan_ws` is optional. After sourcing Noetic, `follow_ws`,
and `scan_ws` in that order, run it on a dedicated ROS master:

```bash
rostest hand_up_follow_scan_adapter scan_overlay_smoke.test
```

It supplies synthetic goal, odometry, lidar-pose, and lidar-cloud streams and
requires a real native B-spline, sampled shadow Path, isolated raw Twist, and
complete observer diagnostics. It fails if `/cmd_vel`, `/follow/command`, or
`/follow/test_cmd_vel` gains a publisher. It then samples process resources
and intentionally stops the planner and controller to exercise dropout
diagnostics, so it must not share a ROS master with another experiment. None
of these checks grants SCAN motion authority.

Phase-3B Jetson acceptance first ran the five nodes without synthetic inputs.
No publisher appeared on any of the three forbidden motion topics; the only
native raw publisher was the controller on `/follow/scan/raw_cmd_vel`, where
its no-input output was zero. The full synthetic run then observed the pinned
native B-spline MD5, a 65-sample Path, and about 100 Hz of nonzero isolated raw
Twist. Killing the planner made its heartbeat stale while the legacy
controller continued the old isolated raw trajectory. Killing the controller
made raw and frozen heartbeats stale; the monitor emitted an invalid,
no-target, generation-zero, all-zero shadow command, and the raw/B-spline
publishers disappeared from the graph. This is evidence for observation and
graph isolation, not evidence that the upstream controller is safe to grant
motion authority.

Across the measured six-core Jetson synthetic-shadow runs, five-node RSS was
about 333--343 MiB and aggregate CPU was about 338--375% (56--63% of logical
CPU capacity), with roughly 5.3--5.5 GiB available memory. Native goals and
B-splines were each about 1 Hz and the isolated controller output about 100
Hz; the planner dominated CPU use. The harness guards this profile at 500%
aggregate and 85% normalized CPU. This is not a deployment benchmark or an
obstacle-avoidance performance test: real lidar traffic, YOLO, the complete
follow stack, and their concurrent thermal/power behavior remain untested.
