# Reproducible SCAN-Planner overlay

Stage 3B uses a dedicated catkin workspace for the pinned SCAN-Planner source.
The overlay is optional and has no motion authority. It must not be placed in,
copied into, or committed by the `Hand_Up_Follow` repository.

The audited source identity is:

```text
repository: https://github.com/wuyi2121/SCAN-Planner.git
revision:   348e8a590a50a5a6bbab8d8c6dcfd171f009be26
packages:   plan_env, path_searching, bspline_opt, traj_utils, scan_planner
```

`scan_planner` is the ROS package name even though its upstream source
directory is `src/planner/plan_manage`.

## Unified workspace

New deployments should use one dedicated Catkin workspace while retaining two
independent Git checkouts:

```text
/home/sfnj/follow_unified_ws/src/Hand_Up_Follow
/home/sfnj/follow_unified_ws/src/SCAN-Planner
```

Run `tools/scan_unified_workspace.py` from the adapter checkout. The workspace
basename must be exactly `follow_unified_ws`; `src` may contain only the two
repositories and Catkin's canonical `CMakeLists.txt`. The Hand Up Follow tree
must be clean and resolve to the official origin. SCAN must be the exact pin
listed above with the byte-identical authority patch and one tool-owned
`src/simulator/CATKIN_IGNORE`. That ignore file prevents the seven upstream
simulator/description packages from entering Catkin discovery.

```bash
source /opt/ros/noetic/setup.bash
python3 tools/scan_unified_workspace.py static-check
python3 tools/scan_unified_workspace.py prepare-scan \
  --workspace /home/sfnj/follow_unified_ws
python3 tools/scan_unified_workspace.py build \
  --workspace /home/sfnj/follow_unified_ws
python3 tools/scan_unified_workspace.py runtime-check \
  --workspace /home/sfnj/follow_unified_ws
```

The fixed whitelist contains `hand_up_follow`, the adapter, the launch-only
bringup package, three YOLO packages, and SCAN's five planner packages. A
successful build writes the same binary/message-ABI attestation used by the
candidate overlay. `runtime-check` expands both complete, default-off bringup
launches without starting nodes and proves that candidate mode omits the
legacy controller.

The previous two-overlay procedures remain below as regression/rollback
instructions. Do not source a legacy overlay together with the unified
workspace.

## Stage-3C patched candidate overlay

Stage 3C does not modify, adopt, or rebuild the clean Stage-3B `scan_ws`. It
uses `tools/scan_candidate_overlay.py` and a second workspace whose absolute
path must have basename `scan_candidate_ws` (recommended:
`/home/sfnj/scan_candidate_ws`). The candidate helper reuses the audited source
identity above and additionally pins the bundled
`patches/scan_planner_authority.patch` by SHA-256, exact six-file change set,
and byte-identical full Git diff. A clean tree, an extra file, a different
patch, or the basename `scan_ws` is rejected.

`build` writes an atomic candidate-build attestation containing the exact
patch, planner-binary SHA-256, and the exact MD5 of all three generated
authority messages. `verify` requires that attestation to match the current
executable and generated message contracts, and checks the candidate ABI
marker plus two patch-only strings in the binary. Build/devel roots, escaping
output links, and a symlinked planner binary are rejected before compiling or
verification. Before compiling, the helper runs the fixed whitelist's clean
target and refuses to continue if the old planner executable remains. This
prevents a stale clean-upstream `scan_planner_node` from
satisfying a source checkout check after the authority patch changes.

The bundled patch is a derivative modification of Apache-2.0 SCAN-Planner
source and is distributed under Apache License 2.0; see
[`../THIRD_PARTY_NOTICES.md`](../THIRD_PARTY_NOTICES.md) and the bundled full
[`Apache-2.0` license text](../LICENSES/Apache-2.0.txt). The adapter's MIT
license does not relicense that patch or the patched external work tree.

Run the read-only patch/launch gates before the explicit import:

```bash
cd /home/sfnj/follow_ws/src/hand_up_follow_scan_adapter
python3 tools/scan_candidate_overlay.py patch-check
python3 tools/scan_candidate_overlay.py static-runtime-check
python3 tools/scan_candidate_overlay.py prepare \
  --workspace /home/sfnj/scan_candidate_ws
python3 tools/scan_candidate_overlay.py build \
  --workspace /home/sfnj/scan_candidate_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash
```

Before runtime, source Noetic, the freshly rebuilt follow workspace, and then
the candidate workspace. `runtime-check` expands the launch without starting
ROS nodes and requires exactly `/scan_planner_node`:

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
source /home/sfnj/scan_candidate_ws/devel/setup.bash
python3 tools/scan_candidate_overlay.py runtime-check \
  --workspace /home/sfnj/scan_candidate_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash
```

The patched runtime is planner-only. Literal `fsm/authority_mode=true` disables
the legacy unbound goal path and requires token-bearing `ScanGoal`; the planner
returns `ScanTrajectory` and `ScanPlannerStatus` bound to the same PlannerGoal
authority. The legacy native controller is forbidden. The adapter-owned
tracker is `/follow/scan/planning/execution_frozen`'s sole publisher and emits
only `PlannerCommand`, while the core router/controller retain their independent
goal, command and 0.25 s wall-time watchdogs. The dedicated visual wrapper is
default-off, requires fresh sensor data plus a matching sensor pose, and
hard-codes its only Twist output to `/follow/test_cmd_vel`.

The authority bridge requires the `CANCEL_ALL/CANCEL/APPLY` acknowledgement
barrier before changing authority. A redispatch caused only by
`max_dispatch_interval` waits for the matching trajectory to be `ACTIVE`; it
does not cancel an APPLY that is still `PLANNING`. A goal pose or yaw change
beyond its configured threshold can still cancel that `PLANNING` APPLY and
start a new handshake.

That wrapper fixes router command, goal authority, and controller TTL to
`0.15 s`, raises the goal manager to `50 Hz`, and keeps every adapter
prerequisite lease at most `0.20 s` with a `50 Hz` worker. Startup validation
checks lease plus worker period against the `0.25 s` ceiling; the explicit
smoke measures the first zero Twist from each injected fault against the same
ceiling.

The lower-level candidate adapter defaults both direct sensor requirements to
false solely for synthetic no-SCAN tests. The visual candidate wrapper
overrides them to true; do not weaken those requirements in a real-candidate
experiment.

Run the application side in a second terminal on the same ROS master; the
planner-only runtime and this wrapper form one complete flow:

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
roslaunch hand_up_follow_scan_adapter visual_range_scan_candidate.launch \
  scan_candidate_enabled:=true \
  odom_topic:=/odom \
  sensor_pose_topic:=/lidar/odom cloud_topic:=/lidar/points
```

This starts the camera/YOLO/session/core and adapter side. It is not a separate
`camera-only` pipeline. Stage 3C publishes token-bound `ScanTrajectory` and
`PlannerCommand`; it currently has no `nav_msgs/Path` output for RViz. The
Stage-3B sampled Path must remain explicitly non-authoritative.

Registered synthetic candidate tests never source this optional overlay. On
the Jetson, a clean current-tree rebuild and serial run passed all 20/20
registered rostest entries. The exact `catkin_test_results` summary was
59 tests, 0 errors, 0 failures, 0 skipped, and all 40 result XML files were
parseable. The earlier 17-entry/41-test result remains the historical Stage-3B
baseline, not the current Stage-3C total.

The real patched-overlay candidate harness is explicit and unregistered
because the overlay is optional. After sourcing Noetic, `follow_ws`, and
`scan_candidate_ws` in that order, run it on a dedicated ROS master:

```bash
rostest hand_up_follow_scan_adapter scan_candidate_overlay_smoke.test
```

After the token-chain recovery fixes, the Jetson run against the exact patched
overlay passed 2 tests, 0 errors, 0 failures, and 0 skipped. It used 30 Hz
synthetic odometry and sensor-pose support plus a single-point lidar cloud,
explicitly armed the controller, and
kept the only Twist output at `/follow/test_cmd_vel`. Goal, odometry, and
sensor-pose/cloud dropouts, plus SIGKILL of the bridge, tracker, and patched
planner, each produced a zero Twist within the 0.25 s ceiling. After tracker
restart, recovery required a new `PlannerGoal` revision/generation and a new
bridge adapter epoch; a new backend epoch was not allowed to inherit the old
goal capability.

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

Here “real patched-overlay” means the exact patched planner executable, not
real-world sensing. This smoke did not use real lidar, YOLO, or a physical
robot and did not measure full-stack load, thermal behavior, obstacle
avoidance, or stopping distance. It also does not close the legacy
upstream-controller shutdown issue because the candidate runtime intentionally
does not start that controller. Independent near-obstacle stop, a robot-side
watchdog, physical validation, and clean shutdown acceptance all remain
required. `/cmd_vel` must remain unconnected.

The new and modified ROS messages have different wire MD5 values. Do a clean
full rebuild of the follow workspace and source only its new `devel` result
before building or starting `scan_candidate_ws`.

## Safety model

The helper at `tools/scan_overlay.py` has no implicit action. Each invocation
must select one subcommand. `host-check`, `static-runtime-check`,
`source-check`, `verify`, and `runtime-check` are read-only. `prepare` imports
source, `adopt` writes only an ownership marker after full validation, and
`build` generates catkin artifacts. The helper:

- accepts only an absolute workspace whose basename is exactly `scan_ws`;
- never deletes, cleans, pulls, rebases, updates, patches, or installs
  software, and never fetches into an existing repository;
- makes `prepare` refuse a non-empty workspace that it did not create, while
  the separate explicit `adopt` action accepts only an exact clean layout;
- refuses a dirty tree, a different commit, a different origin, extra source
  entries, or a changed dependency manifest;
- requires `src/SCAN-Planner` itself to be the exact Git work-tree root rather
  than a subdirectory of a parent work tree;
- permits `src/CMakeLists.txt` only when it is the canonical catkin symlink
  resolving exactly to `/opt/ros/noetic/share/catkin/cmake/toplevel.cmake`;
- imports a local mirror with `git clone --no-hardlinks`, so the overlay does
  not depend on the mirror's object store;
- builds a fixed five-package catkin whitelist with `-j2 -l2`;
- checks that the build leaves the pinned source tree clean;
- checks the generated `Bspline` and `DataDisp` wire-contract MD5 values;
- never invokes `roslaunch` in start mode and never starts a ROS node.

The SCAN repository also contains simulator packages. They remain present in
the external clone for source reproducibility but are excluded by
`CATKIN_WHITELIST_PACKAGES`. The `scan_planner` package itself still compiles
its upstream simulator/gait executable targets; `scan_runtime.launch` starts
neither of them.

## Jetson workflow

Use the package source path from the follow workspace. The recommended
dedicated overlay is `/home/sfnj/scan_ws`.

First run the read-only host and launch checks:

```bash
cd /home/sfnj/follow_ws/src/hand_up_follow_scan_adapter
python3 tools/scan_overlay.py host-check
python3 tools/scan_overlay.py static-runtime-check
```

The host gate checks Ubuntu packages and ROS package visibility. It does not
run `apt` or `rosdep`. This is intentional because the pinned upstream package
manifests omit some real build dependencies, including OpenCV/cv_bridge,
message_filters, PCL conversions, and visualization messages. The explicit
gate checks Eigen, OpenCV, PCL, the compiler and all ROS headers used by the
five packages. `prepare` and `build` additionally require at least 3 GiB free
disk and 1.5 GiB combined available memory and free swap.

Import from the network with an explicit mutating action:

```bash
python3 tools/scan_overlay.py prepare \
  --workspace /home/sfnj/scan_ws
```

For an offline Jetson, an existing clean repository at the exact pinned commit
may be used only as a clone source. This does not move or modify that mirror:

```bash
python3 tools/scan_overlay.py prepare \
  --workspace /home/sfnj/scan_ws \
  --mirror /absolute/path/to/clean/SCAN-Planner
```

The imported overlay receives the canonical GitHub origin and an ownership
marker. A failed import is retained under a uniquely named
`src/.scan_planner_import_*` directory for inspection; the helper does not
silently remove it or adopt it on a later run.

If the exact overlay was already cloned manually, inspect it and explicitly
adopt it before build verification. `adopt` writes only the ownership marker;
it refuses any extra source entry, dirty state, wrong origin, wrong revision,
package mismatch, or license mismatch. The repository directory must be the
single audited path `/home/sfnj/scan_ws/src/SCAN-Planner`, must be the exact Git
top level, and must not inherit a parent work tree. If catkin has created
`src/CMakeLists.txt`, it must be the standard Noetic catkin toplevel symlink.

```bash
python3 tools/scan_overlay.py adopt \
  --workspace /home/sfnj/scan_ws
```

Build and then verify:

```bash
python3 tools/scan_overlay.py build \
  --workspace /home/sfnj/scan_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash

python3 tools/scan_overlay.py verify \
  --workspace /home/sfnj/scan_ws
```

Before every runtime experiment, verify the complete overlay order and expand
the adapter launch without starting it:

```bash
python3 tools/scan_overlay.py runtime-check \
  --workspace /home/sfnj/scan_ws \
  --follow-setup /home/sfnj/follow_ws/devel/setup.bash
```

The verified source order is:

```bash
source /opt/ros/noetic/setup.bash
source /home/sfnj/follow_ws/devel/setup.bash
source /home/sfnj/scan_ws/devel/setup.bash
```

`runtime-check` requires the adapter to resolve from the expected follow
workspace, requires exactly `scan_planner_node` and `closed_loop_controller`
in `scan_runtime.launch`, and checks the hard safety bindings:

- navigation mode is literal single-goal mode `1`;
- planning frame is literal `odom`;
- sliding-map child frame is `follow_scan_sliding_map`;
- all upstream absolute planning/grid-map topics are remapped;
- the native `cmd_vel` is hard-remapped to
  `/follow/scan/raw_cmd_vel` and is not configurable as a launch argument;
- no remap targets `/cmd_vel`, `/follow/command`, or
  `/follow/test_cmd_vel`.

Only after this preflight should the runtime be started manually through
`hand_up_follow_scan_adapter/scan_runtime.launch`. Never use the upstream
`run.launch`. Keep the core at `planner_backend:=direct_p`,
`planner_shadow_backend:=none`, and keep the controller output at
`/follow/test_cmd_vel` for the entire shadow phase.

For a dedicated end-to-end acceptance run, source the same three overlays and
execute:

```bash
rostest hand_up_follow_scan_adapter scan_overlay_smoke.test
```

This test is explicit and is not part of CTest. It starts the adapter-owned
shadow and SCAN runtime launches, synthesizes goal/odometry/lidar inputs,
checks the real B-spline-to-Path-to-isolated-Twist observation chain, samples
resources, and then kills both upstream runtime nodes to exercise dropout
diagnostics. Run it on its own ROS master; it intentionally disrupts those
nodes. The test fails if any publisher appears on `/cmd_vel`,
`/follow/command`, or `/follow/test_cmd_vel`.

The Phase-3B no-input probe found no publisher on any forbidden motion topic;
the controller was the only publisher of isolated raw Twist and its sampled
no-input values were zero. The full synthetic smoke observed the pinned native
B-spline, a 65-sample Path, nonzero isolated raw Twist, complete diagnostics,
and no motion authority. Planner death made the observer's FSM heartbeat stale
while the legacy controller continued its old isolated raw output. Controller
death then made raw/frozen heartbeats stale, forced an invalid, no-target,
generation-zero, all-zero shadow command, and removed raw/B-spline publishers
from the graph.

Across measured six-core Jetson runs, the five nodes used about 333--343 MiB
RSS and 338--375% aggregate CPU (56--63% of logical-CPU capacity), with about
5.3--5.5 GiB available memory. Native goal and B-spline rates were approximately
1 Hz and isolated raw Twist was approximately 100 Hz; `scan_planner_node`
dominated CPU use. The smoke guards are 500% aggregate and 85% normalized CPU.
These numbers do not include real lidar, YOLO, the complete follow runtime, or
combined thermal/power loading. They are not deployment acceptance, obstacle-
avoidance performance evidence, or approval for active control.

## Known upstream constraints

- `/body_pose_topic` is a legacy global ROS parameter read by both SCAN nodes.
  The adapter binds it to the selected odometry topic; check that another SCAN
  instance is not running before launch.
- The native goal message is not generation-aware and the controller's Twist
  is unstamped. Stopping or changing a follow goal cannot prove cancellation
  of an already published upstream trajectory.
- Planner death does not stop the pinned controller from executing its last
  trajectory. The Phase-3B observer detects the planner heartbeat loss, but
  that diagnostic is not a controller watchdog and is safe only because raw
  Twist remains isolated.
- The pinned planner/controller do not enforce monotonic odometry or sensor
  receipt watchdogs. Lidar pose/cloud association also uses the latest pose
  rather than a timestamp-synchronized pair.
- The runtime has no authority to publish a valid planner command. Its raw
  velocity remains observation data even when all shadow health checks pass.
- An explicit `rosnode kill`/Ctrl-C shutdown of the pinned
  `closed_loop_controller` can end in a `boost::lock_error` and exit code -6.
  The normal planning pipeline remained stable, and the harness still verified
  post-exit graph/diagnostic revocation, but the upstream shutdown defect must
  be fixed before active integration.
- Jetson's PCL/VTK CMake metadata may warn about absent VTK command-line or Tk
  targets. Treat those warnings as non-fatal only when the build exits zero
  and `verify` reports zero unresolved libraries for both runtime binaries.
- A successful build/preflight demonstrates reproducibility and graph
  isolation, not obstacle avoidance performance or safe active control.
