# Hand Up Follow + SCAN bringup

This package is the launch-only composition layer for a unified Catkin
workspace. It does not contain planning or control algorithms.

- `visual_range_scan_shadow_full.launch` starts the full visual-follow stack,
  the Stage-3B adapter, and SCAN's legacy planner/controller runtime. SCAN's
  raw `Twist` remains isolated on `/follow/scan/raw_cmd_vel`; it never reaches
  `/cmd_vel`.
- `visual_range_scan_candidate_full.launch` starts the full visual-follow
  stack, the Stage-3C authority bridge/tracker, and the patched planner-only
  runtime. It never starts SCAN's legacy controller, and the core controller
  remains fixed to `/follow/test_cmd_vel`.

Both launches are default-off. Enabling one is an explicit test action, and
the controller is still disarmed by the normal profile until the existing arm
service is called. Do not run both launches at the same time.

The supported source layout is created and checked by
`scan_unified_workspace.py`; SCAN remains a separate pinned Git checkout even
though it is compiled in the same Catkin workspace.
