# Third-party notices

This adapter interoperates with the external
[SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) project. Stages 3A and
3B pin revision `348e8a590a50a5a6bbab8d8c6dcfd171f009be26`; its source is not
vendored in this repository. Stage 3B builds that revision only in a separate,
operator-created external overlay.

Stage 3C bundles `patches/scan_planner_authority.patch`, a modification diff
against that exact SCAN-Planner revision. The patch contains and modifies
Apache-2.0-licensed upstream source and is distributed under Apache License
2.0, not under the adapter's MIT license. Its audited SHA-256 is
`6c4dd6288e6ca68c9fd488adafd7684627c473819b14dab4c907fc5bfb4e074f`.
In the legacy overlay layout, applying it creates a modified SCAN-Planner work
tree in the separate operator-created `scan_candidate_ws`; the resulting work
tree remains subject to the upstream Apache-2.0 license and notices.

The recommended unified deployment may instead apply the same byte-identical
patch to a separate `SCAN-Planner` Git checkout under
`follow_unified_ws/src`. The source is still not copied or relicensed as part
of this repository; the unified workspace helper also adds only a non-code
`CATKIN_IGNORE` marker to exclude upstream simulator packages.

SCAN-Planner's repository-level license is Apache License 2.0. A complete copy
is bundled at `LICENSES/Apache-2.0.txt`. Consult the upstream repository for
its copyright notices and the licenses of its own dependencies before
redistribution. The upstream ROS package manifests at the pinned revision
still contain `TODO` license fields, so this notice must not be interpreted as
resolving package-level metadata.
