#!/usr/bin/env python3
"""Prepare, build, and verify the unified Hand Up Follow + SCAN workspace.

The workspace contains two independent Git work trees under ``src``:
``Hand_Up_Follow`` and the exact pinned ``SCAN-Planner`` checkout.  The latter
receives only the audited authority patch plus a tool-owned ``CATKIN_IGNORE``
that prevents SCAN's simulator subtree from entering package discovery.

This tool never modifies the legacy ``follow_ws``, ``scan_ws``, or
``scan_candidate_ws`` workspaces and never starts ROS nodes.
"""

from __future__ import annotations

import argparse
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import scan_candidate_overlay as candidate
import scan_overlay as base


WORKSPACE_BASENAME = "follow_unified_ws"
FOLLOW_DIRECTORY = "Hand_Up_Follow"
SCAN_DIRECTORY = "SCAN-Planner"
MARKER_NAME = ".hand_up_follow_unified_workspace"
MARKER_FORMAT = "hand_up_follow_unified_workspace_v1"
FOLLOW_ORIGINS = {
    "https://github.com/hellodss/Hand_Up_Follow.git",
    "git@github.com:hellodss/Hand_Up_Follow.git",
}
SIMULATOR_IGNORE = "src/simulator/CATKIN_IGNORE"
SIMULATOR_IGNORE_CONTENT = (
    "Managed by scan_unified_workspace.py: simulator packages are excluded "
    "from the production workspace.\n"
)
FOLLOW_PACKAGES: Tuple[Tuple[str, str], ...] = (
    ("hand_up_follow", "hand_up_follow"),
    ("hand_up_follow_scan_adapter", "hand_up_follow_scan_adapter"),
    ("hand_up_follow_scan_bringup", "hand_up_follow_scan_bringup"),
    ("yolo_msgs", "yolo_ros/yolo_msgs"),
    ("yolo_ros", "yolo_ros/yolo_ros"),
    ("yolo_bringup", "yolo_ros/yolo_bringup"),
)
ALL_BUILD_PACKAGES = tuple(
    name for name, _ in FOLLOW_PACKAGES + base.PLANNER_PACKAGES)


def workspace_path(raw: str, *, must_exist: bool) -> Path:
    path = Path(raw)
    if not path.is_absolute():
        base.fail("--workspace must be an absolute path")
    if path.name != WORKSPACE_BASENAME:
        base.fail(
            "unified workspace basename must be exactly "
            f"'{WORKSPACE_BASENAME}'")
    if path.is_symlink():
        base.fail("unified workspace path must not be a symbolic link")
    resolved = path.resolve(strict=False)
    if resolved.name != WORKSPACE_BASENAME:
        base.fail("workspace resolves outside the dedicated unified path")
    if must_exist and not resolved.is_dir():
        base.fail(f"unified workspace does not exist: {resolved}")
    return resolved


def git_output(repository: Path, *args: str) -> str:
    return base.git_output(repository, *args)


def git_bytes(repository: Path, *args: str) -> bytes:
    return candidate.git_bytes(repository, *args)


def validate_follow_repository(repository: Path) -> str:
    if repository.is_symlink() or not repository.is_dir():
        base.fail(f"missing non-symlink Hand Up Follow repository: {repository}")
    if git_output(repository, "rev-parse", "--is-inside-work-tree") != "true":
        base.fail(f"not a Git work tree: {repository}")
    top = Path(git_output(
        repository, "rev-parse", "--show-toplevel")).resolve()
    if top != repository.resolve():
        base.fail("Hand Up Follow path is not its exact Git work-tree root")
    origin = git_output(repository, "remote", "get-url", "origin")
    if origin not in FOLLOW_ORIGINS:
        base.fail(f"unexpected Hand Up Follow origin: {origin}")
    if git_output(repository, "submodule", "status"):
        base.fail("unexpected submodules in Hand Up Follow repository")
    status = git_output(
        repository, "status", "--porcelain=v1", "--untracked-files=all")
    if status:
        base.fail("Hand Up Follow repository must be clean: " + status)
    revision = git_output(repository, "rev-parse", "HEAD")
    if len(revision) != 40:
        base.fail("invalid Hand Up Follow revision")
    for expected_name, relative in FOLLOW_PACKAGES:
        actual = base.package_name(repository / relative / "package.xml")
        if actual != expected_name:
            base.fail(
                f"package identity mismatch under {relative}: {actual}")
    return revision


def validate_scan_repository(repository: Path) -> None:
    if repository.is_symlink() or not repository.is_dir():
        base.fail(f"missing non-symlink SCAN repository: {repository}")
    if git_output(repository, "rev-parse", "--is-inside-work-tree") != "true":
        base.fail(f"not a Git work tree: {repository}")
    top = Path(git_output(
        repository, "rev-parse", "--show-toplevel")).resolve()
    if top != repository.resolve():
        base.fail("SCAN path is not its exact Git work-tree root")
    if git_output(repository, "rev-parse", "HEAD") != base.EXPECTED_COMMIT:
        base.fail("SCAN base revision differs from the audited commit")
    if git_output(repository, "remote", "get-url", "origin") != (
            base.EXPECTED_REPOSITORY):
        base.fail("SCAN origin differs from the audited repository")
    if git_output(repository, "submodule", "status"):
        base.fail("unexpected SCAN submodules")

    status = git_bytes(
        repository, "status", "--porcelain=v1", "--untracked-files=all"
    ).decode("utf-8", errors="strict").splitlines()
    expected = [
        f" M {name}" for name in candidate.EXPECTED_CHANGED_FILES]
    expected.append(f"?? {SIMULATOR_IGNORE}")
    if sorted(status) != sorted(expected):
        base.fail(
            "unified SCAN source differs outside the audited state: "
            + (", ".join(status) if status else "clean tree"))
    actual_diff = git_bytes(
        repository, "diff", "--binary", "--no-ext-diff",
        "--src-prefix=a/", "--dst-prefix=b/")
    if actual_diff != candidate.patch_path().read_bytes():
        base.fail("unified SCAN tracked diff is not the audited patch")
    ignore = repository / SIMULATOR_IGNORE
    if ignore.is_symlink() or not ignore.is_file():
        base.fail("missing non-symlink simulator CATKIN_IGNORE")
    if ignore.read_text(encoding="utf-8") != SIMULATOR_IGNORE_CONTENT:
        base.fail("simulator CATKIN_IGNORE content differs from the contract")

    for expected_name, relative in base.PLANNER_PACKAGES:
        actual = base.package_name(repository / relative / "package.xml")
        if actual != expected_name:
            base.fail(
                f"SCAN package identity mismatch under {relative}: {actual}")
    if ((repository / "LICENSE").read_bytes()
            != (base.adapter_root() / "LICENSES" / "Apache-2.0.txt").read_bytes()):
        base.fail("pinned SCAN LICENSE differs from the bundled copy")


def marker_text(follow_revision: str) -> str:
    return (
        f"format={MARKER_FORMAT}\n"
        f"follow_revision={follow_revision}\n"
        f"scan_repository={base.EXPECTED_REPOSITORY}\n"
        f"scan_commit={base.EXPECTED_COMMIT}\n"
        f"scan_patch_sha256={candidate.EXPECTED_PATCH_SHA256}\n"
    )


def write_marker(workspace: Path, follow_revision: str) -> None:
    descriptor, temporary = tempfile.mkstemp(
        prefix=f".{MARKER_NAME}.", dir=str(workspace), text=True)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(marker_text(follow_revision))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, workspace / MARKER_NAME)
    except Exception:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def check_owned_marker(workspace: Path) -> None:
    """Allow ``build`` to refresh the follow revision, but nothing else."""
    marker = workspace / MARKER_NAME
    try:
        lines = marker.read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        base.fail(f"unified ownership marker is missing: {exc}")
    values = {}
    for line in lines:
        if "=" not in line:
            base.fail("unified ownership marker is malformed")
        key, value = line.split("=", 1)
        values[key] = value
    required = {
        "format": MARKER_FORMAT,
        "scan_repository": base.EXPECTED_REPOSITORY,
        "scan_commit": base.EXPECTED_COMMIT,
        "scan_patch_sha256": candidate.EXPECTED_PATCH_SHA256,
    }
    if any(values.get(key) != value for key, value in required.items()):
        base.fail("unified ownership marker has an unexpected source contract")
    revision = values.get("follow_revision", "")
    if len(revision) != 40 or any(
            character not in "0123456789abcdef" for character in revision):
        base.fail("unified ownership marker has an invalid follow revision")


def validate_output_layout(workspace: Path, *, require_binary: bool) -> Path:
    for name in ("build", "devel"):
        path = workspace / name
        if path.is_symlink():
            base.fail(f"unified {name} path must not be a symbolic link")
        if path.exists() and not path.is_dir():
            base.fail(f"unified {name} path must be a directory")
    binary = workspace / "devel/lib/scan_planner/scan_planner_node"
    if binary.is_symlink():
        base.fail("unified planner binary must not be a symbolic link")
    if require_binary and (
            not binary.is_file() or not os.access(binary, os.X_OK)):
        base.fail("unified build lacks executable scan_planner_node")
    return binary


def validate_source(workspace: Path, *, require_marker: bool = True):
    source = workspace / "src"
    if source.is_symlink() or not source.is_dir():
        base.fail(f"missing unified source directory: {source}")
    allowed = {FOLLOW_DIRECTORY, SCAN_DIRECTORY, "CMakeLists.txt"}
    unexpected = sorted(
        item.name for item in source.iterdir() if item.name not in allowed)
    if unexpected:
        base.fail("unexpected unified src entries: " + ", ".join(unexpected))
    toplevel = source / "CMakeLists.txt"
    if toplevel.exists() or toplevel.is_symlink():
        expected = Path("/opt/ros/noetic/share/catkin/cmake/toplevel.cmake")
        if not toplevel.is_symlink() or toplevel.resolve() != expected:
            base.fail(f"unexpected catkin toplevel entry: {toplevel}")
    follow = source / FOLLOW_DIRECTORY
    scan = source / SCAN_DIRECTORY
    revision = validate_follow_repository(follow)
    validate_scan_repository(scan)
    if require_marker:
        marker = workspace / MARKER_NAME
        try:
            actual = marker.read_text(encoding="utf-8")
        except OSError as exc:
            base.fail(f"unified ownership marker is missing: {exc}")
        if actual != marker_text(revision):
            base.fail("unified ownership marker is stale")
    base.info(
        f"unified source verified: follow {revision[:12]}, "
        f"SCAN {base.EXPECTED_COMMIT[:12]} + audited patch")
    return follow, scan, revision


def prepare(workspace: Path, mirror: Optional[Path]) -> None:
    base.host_check(for_build=True, workspace_parent=workspace.parent)
    if not workspace.is_dir():
        base.fail("create the unified workspace and clone Hand_Up_Follow first")
    source = workspace / "src"
    if source.is_symlink() or not source.is_dir():
        base.fail(f"missing unified source directory: {source}")
    allowed = {FOLLOW_DIRECTORY, "CMakeLists.txt"}
    unexpected = sorted(
        item.name for item in source.iterdir() if item.name not in allowed)
    if unexpected:
        if unexpected == [SCAN_DIRECTORY] and (workspace / MARKER_NAME).is_file():
            validate_source(workspace)
            base.info("unified workspace already prepared; no files changed")
            return
        base.fail("refusing unexpected pre-import src entries: " + ", ".join(unexpected))
    follow = source / FOLLOW_DIRECTORY
    revision = validate_follow_repository(follow)
    patch = candidate.patch_path()
    clone_source = base.EXPECTED_REPOSITORY
    clone_options = ["git", "clone", "--no-checkout"]
    if mirror is not None:
        if not mirror.is_absolute():
            base.fail("--mirror must be absolute")
        mirror = mirror.resolve(strict=True)
        base.validate_git_repository(mirror, require_origin=False)
        clone_source = str(mirror)
        clone_options.append("--no-hardlinks")
    temporary_root = Path(tempfile.mkdtemp(
        prefix=".scan_unified_import_", dir=str(source)))
    temporary_scan = temporary_root / SCAN_DIRECTORY
    final_scan = source / SCAN_DIRECTORY
    try:
        base.run((*clone_options, clone_source, str(temporary_scan)), capture=False)
        base.run(("git", "-C", str(temporary_scan), "checkout", "--detach",
                  base.EXPECTED_COMMIT), capture=False)
        base.run(("git", "-C", str(temporary_scan), "remote", "set-url",
                  "origin", base.EXPECTED_REPOSITORY), capture=False)
        base.run(("git", "-C", str(temporary_scan), "apply", "--check",
                  str(patch)))
        base.run(("git", "-C", str(temporary_scan), "apply", str(patch)))
        ignore = temporary_scan / SIMULATOR_IGNORE
        ignore.write_text(SIMULATOR_IGNORE_CONTENT, encoding="utf-8")
        validate_scan_repository(temporary_scan)
        temporary_scan.rename(final_scan)
        temporary_root.rmdir()
        write_marker(workspace, revision)
    except Exception:
        print(
            f"[FAIL] unified SCAN import retained for inspection: {temporary_root}",
            file=sys.stderr)
        raise
    validate_source(workspace)
    base.info("prepared unified source without modifying legacy workspaces")


def unified_environment(workspace: Path) -> Dict[str, str]:
    setup = workspace / "devel/setup.bash"
    return base.ros_environment((
        Path("/opt/ros/noetic/setup.bash"), setup))


def build(workspace: Path) -> None:
    base.host_check(for_build=True, workspace_parent=workspace.parent)
    check_owned_marker(workspace)
    _, _, follow_revision = validate_source(
        workspace, require_marker=False)
    binary = validate_output_layout(workspace, require_binary=False)
    packages = ";".join(ALL_BUILD_PACKAGES)
    whitelist = shlex.quote("-DCATKIN_WHITELIST_PACKAGES=" + packages)
    prefix = ". /opt/ros/noetic/setup.bash && "
    commands = (
        prefix + "exec catkin_make clean " + whitelist + " -j2 -l2",
        prefix + "exec catkin_make " + whitelist + " -j2 -l2",
    )
    attestation = workspace / candidate.BUILD_ATTESTATION_NAME
    try:
        attestation.unlink()
    except FileNotFoundError:
        pass
    for index, command in enumerate(commands):
        base.info("cleaning unified targets" if index == 0
                  else "building unified workspace with -j2 -l2")
        try:
            subprocess.run(
                ("/bin/bash", "--noprofile", "--norc", "-c", command),
                cwd=str(workspace), check=True)
        except subprocess.CalledProcessError as exc:
            base.fail(f"unified catkin_make failed with status {exc.returncode}")
        if index == 0 and binary.exists():
            base.fail("unified clean target left the old planner binary")
    binary = validate_output_layout(workspace, require_binary=True)
    environment = unified_environment(workspace)
    message_md5 = candidate.authority_message_md5(environment)
    missing = [marker.decode("ascii", errors="replace")
               for marker in candidate.EXPECTED_BINARY_MARKERS
               if not candidate.binary_has_marker(binary, marker)]
    if missing:
        base.fail("unified planner lacks authority markers: " + ", ".join(missing))
    for message_type, digest in message_md5.items():
        if not candidate.binary_has_marker(binary, digest.encode("ascii")):
            base.fail(
                f"unified planner lacks current message MD5: {message_type}")
    write_marker(workspace, follow_revision)
    candidate.write_build_attestation(workspace, binary, message_md5)
    verify(workspace)


def verify(workspace: Path) -> None:
    follow, scan, _ = validate_source(workspace)
    binary = validate_output_layout(workspace, require_binary=True)
    setup = workspace / "devel/setup.bash"
    if not setup.is_file():
        base.fail("unified devel setup is missing")
    environment = unified_environment(workspace)
    message_md5 = candidate.authority_message_md5(environment)
    candidate.check_build_attestation(
        workspace, binary, message_md5)
    unresolved = [line.strip() for line in base.run(
        ("ldd", str(binary)), env=environment).stdout.splitlines()
                  if "not found" in line]
    if unresolved:
        base.fail("unresolved planner libraries: " + "; ".join(unresolved))
    rospack = shutil.which("rospack", path=environment.get("PATH"))
    if rospack is None:
        base.fail("rospack missing from unified environment")
    expected = {
        name: (follow / relative).resolve()
        for name, relative in FOLLOW_PACKAGES}
    expected.update({
        name: (scan / relative).resolve()
        for name, relative in base.PLANNER_PACKAGES})
    for name, path in expected.items():
        found = Path(base.run(
            (rospack, "find", name), env=environment).stdout.strip()).resolve()
        if found != path:
            base.fail(f"rospack resolves {name} to {found}, expected {path}")
    for message_type, digest in base.EXPECTED_MESSAGE_MD5.items():
        actual = base.run(
            ("rosmsg", "md5", message_type), env=environment).stdout.strip()
        if actual != digest:
            base.fail(f"wire MD5 mismatch for {message_type}: {actual}")
    base.info("unified build, ABI, linkage, and package identities verified")


def static_check() -> None:
    root = base.adapter_root().parent
    bringup = root / "hand_up_follow_scan_bringup"
    manifest = ET.parse(str(bringup / "package.xml")).getroot()
    dependencies = {
        (item.text or "").strip() for item in manifest
        if item.tag.endswith("depend")}
    required = {"hand_up_follow", "hand_up_follow_scan_adapter", "scan_planner"}
    if not required.issubset(dependencies):
        base.fail("unified bringup package misses runtime dependencies")
    for name in (
            "visual_range_scan_shadow_full.launch",
            "visual_range_scan_candidate_full.launch"):
        launch = ET.parse(str(bringup / "launch" / name)).getroot()
        arguments = {item.get("name"): item.get("default")
                     for item in launch.findall("arg")}
        if arguments.get("enabled") != "false":
            base.fail(f"{name} must be default-off")
        groups = launch.findall("group")
        if len(groups) != 1 or groups[0].get("if") != "$(arg enabled)":
            base.fail(f"{name} must put all nodes behind the enable gate")
    candidate.static_runtime_check()
    base.static_runtime_safety_check()
    base.info("unified bringup and legacy/candidate isolation contracts passed")


def runtime_check(workspace: Path) -> None:
    verify(workspace)
    static_check()
    environment = unified_environment(workspace)
    roslaunch = shutil.which("roslaunch", path=environment.get("PATH"))
    if roslaunch is None:
        base.fail("roslaunch missing from unified environment")
    cases = {
        "visual_range_scan_shadow_full.launch": {
            "/scan_planner_node", "/closed_loop_controller",
            "/scan_goal_bridge_node", "/scan_trajectory_observer_node"},
        "visual_range_scan_candidate_full.launch": {
            "/scan_planner_node", "/scan_authority_bridge_node",
            "/scan_trajectory_tracker_node", "/follow_controller_node"},
    }
    for launch_name, required in cases.items():
        default_nodes = base.run(
            (roslaunch, "--nodes", "hand_up_follow_scan_bringup", launch_name),
            env=environment).stdout.strip()
        if default_nodes:
            base.fail(f"default-off {launch_name} expands nodes")
        nodes = {line.strip() for line in base.run(
            (roslaunch, "--nodes", "hand_up_follow_scan_bringup", launch_name,
             "enabled:=true"), env=environment).stdout.splitlines()
                 if line.strip().startswith("/")}
        missing = sorted(required - nodes)
        if missing:
            base.fail(f"{launch_name} misses nodes: {', '.join(missing)}")
        if "candidate" in launch_name and "/closed_loop_controller" in nodes:
            base.fail("candidate full launch starts legacy SCAN controller")
    base.info("unified launch expansions verified; no nodes started")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Manage the dedicated unified Hand Up Follow + SCAN workspace")
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("static-check")
    prepare_parser = actions.add_parser("prepare-scan")
    prepare_parser.add_argument("--workspace", required=True)
    prepare_parser.add_argument("--mirror")
    for action in ("source-check", "build", "verify", "runtime-check"):
        command = actions.add_parser(action)
        command.add_argument("--workspace", required=True)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.action == "static-check":
            candidate.patch_path()
            static_check()
        else:
            workspace = workspace_path(
                args.workspace, must_exist=args.action != "prepare-scan")
            if args.action == "prepare-scan":
                prepare(workspace, Path(args.mirror) if args.mirror else None)
            elif args.action == "source-check":
                validate_source(workspace)
            elif args.action == "build":
                build(workspace)
            elif args.action == "verify":
                verify(workspace)
            elif args.action == "runtime-check":
                runtime_check(workspace)
        return 0
    except base.CheckError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
