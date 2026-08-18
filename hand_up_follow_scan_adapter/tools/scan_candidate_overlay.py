#!/usr/bin/env python3
"""Prepare and verify the audited, token-bound SCAN candidate overlay.

The Phase-3B ``scan_ws`` remains an exact clean upstream checkout.  This tool
owns a separate ``scan_candidate_ws`` and accepts exactly one deterministic
patch over the audited upstream commit.  It never updates an existing source,
installs packages, starts ROS nodes, or writes outside the named workspace.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional, Sequence

import scan_overlay as base


WORKSPACE_BASENAME = "scan_candidate_ws"
REPOSITORY_DIRECTORY = "SCAN-Planner"
MARKER_NAME = ".hand_up_follow_scan_candidate_overlay"
MARKER_FORMAT = "hand_up_follow_scan_candidate_overlay_v1"
BUILD_ATTESTATION_NAME = ".hand_up_follow_scan_candidate_build"
BUILD_ATTESTATION_FORMAT = "hand_up_follow_scan_candidate_build_v2"
EXPECTED_PATCH_SHA256 = "6c4dd6288e6ca68c9fd488adafd7684627c473819b14dab4c907fc5bfb4e074f"
EXPECTED_BINARY_MARKERS = (
    b"HAND_UP_FOLLOW_SCAN_AUTHORITY_ABI_V1_STEADY_LEASE",
    b"apply_requires_cancel_ack",
    b"adapter_epoch_requires_cancel_all",
)
AUTHORITY_MESSAGE_TYPES = (
    "hand_up_follow_scan_adapter/ScanGoal",
    "hand_up_follow_scan_adapter/ScanTrajectory",
    "hand_up_follow_scan_adapter/ScanPlannerStatus",
)
MD5_PATTERN = re.compile(r"^[0-9a-f]{32}$")
EXPECTED_CHANGED_FILES = (
    "src/planner/plan_env/include/plan_env/grid_map.h",
    "src/planner/plan_env/src/grid_map.cpp",
    "src/planner/plan_manage/CMakeLists.txt",
    "src/planner/plan_manage/include/plan_manage/scan_replan_fsm.h",
    "src/planner/plan_manage/package.xml",
    "src/planner/plan_manage/src/scan_replan_fsm.cpp",
)


def patch_path() -> Path:
    path = base.adapter_root() / "patches" / "scan_planner_authority.patch"
    if not path.is_file():
        base.fail(f"missing audited authority patch: {path}")
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != EXPECTED_PATCH_SHA256:
        base.fail(
            "authority patch digest mismatch: "
            f"expected {EXPECTED_PATCH_SHA256}, got {digest}"
        )
    return path


def workspace_path(raw: str, *, must_exist: bool) -> Path:
    candidate = Path(raw)
    if not candidate.is_absolute():
        base.fail("--workspace must be an absolute path")
    if candidate.name != WORKSPACE_BASENAME:
        base.fail(
            f"dedicated candidate workspace basename must be '{WORKSPACE_BASENAME}'"
        )
    if candidate.is_symlink():
        base.fail("candidate workspace path must not be a symbolic link")
    resolved = candidate.resolve(strict=False)
    if resolved.name != WORKSPACE_BASENAME:
        base.fail("workspace resolves outside the dedicated candidate path")
    if must_exist and not resolved.is_dir():
        base.fail(f"candidate workspace does not exist: {resolved}")
    return resolved


def _path_within(path: Path, root: Path) -> bool:
    try:
        path.resolve(strict=False).relative_to(root.resolve())
        return True
    except ValueError:
        return False


def validate_output_layout(workspace: Path, *, require_binary: bool) -> Path:
    """Reject output indirection that could escape the dedicated workspace."""
    outputs = []
    for name in ("build", "devel"):
        output = workspace / name
        if output.is_symlink():
            base.fail(f"candidate {name} path must not be a symbolic link")
        if output.exists() and not output.is_dir():
            base.fail(f"candidate {name} path must be a directory")
        outputs.append(output)

    binary = workspace / "devel" / "lib" / "scan_planner" / "scan_planner_node"
    if binary.is_symlink():
        base.fail("candidate planner binary must not be a symbolic link")
    for output in outputs:
        if output.exists():
            for entry in output.rglob("*"):
                if entry.is_symlink() and not _path_within(entry, workspace):
                    base.fail(
                        f"candidate output link escapes workspace: {entry}")
    if (binary.exists() and not _path_within(binary, workspace)):
        base.fail("candidate planner binary resolves outside workspace")
    if require_binary and (
            not binary.is_file() or not os.access(binary, os.X_OK)):
        base.fail("candidate build did not produce an executable planner binary")
    return binary


def marker_text() -> str:
    _, _, manifest_digest = base.manifest_values()
    return (
        f"format={MARKER_FORMAT}\n"
        f"repository={base.EXPECTED_REPOSITORY}\n"
        f"base_commit={base.EXPECTED_COMMIT}\n"
        f"manifest_sha256={manifest_digest}\n"
        f"patch_sha256={EXPECTED_PATCH_SHA256}\n"
    )


def write_marker(workspace: Path) -> None:
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{MARKER_NAME}.", dir=str(workspace), text=True
    )
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(marker_text())
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_name, workspace / MARKER_NAME)
    except Exception:
        try:
            os.unlink(temporary_name)
        except OSError:
            pass
        raise


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def binary_has_marker(path: Path, marker: bytes) -> bool:
    overlap = max(0, len(marker) - 1)
    tail = b""
    with path.open("rb") as stream:
        while True:
            chunk = stream.read(1024 * 1024)
            if not chunk:
                return marker in tail
            block = tail + chunk
            if marker in block:
                return True
            tail = block[-overlap:] if overlap else b""


def authority_message_md5(environment) -> dict[str, str]:
    rosmsg = shutil.which("rosmsg", path=environment.get("PATH"))
    if rosmsg is None:
        base.fail("rosmsg missing from candidate overlay chain")
    result = {}
    for message_type in AUTHORITY_MESSAGE_TYPES:
        digest = base.run(
            (rosmsg, "md5", message_type), env=environment
        ).stdout.strip()
        if not MD5_PATTERN.fullmatch(digest):
            base.fail(
                f"invalid generated message MD5 for {message_type}: {digest!r}")
        result[message_type] = digest
    return result


def build_attestation_text(binary: Path, message_md5: dict[str, str]) -> str:
    if set(message_md5) != set(AUTHORITY_MESSAGE_TYPES):
        base.fail("candidate message-MD5 attestation set is incomplete")
    for message_type, digest in message_md5.items():
        if not MD5_PATTERN.fullmatch(digest):
            base.fail(
                f"invalid attested message MD5 for {message_type}: {digest!r}")
    message_lines = "".join(
        f"message_md5[{message_type}]={message_md5[message_type]}\n"
        for message_type in AUTHORITY_MESSAGE_TYPES
    )
    return (
        f"format={BUILD_ATTESTATION_FORMAT}\n"
        f"base_commit={base.EXPECTED_COMMIT}\n"
        f"patch_sha256={EXPECTED_PATCH_SHA256}\n"
        f"binary_sha256={sha256_file(binary)}\n"
        + message_lines
    )


def write_build_attestation(
        workspace: Path, binary: Path, message_md5: dict[str, str]) -> None:
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{BUILD_ATTESTATION_NAME}.", dir=str(workspace), text=True
    )
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(build_attestation_text(binary, message_md5))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_name, workspace / BUILD_ATTESTATION_NAME)
    except Exception:
        try:
            os.unlink(temporary_name)
        except OSError:
            pass
        raise


def check_build_attestation(
        workspace: Path, binary: Path, message_md5: dict[str, str]) -> None:
    attestation = workspace / BUILD_ATTESTATION_NAME
    try:
        actual = attestation.read_text(encoding="utf-8")
    except OSError as exc:
        base.fail(f"candidate build attestation is missing: {exc}")
    expected = build_attestation_text(binary, message_md5)
    if actual != expected:
        base.fail("candidate build attestation or planner binary hash is stale")
    missing = [
        marker.decode("ascii", errors="replace")
        for marker in EXPECTED_BINARY_MARKERS
        if not binary_has_marker(binary, marker)
    ]
    if missing:
        base.fail(
            "planner binary lacks audited authority-patch markers: "
            + ", ".join(missing)
        )
    stale_message_abi = [
        message_type for message_type, digest in message_md5.items()
        if not binary_has_marker(binary, digest.encode("ascii"))
    ]
    if stale_message_abi:
        base.fail(
            "planner binary lacks current authority-message MD5: "
            + ", ".join(stale_message_abi)
        )


def check_marker(workspace: Path) -> None:
    marker = workspace / MARKER_NAME
    try:
        actual = marker.read_text(encoding="utf-8")
    except OSError as exc:
        base.fail(f"workspace is not owned by this candidate tool: {exc}")
    if actual != marker_text():
        base.fail(f"candidate ownership marker is stale or invalid: {marker}")


def git_bytes(repository: Path, *args: str) -> bytes:
    try:
        return subprocess.run(
            ("git", "-C", str(repository), *args), check=True,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        ).stdout
    except subprocess.CalledProcessError as exc:
        detail = exc.stderr.decode(errors="replace").strip()
        base.fail(f"git {' '.join(args)} failed: {detail}")
    raise AssertionError("unreachable")


def validate_patched_repository(repository: Path) -> None:
    if repository.is_symlink() or not repository.is_dir():
        base.fail(f"missing non-symlink candidate repository: {repository}")
    if base.git_output(repository, "rev-parse", "--is-inside-work-tree") != "true":
        base.fail(f"not a git work tree: {repository}")
    toplevel = Path(base.git_output(
        repository, "rev-parse", "--show-toplevel")).resolve()
    if toplevel != repository.resolve():
        base.fail("candidate repository path is not its exact git work-tree root")
    if base.git_output(repository, "rev-parse", "HEAD") != base.EXPECTED_COMMIT:
        base.fail("candidate overlay base revision differs from the audited commit")
    if base.git_output(repository, "remote", "get-url", "origin") != base.EXPECTED_REPOSITORY:
        base.fail("candidate overlay origin differs from the audited repository")
    if base.git_output(repository, "submodule", "status"):
        base.fail("unexpected SCAN submodules in candidate overlay")

    # Porcelain's leading status column is significant (" M" differs from
    # "M ").  ``git_output`` strips the complete stream and therefore removes
    # the first line's leading space, which made an otherwise exact patched
    # checkout fail validation.  Read the raw bytes here and preserve both
    # status columns for every entry.
    status_lines = git_bytes(
        repository, "status", "--porcelain=v1", "--untracked-files=all"
    ).decode("utf-8", errors="strict").splitlines()
    expected_status = [f" M {name}" for name in EXPECTED_CHANGED_FILES]
    if sorted(status_lines) != sorted(expected_status):
        base.fail(
            "candidate source differs outside the audited patch: "
            + (", ".join(status_lines) if status_lines else "clean tree")
        )
    actual_diff = git_bytes(
        repository, "diff", "--binary", "--no-ext-diff",
        "--src-prefix=a/", "--dst-prefix=b/"
    )
    expected_diff = patch_path().read_bytes()
    if actual_diff != expected_diff:
        base.fail("candidate source diff is not byte-identical to the audited patch")


def validate_source(workspace: Path, *, require_marker: bool = True) -> Path:
    if require_marker:
        check_marker(workspace)
    source_root = workspace / "src"
    if not source_root.is_dir() or source_root.is_symlink():
        base.fail(f"missing candidate source directory: {source_root}")
    allowed = {REPOSITORY_DIRECTORY, "CMakeLists.txt"}
    unexpected = sorted(
        entry.name for entry in source_root.iterdir() if entry.name not in allowed
    )
    if unexpected:
        base.fail("unexpected candidate src entries: " + ", ".join(unexpected))
    toplevel = source_root / "CMakeLists.txt"
    if toplevel.exists() or toplevel.is_symlink():
        expected = Path("/opt/ros/noetic/share/catkin/cmake/toplevel.cmake")
        if not toplevel.is_symlink() or toplevel.resolve() != expected:
            base.fail(f"unexpected catkin toplevel entry: {toplevel}")
    repository = source_root / REPOSITORY_DIRECTORY
    validate_patched_repository(repository)
    for expected_name, relative in base.PLANNER_PACKAGES:
        actual_name = base.package_name(repository / relative / "package.xml")
        if actual_name != expected_name:
            base.fail(f"package identity mismatch under {relative}: {actual_name}")
    if ((repository / "LICENSE").read_bytes()
            != (base.adapter_root() / "LICENSES" / "Apache-2.0.txt").read_bytes()):
        base.fail("pinned upstream LICENSE differs from the bundled copy")
    base.info("candidate source pin and exact authority patch verified")
    return repository


def prepare(workspace: Path, mirror: Optional[Path]) -> None:
    base.host_check(for_build=True, workspace_parent=workspace.parent)
    patch = patch_path()
    if workspace.exists():
        if not workspace.is_dir():
            base.fail(f"workspace path is not a directory: {workspace}")
        if (workspace / MARKER_NAME).exists():
            validate_source(workspace)
            base.info("candidate workspace already prepared; no files changed")
            return
        if any(workspace.iterdir()):
            base.fail("refusing to overwrite a non-empty unmarked workspace")
    else:
        workspace.mkdir(mode=0o755)
    source_root = workspace / "src"
    source_root.mkdir(mode=0o755)
    if any(source_root.iterdir()):
        base.fail("refusing to import into a non-empty candidate src")

    source = base.EXPECTED_REPOSITORY
    clone_args = ["git", "clone", "--no-checkout"]
    if mirror is not None:
        if not mirror.is_absolute():
            base.fail("--mirror must be absolute")
        mirror = mirror.resolve(strict=True)
        base.validate_git_repository(mirror, require_origin=False)
        source = str(mirror)
        clone_args.append("--no-hardlinks")

    temporary_root = Path(tempfile.mkdtemp(
        prefix=".scan_candidate_import_", dir=str(source_root)))
    temporary_repository = temporary_root / REPOSITORY_DIRECTORY
    final_repository = source_root / REPOSITORY_DIRECTORY
    try:
        base.run((*clone_args, source, str(temporary_repository)), capture=False)
        base.run(("git", "-C", str(temporary_repository), "checkout", "--detach",
                  base.EXPECTED_COMMIT), capture=False)
        base.run(("git", "-C", str(temporary_repository), "remote", "set-url",
                  "origin", base.EXPECTED_REPOSITORY), capture=False)
        base.validate_git_repository(temporary_repository)
        base.run(("git", "-C", str(temporary_repository), "apply", "--check",
                  str(patch)))
        base.run(("git", "-C", str(temporary_repository), "apply", str(patch)))
        validate_patched_repository(temporary_repository)
        temporary_repository.rename(final_repository)
        temporary_root.rmdir()
        write_marker(workspace)
    except Exception:
        print(
            f"[FAIL] candidate import retained for inspection: {temporary_root}",
            file=sys.stderr,
        )
        raise
    validate_source(workspace)
    base.info("prepared independent token-bound candidate overlay")


def require_adapter(environment) -> None:
    rospack = shutil.which("rospack", path=environment.get("PATH"))
    if rospack is None:
        base.fail("rospack missing from follow overlay")
    expected = base.adapter_root().resolve()
    found = Path(base.run(
        (rospack, "find", "hand_up_follow_scan_adapter"), env=environment
    ).stdout.strip()).resolve()
    if found != expected:
        base.fail(f"adapter resolves to {found}, expected {expected}")


def build(workspace: Path, follow_setup: Path) -> None:
    base.host_check(for_build=True, workspace_parent=workspace.parent)
    validate_source(workspace)
    binary = validate_output_layout(workspace, require_binary=False)
    if not follow_setup.is_absolute() or not follow_setup.is_file():
        base.fail(f"missing absolute follow setup: {follow_setup}")
    environment = base.ros_environment((Path("/opt/ros/noetic/setup.bash"), follow_setup))
    require_adapter(environment)
    packages = ";".join(name for name, _ in base.PLANNER_PACKAGES)
    prefix = (
        f". {shlex.quote('/opt/ros/noetic/setup.bash')} && "
        f". {shlex.quote(str(follow_setup))} && "
    )
    whitelist = shlex.quote('-DCATKIN_WHITELIST_PACKAGES=' + packages)
    clean_command = prefix + (
        "exec catkin_make clean " + whitelist + " -j2 -l2")
    command = prefix + (
        "exec catkin_make " + whitelist + " -j2 -l2"
    )
    attestation = workspace / BUILD_ATTESTATION_NAME
    try:
        attestation.unlink()
    except FileNotFoundError:
        pass
    base.info("cleaning the tool-owned candidate targets before rebuild")
    try:
        subprocess.run(
            ("/bin/bash", "--noprofile", "--norc", "-c", clean_command),
            cwd=str(workspace), check=True,
        )
        validate_output_layout(workspace, require_binary=False)
        if binary.exists():
            base.fail("candidate clean target left the old planner binary in place")
        base.info("building patched five-package candidate overlay with -j2 -l2")
        subprocess.run(
            ("/bin/bash", "--noprofile", "--norc", "-c", command),
            cwd=str(workspace), check=True,
        )
    except subprocess.CalledProcessError as exc:
        base.fail(f"candidate catkin_make failed with status {exc.returncode}")
    validate_source(workspace)
    binary = validate_output_layout(workspace, require_binary=True)
    current_message_md5 = authority_message_md5(environment)
    missing = [
        marker.decode("ascii", errors="replace")
        for marker in EXPECTED_BINARY_MARKERS
        if not binary_has_marker(binary, marker)
    ]
    if missing:
        base.fail(
            "refusing to attest a planner binary without authority markers: "
            + ", ".join(missing)
        )
    stale_message_abi = [
        message_type for message_type, digest in current_message_md5.items()
        if not binary_has_marker(binary, digest.encode("ascii"))
    ]
    if stale_message_abi:
        base.fail(
            "refusing to attest a planner binary without current message MD5: "
            + ", ".join(stale_message_abi)
        )
    write_build_attestation(
        workspace, binary, current_message_md5)
    verify(workspace, follow_setup)


def verify(workspace: Path, follow_setup: Path) -> None:
    repository = validate_source(workspace)
    scan_setup = workspace / "devel" / "setup.bash"
    binary = validate_output_layout(workspace, require_binary=True)
    if not scan_setup.is_file():
        base.fail("candidate overlay build artifacts are incomplete")
    environment = base.ros_environment(
        (Path("/opt/ros/noetic/setup.bash"), follow_setup, scan_setup))
    current_message_md5 = authority_message_md5(environment)
    check_build_attestation(workspace, binary, current_message_md5)
    require_adapter(environment)
    unresolved = [
        line.strip() for line in base.run(("ldd", str(binary)), env=environment).stdout.splitlines()
        if "not found" in line
    ]
    if unresolved:
        base.fail("candidate planner has unresolved libraries: " + "; ".join(unresolved))
    rospack = shutil.which("rospack", path=environment.get("PATH"))
    assert rospack is not None
    for name, relative in base.PLANNER_PACKAGES:
        found = Path(base.run((rospack, "find", name), env=environment).stdout.strip()).resolve()
        expected = (repository / relative).resolve()
        if found != expected:
            base.fail(f"rospack resolves {name} to {found}, expected {expected}")
    base.info("patched planner binary, messages, linkage, and rospack identity verified")


def static_runtime_check() -> None:
    launch = base.adapter_root() / "launch" / "scan_candidate_runtime.launch"
    try:
        root = ET.parse(launch).getroot()
    except (OSError, ET.ParseError) as exc:
        base.fail(f"cannot parse candidate runtime launch: {exc}")
    if root.tag != "launch" or root.findall(".//include"):
        base.fail("candidate runtime must be a standalone launch")
    nodes = root.findall(".//node")
    if len(nodes) != 1 or (
            nodes[0].get("pkg"), nodes[0].get("type"), nodes[0].get("name")) != (
                "scan_planner", "scan_planner_node", "scan_planner_node"):
        base.fail("candidate runtime must start exactly the patched planner node")
    forbidden = {"/cmd_vel", "/follow/test_cmd_vel", "/follow/command"}
    for remap in root.findall(".//remap"):
        if remap.get("to") in forbidden:
            base.fail(f"candidate runtime targets forbidden authority {remap.get('to')}")
    planner = nodes[0]
    parameters = {item.get("name"): item for item in planner.findall("param")}
    required_parameters = {
        "fsm/navi_mode": "1",
        "fsm/authority_mode": "true",
        "grid_map/frame_id": "odom",
        "grid_map/sliding_map_frame_id": "follow_scan_sliding_map",
    }
    for name, value in required_parameters.items():
        if name not in parameters or parameters[name].get("value") != value:
            base.fail(f"candidate runtime parameter {name} must be literal {value}")
    remaps = {item.get("from"): item.get("to") for item in planner.findall("remap")}
    required_remaps = {
        "/follow/scan/authority_goal",
        "/follow/scan/planning/bound_trajectory",
        "/follow/scan/planning/authority_status",
        "/planning/bspline",
        "/planning/go2_execution_frozen",
        "/grid_map/body_pose",
        "/grid_map/sensor_pose",
        "/grid_map/cloud",
        "/grid_map/depth",
    }
    missing = sorted(required_remaps - set(remaps))
    if missing:
        base.fail("candidate runtime misses isolated remaps: " + ", ".join(missing))
    if remaps.get("/planning/bspline") != (
            "/follow/scan/candidate/native_bspline_diagnostic"):
        base.fail("native B-spline diagnostic topic must be literal and isolated")
    if any(node.get("type") == "closed_loop_controller" for node in nodes):
        base.fail("legacy closed_loop_controller is forbidden in candidate runtime")
    base.info("candidate planner-only runtime safety contract passed")


def runtime_check(workspace: Path, follow_setup: Path) -> None:
    verify(workspace, follow_setup)
    static_runtime_check()
    scan_setup = workspace / "devel" / "setup.bash"
    environment = base.ros_environment(
        (Path("/opt/ros/noetic/setup.bash"), follow_setup, scan_setup))
    roslaunch = shutil.which("roslaunch", path=environment.get("PATH"))
    if roslaunch is None:
        base.fail("roslaunch missing after sourcing candidate overlay chain")
    nodes = {
        line.strip() for line in base.run(
            (roslaunch, "--nodes", "hand_up_follow_scan_adapter",
             "scan_candidate_runtime.launch"), env=environment
        ).stdout.splitlines() if line.strip().startswith("/")
    }
    if nodes != {"/scan_planner_node"}:
        base.fail(f"candidate runtime expands unexpected nodes: {sorted(nodes)}")
    base.info("candidate overlay chain and launch expansion verified; no nodes started")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Fail-fast tooling for the token-bound SCAN candidate overlay")
    subparsers = parser.add_subparsers(dest="action", required=True)
    subparsers.add_parser("host-check", help="read-only Noetic dependency check")
    subparsers.add_parser("patch-check", help="read-only bundled patch digest check")
    subparsers.add_parser(
        "static-runtime-check", help="read-only planner-only launch audit")
    prepare_parser = subparsers.add_parser(
        "prepare", help="clone the exact pin and apply only the audited patch")
    prepare_parser.add_argument("--workspace", required=True)
    prepare_parser.add_argument("--mirror")
    for action in ("source-check", "build", "verify", "runtime-check"):
        command = subparsers.add_parser(action)
        command.add_argument("--workspace", required=True)
        if action in ("build", "verify", "runtime-check"):
            command.add_argument("--follow-setup", required=True)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.action == "host-check":
            base.host_check(for_build=False)
        elif args.action == "patch-check":
            base.manifest_values()
            patch_path()
            base.info("authority patch pin and digest verified")
        elif args.action == "static-runtime-check":
            patch_path()
            static_runtime_check()
        elif args.action == "prepare":
            workspace = workspace_path(args.workspace, must_exist=False)
            prepare(workspace, Path(args.mirror) if args.mirror else None)
        else:
            workspace = workspace_path(args.workspace, must_exist=True)
            if args.action == "source-check":
                validate_source(workspace)
            elif args.action == "build":
                build(workspace, Path(args.follow_setup))
            elif args.action == "verify":
                verify(workspace, Path(args.follow_setup))
            elif args.action == "runtime-check":
                runtime_check(workspace, Path(args.follow_setup))
    except base.CheckError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
