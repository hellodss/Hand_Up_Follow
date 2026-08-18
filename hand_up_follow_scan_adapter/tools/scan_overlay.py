#!/usr/bin/env python3
"""Prepare and verify the pinned, shadow-only SCAN-Planner overlay.

The default invocation is help-only.  Read-only checks and mutating actions
are separate subcommands so a preflight can never import, update, build, or
start SCAN-Planner by accident.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import platform
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


EXPECTED_REPOSITORY = "https://github.com/wuyi2121/SCAN-Planner.git"
EXPECTED_COMMIT = "348e8a590a50a5a6bbab8d8c6dcfd171f009be26"
EXPECTED_MESSAGE_MD5 = {
    "scan_planner/Bspline": "b352d4f7278a546180de67cbe6793e49",
    "scan_planner/DataDisp": "8cc3ee9eb5e91a9074c1e70ea8f247fa",
}
WORKSPACE_BASENAME = "scan_ws"
REPOSITORY_DIRECTORY = "SCAN-Planner"
MARKER_NAME = ".hand_up_follow_scan_overlay"
MARKER_FORMAT = "hand_up_follow_scan_overlay_v1"
PLANNER_PACKAGES: Tuple[Tuple[str, str], ...] = (
    ("plan_env", "src/planner/plan_env"),
    ("path_searching", "src/planner/path_searching"),
    ("bspline_opt", "src/planner/bspline_opt"),
    ("traj_utils", "src/planner/traj_utils"),
    ("scan_planner", "src/planner/plan_manage"),
)
ROS_PACKAGES = (
    "roscpp",
    "rospy",
    "std_msgs",
    "geometry_msgs",
    "nav_msgs",
    "sensor_msgs",
    "visualization_msgs",
    "tf",
    "cv_bridge",
    "message_filters",
    "message_generation",
    "message_runtime",
    "pcl_conversions",
)
SYSTEM_PACKAGES = (
    "build-essential",
    "cmake",
    "git",
    "libeigen3-dev",
    "libopencv-dev",
    "libpcl-dev",
)
BUILD_DISK_MIN_BYTES = 3 * 1024**3
BUILD_MEMORY_AND_SWAP_MIN_KIB = 1536 * 1024


class CheckError(RuntimeError):
    pass


def info(message: str) -> None:
    print(f"[OK] {message}", flush=True)


def fail(message: str) -> None:
    raise CheckError(message)


def run(
    argv: Sequence[str],
    *,
    cwd: Optional[Path] = None,
    env: Optional[Dict[str, str]] = None,
    capture: bool = True,
) -> subprocess.CompletedProcess[str]:
    try:
        return subprocess.run(
            list(argv),
            cwd=str(cwd) if cwd is not None else None,
            env=env,
            check=True,
            text=True,
            stdout=subprocess.PIPE if capture else None,
            stderr=subprocess.PIPE if capture else None,
        )
    except FileNotFoundError as exc:
        fail(f"required command not found: {argv[0]}")
    except subprocess.CalledProcessError as exc:
        detail = (exc.stderr or exc.stdout or "").strip()
        suffix = f": {detail}" if detail else ""
        fail(f"command failed ({shlex.join(argv)}){suffix}")
    raise AssertionError("unreachable")


def adapter_root() -> Path:
    executable = Path(__file__).resolve()
    candidates = (
        executable.parents[1],
        executable.parents[2] / "share" / "hand_up_follow_scan_adapter",
    )
    for candidate in candidates:
        if (
            (candidate / "dependencies" / "scan_planner_noetic.repos").is_file()
            and (candidate / "launch" / "scan_runtime.launch").is_file()
        ):
            return candidate
    fail("cannot locate the hand_up_follow_scan_adapter source/share directory")
    raise AssertionError("unreachable")


def manifest_path() -> Path:
    return adapter_root() / "dependencies" / "scan_planner_noetic.repos"


def manifest_values() -> Tuple[str, str, str]:
    manifest = manifest_path()
    try:
        data = manifest.read_text(encoding="utf-8")
    except OSError as exc:
        fail(f"cannot read dependency manifest {manifest}: {exc}")
    key_match = re.search(r"(?m)^  ([A-Za-z0-9_.-]+):\s*$", data)
    url_match = re.search(r"(?m)^    url:\s*(\S+)\s*$", data)
    version_match = re.search(r"(?m)^    version:\s*([0-9a-f]{40})\s*$", data)
    type_match = re.search(r"(?m)^    type:\s*(\S+)\s*$", data)
    if not all((key_match, url_match, version_match, type_match)):
        fail(f"unsupported or incomplete manifest format: {manifest}")
    repository_entries = re.findall(r"(?m)^  [A-Za-z0-9_.-]+:\s*$", data)
    if len(repository_entries) != 1:
        fail("the Stage-3B importer accepts exactly one repository entry")
    if key_match.group(1) != "scan_planner" or type_match.group(1) != "git":
        fail("manifest must contain the single git repository 'scan_planner'")
    url = url_match.group(1)
    commit = version_match.group(1)
    if url != EXPECTED_REPOSITORY or commit != EXPECTED_COMMIT:
        fail(
            "dependency manifest pin differs from the audited Stage-3B "
            f"contract ({EXPECTED_REPOSITORY}@{EXPECTED_COMMIT})"
        )
    digest = hashlib.sha256(data.encode("utf-8")).hexdigest()
    return url, commit, digest


def workspace_path(raw: str, *, must_exist: bool) -> Path:
    candidate = Path(raw)
    if not candidate.is_absolute():
        fail("--workspace must be an absolute path")
    if candidate.name != WORKSPACE_BASENAME:
        fail(f"dedicated workspace basename must be exactly '{WORKSPACE_BASENAME}'")
    if candidate.is_symlink():
        fail("workspace path must not be a symbolic link")
    resolved = candidate.resolve(strict=False)
    if resolved.name != WORKSPACE_BASENAME:
        fail("workspace resolves outside the dedicated scan_ws path")
    if must_exist and not resolved.is_dir():
        fail(f"workspace does not exist: {resolved}")
    return resolved


def marker_text(manifest_digest: str) -> str:
    return (
        f"format={MARKER_FORMAT}\n"
        f"repository={EXPECTED_REPOSITORY}\n"
        f"commit={EXPECTED_COMMIT}\n"
        f"manifest_sha256={manifest_digest}\n"
    )


def check_marker(workspace: Path) -> None:
    _, _, digest = manifest_values()
    marker = workspace / MARKER_NAME
    try:
        actual = marker.read_text(encoding="utf-8")
    except OSError as exc:
        fail(f"workspace is not owned by this tool ({marker}): {exc}")
    expected = marker_text(digest)
    if actual != expected:
        fail(f"workspace ownership marker is stale or invalid: {marker}")


def write_marker(workspace: Path) -> None:
    _, _, digest = manifest_values()
    target = workspace / MARKER_NAME
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{MARKER_NAME}.", dir=str(workspace), text=True
    )
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(marker_text(digest))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_name, target)
    except Exception:
        try:
            os.unlink(temporary_name)
        except OSError:
            pass
        raise


def git_output(repository: Path, *args: str) -> str:
    return run(("git", "-C", str(repository), *args)).stdout.strip()


def validate_git_repository(repository: Path, *, require_origin: bool = True) -> None:
    if repository.is_symlink() or not repository.is_dir():
        fail(f"missing non-symlink SCAN repository: {repository}")
    if git_output(repository, "rev-parse", "--is-inside-work-tree") != "true":
        fail(f"not a git work tree: {repository}")
    git_toplevel = Path(
        git_output(repository, "rev-parse", "--show-toplevel")
    ).resolve()
    if git_toplevel != repository.resolve():
        fail(
            "SCAN repository path is not the git work-tree root: "
            f"expected {repository.resolve()}, got {git_toplevel}"
        )
    head = git_output(repository, "rev-parse", "HEAD")
    if head != EXPECTED_COMMIT:
        fail(f"SCAN revision mismatch: expected {EXPECTED_COMMIT}, got {head}")
    status = git_output(repository, "status", "--porcelain=v1", "--untracked-files=all")
    if status:
        fail("SCAN source is dirty; this tool never patches or builds inside it")
    if require_origin:
        origin = git_output(repository, "remote", "get-url", "origin")
        if origin != EXPECTED_REPOSITORY:
            fail(f"SCAN origin mismatch: expected {EXPECTED_REPOSITORY}, got {origin}")
    submodules = git_output(repository, "submodule", "status")
    if submodules:
        fail("unexpected SCAN submodules found at the pinned revision")


def package_name(package_xml: Path) -> str:
    try:
        root = ET.parse(package_xml).getroot()
    except (OSError, ET.ParseError) as exc:
        fail(f"cannot parse {package_xml}: {exc}")
    name = root.findtext("name")
    if not name:
        fail(f"missing package name in {package_xml}")
    return name.strip()


def validate_source(workspace: Path, *, require_marker: bool = True) -> Path:
    if require_marker:
        check_marker(workspace)
    source_root = workspace / "src"
    if not source_root.is_dir() or source_root.is_symlink():
        fail(f"missing non-symlink source directory: {source_root}")
    allowed = {REPOSITORY_DIRECTORY, "CMakeLists.txt"}
    unexpected = sorted(entry.name for entry in source_root.iterdir() if entry.name not in allowed)
    if unexpected:
        fail(f"unexpected entries in dedicated overlay src: {', '.join(unexpected)}")
    toplevel = source_root / "CMakeLists.txt"
    if toplevel.exists() or toplevel.is_symlink():
        expected_toplevel = Path("/opt/ros/noetic/share/catkin/cmake/toplevel.cmake")
        if not toplevel.is_symlink() or toplevel.resolve() != expected_toplevel:
            fail(f"unexpected catkin toplevel entry: {toplevel}")
    repository = source_root / REPOSITORY_DIRECTORY
    validate_git_repository(repository)
    for expected_name, relative_directory in PLANNER_PACKAGES:
        actual_name = package_name(repository / relative_directory / "package.xml")
        if actual_name != expected_name:
            fail(
                f"package identity mismatch under {relative_directory}: "
                f"expected {expected_name}, got {actual_name}"
            )
    upstream_license = repository / "LICENSE"
    bundled_license = adapter_root() / "LICENSES" / "Apache-2.0.txt"
    try:
        if upstream_license.read_bytes() != bundled_license.read_bytes():
            fail("bundled Apache-2.0 text differs from the pinned upstream LICENSE")
    except OSError as exc:
        fail(f"cannot verify SCAN license text: {exc}")
    info(f"source pin and five-package identity verified at {EXPECTED_COMMIT}")
    return repository


def adopt(workspace: Path) -> None:
    marker = workspace / MARKER_NAME
    if marker.exists():
        validate_source(workspace)
        info("workspace is already owned by this tool; no files changed")
        return
    validate_source(workspace, require_marker=False)
    write_marker(workspace)
    validate_source(workspace)
    info("adopted exact clean overlay by writing only the ownership marker")


def ros_environment(setups: Iterable[Path]) -> Dict[str, str]:
    setup_list = list(setups)
    for setup in setup_list:
        if not setup.is_absolute() or not setup.is_file():
            fail(f"missing absolute setup file: {setup}")
    source_commands = " && ".join(f". {shlex.quote(str(path))}" for path in setup_list)
    command = f"{source_commands} && env -0"
    try:
        completed = subprocess.run(
            ("/bin/bash", "--noprofile", "--norc", "-c", command),
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
    except subprocess.CalledProcessError as exc:
        fail(f"failed to source overlay chain: {exc.stderr.decode(errors='replace').strip()}")
    environment: Dict[str, str] = {}
    for item in completed.stdout.split(b"\0"):
        if not item or b"=" not in item:
            continue
        key, value = item.split(b"=", 1)
        environment[key.decode()] = value.decode(errors="surrogateescape")
    return environment


def installed_debian_package(name: str) -> bool:
    if shutil.which("dpkg-query") is None:
        fail("dpkg-query is required for the Ubuntu 20.04/Noetic dependency gate")
    completed = subprocess.run(
        ("dpkg-query", "-W", "-f=${Status}", name),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
    )
    return completed.returncode == 0 and completed.stdout.strip() == "install ok installed"


def memory_and_swap_available_kib() -> int:
    values: Dict[str, int] = {}
    try:
        for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
            match = re.match(r"^(MemAvailable|SwapFree):\s+(\d+)\s+kB$", line)
            if match:
                values[match.group(1)] = int(match.group(2))
    except OSError as exc:
        fail(f"cannot read /proc/meminfo: {exc}")
    if "MemAvailable" not in values or "SwapFree" not in values:
        fail("cannot determine MemAvailable and SwapFree")
    return values["MemAvailable"] + values["SwapFree"]


def host_check(*, for_build: bool, workspace_parent: Optional[Path] = None) -> None:
    if platform.system() != "Linux":
        fail("SCAN overlay is supported only on Linux/ROS Noetic")
    machine = platform.machine()
    if machine not in ("aarch64", "x86_64"):
        fail(f"unaudited architecture: {machine}")
    setup = Path("/opt/ros/noetic/setup.bash")
    environment = ros_environment((setup,))
    if environment.get("ROS_DISTRO") != "noetic":
        fail("/opt/ros/noetic did not produce ROS_DISTRO=noetic")
    for command in ("git", "cmake", "make", "g++", "catkin_make", "rospack", "rosmsg"):
        if shutil.which(command, path=environment.get("PATH")) is None:
            fail(f"required build command is missing after sourcing Noetic: {command}")
    missing_system = [name for name in SYSTEM_PACKAGES if not installed_debian_package(name)]
    if missing_system:
        fail(
            "missing system packages (not installed automatically): "
            + ", ".join(missing_system)
        )
    rospack = shutil.which("rospack", path=environment.get("PATH"))
    rosmsg = shutil.which("rosmsg", path=environment.get("PATH"))
    assert rospack is not None
    assert rosmsg is not None
    missing_ros: List[str] = []
    for package in ROS_PACKAGES:
        completed = subprocess.run(
            (rospack, "find", package),
            env=environment,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if completed.returncode != 0:
            missing_ros.append(package)
    if missing_ros:
        fail("missing ROS Noetic packages (not installed automatically): " + ", ".join(missing_ros))
    if for_build:
        if workspace_parent is None or not workspace_parent.is_dir():
            fail("workspace parent must exist before the build/import action")
        free_bytes = shutil.disk_usage(workspace_parent).free
        if free_bytes < BUILD_DISK_MIN_BYTES:
            fail(
                f"less than {BUILD_DISK_MIN_BYTES // 1024**3} GiB free under "
                f"{workspace_parent}"
            )
        available_kib = memory_and_swap_available_kib()
        if available_kib < BUILD_MEMORY_AND_SWAP_MIN_KIB:
            fail("less than 1.5 GiB combined MemAvailable + SwapFree for the fixed -j2 build")
        info(
            f"resource gate passed ({free_bytes // 1024**2} MiB disk free, "
            f"{available_kib // 1024} MiB memory+swap available)"
        )
    info(f"Noetic dependency gate passed on {machine}; no packages were installed")


def prepare(workspace: Path, mirror: Optional[Path]) -> None:
    url, commit, _ = manifest_values()
    host_check(for_build=True, workspace_parent=workspace.parent)
    if workspace.exists():
        if not workspace.is_dir():
            fail(f"workspace path is not a directory: {workspace}")
        if (workspace / MARKER_NAME).exists():
            validate_source(workspace)
            info("workspace was already prepared; no files changed")
            return
        if any(workspace.iterdir()):
            fail("refusing to adopt or overwrite a non-empty unmarked workspace")
    else:
        workspace.mkdir(mode=0o755)
    source_root = workspace / "src"
    source_root.mkdir(mode=0o755)
    if any(source_root.iterdir()):
        fail("refusing to import into a non-empty src directory")

    clone_source = url
    clone_arguments = ["git", "clone", "--no-checkout"]
    if mirror is not None:
        if not mirror.is_absolute():
            fail("--mirror must be an absolute path")
        try:
            mirror = mirror.resolve(strict=True)
        except OSError as exc:
            fail(f"cannot resolve --mirror: {exc}")
        validate_git_repository(mirror, require_origin=False)
        clone_source = str(mirror)
        clone_arguments.append("--no-hardlinks")

    temporary_root = Path(tempfile.mkdtemp(prefix=".scan_planner_import_", dir=str(source_root)))
    temporary_repository = temporary_root / REPOSITORY_DIRECTORY
    final_repository = source_root / REPOSITORY_DIRECTORY
    try:
        run((*clone_arguments, clone_source, str(temporary_repository)), capture=False)
        run(("git", "-C", str(temporary_repository), "checkout", "--detach", commit), capture=False)
        run(
            ("git", "-C", str(temporary_repository), "remote", "set-url", "origin", url),
            capture=False,
        )
        validate_git_repository(temporary_repository)
        temporary_repository.rename(final_repository)
        temporary_root.rmdir()
        write_marker(workspace)
    except Exception:
        print(
            f"[FAIL] import was not adopted; inspect the retained temporary directory: {temporary_root}",
            file=sys.stderr,
        )
        raise
    validate_source(workspace)
    info("prepared independent overlay source; upstream working tree was not modified")


def build(workspace: Path, follow_setup: Path) -> None:
    host_check(for_build=True, workspace_parent=workspace.parent)
    repository = validate_source(workspace)
    setup = Path("/opt/ros/noetic/setup.bash")
    if not follow_setup.is_absolute() or not follow_setup.is_file():
        fail(f"--follow-setup must be an absolute existing file: {follow_setup}")
    package_list = ";".join(name for name, _ in PLANNER_PACKAGES)
    command = (
        f". {shlex.quote(str(setup))} && "
        f". {shlex.quote(str(follow_setup))} && "
        "exec catkin_make "
        f"{shlex.quote('-DCATKIN_WHITELIST_PACKAGES=' + package_list)} -j2 -l2"
    )
    info("building the fixed five-package whitelist with -j2 -l2")
    try:
        subprocess.run(
            ("/bin/bash", "--noprofile", "--norc", "-c", command),
            cwd=str(workspace),
            check=True,
        )
    except subprocess.CalledProcessError as exc:
        fail(f"catkin_make failed with exit status {exc.returncode}")
    validate_git_repository(repository)
    verify_build(workspace)


def verify_build(workspace: Path) -> None:
    validate_source(workspace)
    setup = workspace / "devel" / "setup.bash"
    required_executables = (
        workspace / "devel" / "lib" / "scan_planner" / "scan_planner_node",
        workspace / "devel" / "lib" / "scan_planner" / "closed_loop_controller",
    )
    generated_message = workspace / "devel" / "include" / "scan_planner" / "Bspline.h"
    if not setup.is_file():
        fail(f"missing overlay setup file: {setup}")
    environment = ros_environment((Path("/opt/ros/noetic/setup.bash"), setup))
    for executable in required_executables:
        if not executable.is_file() or not os.access(executable, os.X_OK):
            fail(f"missing executable planner artifact: {executable}")
        linked_libraries = run(("ldd", str(executable)), env=environment).stdout
        unresolved = [
            line.strip() for line in linked_libraries.splitlines() if "not found" in line
        ]
        if unresolved:
            fail(f"unresolved shared libraries for {executable}: {'; '.join(unresolved)}")
    if not generated_message.is_file():
        fail(f"missing generated SCAN trajectory message: {generated_message}")
    rospack = shutil.which("rospack", path=environment.get("PATH"))
    rosmsg = shutil.which("rosmsg", path=environment.get("PATH"))
    assert rospack is not None
    assert rosmsg is not None
    repository = workspace / "src" / REPOSITORY_DIRECTORY
    for name, relative_directory in PLANNER_PACKAGES:
        found = Path(run((rospack, "find", name), env=environment).stdout.strip()).resolve()
        expected = (repository / relative_directory).resolve()
        if found != expected:
            fail(f"rospack resolves {name} to {found}, expected {expected}")
    for message_type, expected_md5 in EXPECTED_MESSAGE_MD5.items():
        actual_md5 = run((rosmsg, "md5", message_type), env=environment).stdout.strip()
        if actual_md5 != expected_md5:
            fail(
                f"wire contract mismatch for {message_type}: "
                f"expected {expected_md5}, got {actual_md5}"
            )
    info("overlay artifacts, five rospack resolutions, and SCAN message MD5s verified")


def element_map(elements: Iterable[ET.Element], key: str) -> Dict[str, ET.Element]:
    result: Dict[str, ET.Element] = {}
    for element in elements:
        value = element.get(key)
        if value:
            if value in result:
                fail(f"duplicate launch {element.tag} {key}={value}")
            result[value] = element
    return result


def static_runtime_safety_check() -> None:
    launch = adapter_root() / "launch" / "scan_runtime.launch"
    try:
        root = ET.parse(launch).getroot()
    except (OSError, ET.ParseError) as exc:
        fail(f"cannot parse runtime launch {launch}: {exc}")
    if root.tag != "launch":
        fail("scan_runtime.launch root must be <launch>")
    if root.findall(".//include"):
        fail("scan_runtime.launch must not include upstream or other launch files")
    nodes = root.findall(".//node")
    identities = {(node.get("pkg"), node.get("type"), node.get("name")) for node in nodes}
    expected_identities = {
        ("scan_planner", "scan_planner_node", "scan_planner_node"),
        ("scan_planner", "closed_loop_controller", "closed_loop_controller"),
    }
    if identities != expected_identities or len(nodes) != 2:
        fail("runtime must start exactly scan_planner_node and closed_loop_controller")
    for node in nodes:
        if node.get("pkg") != "scan_planner":
            fail("runtime contains a non-SCAN node")
    forbidden_targets = {"/cmd_vel", "/follow/test_cmd_vel", "/follow/command"}
    for remap in root.findall(".//remap"):
        if remap.get("to") in forbidden_targets:
            fail(f"runtime remaps a SCAN topic to forbidden motion authority: {remap.get('to')}")
    controller = next(node for node in nodes if node.get("type") == "closed_loop_controller")
    controller_remaps = element_map(controller.findall("remap"), "from")
    raw_remap = controller_remaps.get("cmd_vel")
    if raw_remap is None or raw_remap.get("to") != "/follow/scan/raw_cmd_vel":
        fail("closed_loop_controller cmd_vel must be hard-remapped to /follow/scan/raw_cmd_vel")
    arguments = element_map(root.findall("arg"), "name")
    if any("cmd_vel" in name for name in arguments):
        fail("raw SCAN velocity isolation must not be launch-argument configurable")
    parameters = element_map(root.findall("param"), "name")
    body_pose = parameters.get("/body_pose_topic")
    if body_pose is None or body_pose.get("value") != "$(arg odom_topic)":
        fail("legacy /body_pose_topic must bind to the explicit odom_topic argument")
    planner = next(node for node in nodes if node.get("type") == "scan_planner_node")
    planner_parameters = element_map(planner.findall("param"), "name")
    required_literals = {
        "fsm/navi_mode": "1",
        "grid_map/frame_id": "odom",
        "grid_map/sliding_map_frame_id": "follow_scan_sliding_map",
    }
    for name, expected_value in required_literals.items():
        element = planner_parameters.get(name)
        if element is None or element.get("value") != expected_value:
            fail(f"runtime safety parameter {name} must be literal {expected_value}")
    planner_remaps = element_map(planner.findall("remap"), "from")
    required_planner_remaps = {
        "/grid_map/body_pose",
        "/grid_map/sensor_pose",
        "/grid_map/cloud",
        "/grid_map/depth",
        "/move_base_simple/goal",
        "/planning/bspline",
        "/planning/data_display",
        "/planning/go2_execution_frozen",
        "/grid_map/occupancy",
        "/grid_map/occupancy_inflate",
        "/grid_map/sliding_map_bbox",
        "/grid_map/unknown",
        "/grid_map/depth_cloud",
        "/grid_map/sensor_pose_extrinsic",
    }
    missing_remaps = sorted(required_planner_remaps - planner_remaps.keys())
    if missing_remaps:
        fail("runtime does not isolate upstream absolute topics: " + ", ".join(missing_remaps))
    info("static runtime safety contract passed; no nodes were started")


def runtime_check(workspace: Path, follow_setup: Path) -> None:
    verify_build(workspace)
    static_runtime_safety_check()
    if not follow_setup.is_absolute():
        fail("--follow-setup must be an absolute path")
    scan_setup = workspace / "devel" / "setup.bash"
    environment = ros_environment((Path("/opt/ros/noetic/setup.bash"), follow_setup, scan_setup))
    rospack = shutil.which("rospack", path=environment.get("PATH"))
    roslaunch = shutil.which("roslaunch", path=environment.get("PATH"))
    if rospack is None or roslaunch is None:
        fail("rospack/roslaunch missing after sourcing Noetic -> follow -> SCAN")
    adapter = Path(run((rospack, "find", "hand_up_follow_scan_adapter"), env=environment).stdout.strip())
    if adapter.resolve() != adapter_root().resolve():
        fail(
            "hand_up_follow_scan_adapter resolves to an unexpected source: "
            f"{adapter.resolve()}"
        )
    nodes_output = run(
        (roslaunch, "--nodes", "hand_up_follow_scan_adapter", "scan_runtime.launch"),
        env=environment,
    ).stdout.splitlines()
    nodes = {line.strip() for line in nodes_output if line.strip().startswith("/")}
    if nodes != {"/scan_planner_node", "/closed_loop_controller"}:
        fail(f"roslaunch expands unexpected runtime nodes: {sorted(nodes)}")
    info("runtime overlay chain and roslaunch expansion verified; no ROS nodes were started")
    print("[NEXT] Start only through hand_up_follow_scan_adapter/scan_runtime.launch.")
    print("[NEXT] Keep planner_backend=direct_p, planner_shadow_backend=none, and output=/follow/test_cmd_vel.")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Fail-fast tooling for the pinned, shadow-only SCAN-Planner overlay."
    )
    subparsers = parser.add_subparsers(dest="action", required=True)

    subparsers.add_parser("host-check", help="read-only Noetic/system dependency check")
    subparsers.add_parser("static-runtime-check", help="read-only launch safety audit")

    for action, help_text in (
        ("source-check", "read-only source pin and cleanliness check"),
        ("adopt", "explicitly mark an existing exact clean overlay"),
        ("verify", "read-only built-overlay artifact check"),
        ("build", "explicitly build only the five planner packages"),
        ("runtime-check", "read-only setup-chain and roslaunch preflight"),
    ):
        command = subparsers.add_parser(action, help=help_text)
        command.add_argument("--workspace", required=True, help="absolute .../scan_ws path")
        if action in ("build", "runtime-check"):
            command.add_argument(
                "--follow-setup",
                required=True,
                help="absolute follow_ws/devel/setup.bash path",
            )

    prepare_parser = subparsers.add_parser(
        "prepare", help="explicitly clone the pinned source into a new dedicated workspace"
    )
    prepare_parser.add_argument("--workspace", required=True, help="absolute .../scan_ws path")
    prepare_parser.add_argument(
        "--mirror",
        help="optional absolute clean local mirror; cloned with --no-hardlinks",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.action == "host-check":
            host_check(for_build=False)
        elif args.action == "static-runtime-check":
            manifest_values()
            static_runtime_safety_check()
        elif args.action == "prepare":
            workspace = workspace_path(args.workspace, must_exist=False)
            mirror = Path(args.mirror) if args.mirror else None
            prepare(workspace, mirror)
        else:
            workspace = workspace_path(args.workspace, must_exist=True)
            if args.action == "source-check":
                validate_source(workspace)
            elif args.action == "adopt":
                adopt(workspace)
            elif args.action == "build":
                build(workspace, Path(args.follow_setup))
            elif args.action == "verify":
                verify_build(workspace)
            elif args.action == "runtime-check":
                runtime_check(workspace, Path(args.follow_setup))
            else:
                parser.error(f"unknown action: {args.action}")
    except CheckError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
