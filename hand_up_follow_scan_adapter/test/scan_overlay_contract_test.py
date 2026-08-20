#!/usr/bin/env python3
"""Read-only contract tests for the explicit SCAN overlay helper."""

import importlib.util
import re
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

import rospkg
import rostest


PACKAGE_ROOT = Path(
    rospkg.RosPack().get_path("hand_up_follow_scan_adapter")).resolve()
CORE_ROOT = Path(rospkg.RosPack().get_path("hand_up_follow")).resolve()
SPEC = importlib.util.spec_from_file_location(
    "scan_overlay_contract_module",
    str(PACKAGE_ROOT / "tools" / "scan_overlay.py"))
SCAN_OVERLAY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SCAN_OVERLAY)
sys.modules.setdefault("scan_overlay", SCAN_OVERLAY)
CANDIDATE_SPEC = importlib.util.spec_from_file_location(
    "scan_candidate_overlay_contract_module",
    str(PACKAGE_ROOT / "tools" / "scan_candidate_overlay.py"))
SCAN_CANDIDATE_OVERLAY = importlib.util.module_from_spec(CANDIDATE_SPEC)
CANDIDATE_SPEC.loader.exec_module(SCAN_CANDIDATE_OVERLAY)
sys.modules.setdefault("scan_candidate_overlay", SCAN_CANDIDATE_OVERLAY)
UNIFIED_SPEC = importlib.util.spec_from_file_location(
    "scan_unified_workspace_contract_module",
    str(PACKAGE_ROOT / "tools" / "scan_unified_workspace.py"))
SCAN_UNIFIED_WORKSPACE = importlib.util.module_from_spec(UNIFIED_SPEC)
UNIFIED_SPEC.loader.exec_module(SCAN_UNIFIED_WORKSPACE)


class ScanOverlayContractTest(unittest.TestCase):
    def assert_check_error(self, pattern, callback, *args, **kwargs):
        with self.assertRaisesRegex(SCAN_OVERLAY.CheckError, pattern):
            callback(*args, **kwargs)

    def assert_candidate_check_error(
            self, pattern, callback, *args, **kwargs):
        with self.assertRaisesRegex(SCAN_OVERLAY.CheckError, pattern):
            callback(*args, **kwargs)

    def test_workspace_path_is_dedicated_and_absolute(self):
        self.assert_check_error(
            "absolute path", SCAN_OVERLAY.workspace_path,
            "relative/scan_ws", must_exist=False)
        self.assert_check_error(
            "basename must be exactly 'scan_ws'",
            SCAN_OVERLAY.workspace_path,
            "/tmp/not_scan", must_exist=False)
        accepted = SCAN_OVERLAY.workspace_path(
            "/tmp/scan_ws", must_exist=False)
        self.assertEqual(accepted, Path("/tmp/scan_ws"))

    def test_pinned_wire_md5_contract(self):
        self.assertEqual(
            SCAN_OVERLAY.EXPECTED_MESSAGE_MD5,
            {
                "scan_planner/Bspline":
                    "b352d4f7278a546180de67cbe6793e49",
                "scan_planner/DataDisp":
                    "8cc3ee9eb5e91a9074c1e70ea8f247fa",
            })

    def test_manifest_rejects_changed_pin_without_external_commands(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_overlay_contract_") as directory:
            manifest = Path(directory) / "scan.repos"
            manifest.write_text(
                "repositories:\n"
                "  scan_planner:\n"
                "    type: git\n"
                "    url: https://github.com/wuyi2121/SCAN-Planner.git\n"
                "    version: 0000000000000000000000000000000000000000\n",
                encoding="utf-8")
            with mock.patch.object(
                    SCAN_OVERLAY, "manifest_path", return_value=manifest), \
                    mock.patch.object(SCAN_OVERLAY, "run") as run_mock:
                self.assert_check_error(
                    "manifest pin differs", SCAN_OVERLAY.manifest_values)
                run_mock.assert_not_called()

    def test_source_repository_rejects_wrong_head_and_dirty_tree(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_overlay_contract_") as directory:
            repository = Path(directory) / "SCAN-Planner"
            repository.mkdir()

            def wrong_head(_repository, *args):
                command = tuple(args)
                if command == ("rev-parse", "--is-inside-work-tree"):
                    return "true"
                if command == ("rev-parse", "--show-toplevel"):
                    return str(repository.resolve())
                if command == ("rev-parse", "HEAD"):
                    return "f" * 40
                raise AssertionError("unexpected git query: %r" % (command,))

            with mock.patch.object(
                    SCAN_OVERLAY, "git_output", side_effect=wrong_head):
                self.assert_check_error(
                    "revision mismatch",
                    SCAN_OVERLAY.validate_git_repository, repository)

            def dirty_tree(_repository, *args):
                command = tuple(args)
                responses = {
                    ("rev-parse", "--is-inside-work-tree"): "true",
                    ("rev-parse", "--show-toplevel"):
                        str(repository.resolve()),
                    ("rev-parse", "HEAD"): SCAN_OVERLAY.EXPECTED_COMMIT,
                    ("status", "--porcelain=v1", "--untracked-files=all"):
                        "?? untracked.txt",
                }
                if command not in responses:
                    raise AssertionError(
                        "unexpected git query: %r" % (command,))
                return responses[command]

            with mock.patch.object(
                    SCAN_OVERLAY, "git_output", side_effect=dirty_tree):
                self.assert_check_error(
                    "source is dirty",
                    SCAN_OVERLAY.validate_git_repository, repository)

    def test_source_repository_must_be_exact_git_worktree_root(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_overlay_contract_") as directory:
            worktree = Path(directory) / "parent"
            repository = worktree / "SCAN-Planner"
            repository.mkdir(parents=True)

            def parent_worktree(_repository, *args):
                command = tuple(args)
                responses = {
                    ("rev-parse", "--is-inside-work-tree"): "true",
                    ("rev-parse", "--show-toplevel"):
                        str(worktree.resolve()),
                }
                if command not in responses:
                    raise AssertionError(
                        "unexpected git query after root mismatch: %r" %
                        (command,))
                return responses[command]

            with mock.patch.object(
                    SCAN_OVERLAY, "git_output", side_effect=parent_worktree):
                self.assert_check_error(
                    "not the git work-tree root",
                    SCAN_OVERLAY.validate_git_repository, repository)

    def test_source_rejects_extra_workspace_entry_before_git(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_overlay_contract_") as directory:
            workspace = Path(directory) / "scan_ws"
            source = workspace / "src"
            source.mkdir(parents=True)
            (source / "SCAN-Planner").mkdir()
            (source / "unexpected_package").mkdir()
            with mock.patch.object(SCAN_OVERLAY, "check_marker"), \
                    mock.patch.object(
                        SCAN_OVERLAY, "validate_git_repository") as git_mock:
                self.assert_check_error(
                    "unexpected entries",
                    SCAN_OVERLAY.validate_source, workspace)
                git_mock.assert_not_called()

    def test_checked_in_runtime_passes_static_safety_gate(self):
        # The real gate is XML-only and promises not to expand or start launch.
        with mock.patch.object(SCAN_OVERLAY, "run") as run_mock, \
                mock.patch.object(SCAN_OVERLAY.subprocess, "run") as process_mock:
            SCAN_OVERLAY.static_runtime_safety_check()
            run_mock.assert_not_called()
            process_mock.assert_not_called()

    def test_static_gate_rejects_authority_remap(self):
        launch_text = (
            PACKAGE_ROOT / "launch" / "scan_runtime.launch").read_text(
                encoding="utf-8")
        launch_text = launch_text.replace(
            '<remap from="cmd_vel" to="/follow/scan/raw_cmd_vel"/>',
            '<remap from="cmd_vel" to="/cmd_vel"/>')
        self.assertIn('to="/cmd_vel"', launch_text)
        with tempfile.TemporaryDirectory(
                prefix="scan_overlay_contract_") as directory:
            adapter = Path(directory)
            (adapter / "launch").mkdir()
            (adapter / "launch" / "scan_runtime.launch").write_text(
                launch_text, encoding="utf-8")
            with mock.patch.object(
                    SCAN_OVERLAY, "adapter_root", return_value=adapter), \
                    mock.patch.object(SCAN_OVERLAY, "run") as run_mock:
                self.assert_check_error(
                    "forbidden motion authority",
                    SCAN_OVERLAY.static_runtime_safety_check)
                run_mock.assert_not_called()

    def test_candidate_runtime_is_planner_only_and_token_bound(self):
        launch = PACKAGE_ROOT / "launch" / "scan_candidate_runtime.launch"
        root = ET.parse(str(launch)).getroot()
        self.assertEqual(root.tag, "launch")
        self.assertFalse(root.findall(".//include"))
        nodes = root.findall(".//node")
        self.assertEqual(len(nodes), 1)
        planner = nodes[0]
        self.assertEqual(
            (planner.get("pkg"), planner.get("type"), planner.get("name")),
            ("scan_planner", "scan_planner_node", "scan_planner_node"))
        self.assertFalse(any(
            node.get("type") == "closed_loop_controller" for node in nodes))

        remaps = {
            remap.get("from"): remap.get("to")
            for remap in planner.findall("remap")}
        self.assertEqual(
            remaps.get("/follow/scan/authority_goal"),
            "$(arg scan_authority_goal_topic)")
        self.assertEqual(
            remaps.get("/follow/scan/planning/bound_trajectory"),
            "$(arg scan_bound_trajectory_topic)")
        self.assertEqual(
            remaps.get("/follow/scan/planning/authority_status"),
            "$(arg scan_authority_status_topic)")
        self.assertEqual(
            remaps.get("/planning/go2_execution_frozen"),
            "$(arg scan_execution_frozen_topic)")
        self.assertEqual(
            remaps.get("/move_base_simple/goal"),
            "/follow/scan/legacy_goal_disabled")
        self.assertEqual(
            remaps.get("/planning/bspline"),
            "/follow/scan/candidate/native_bspline_diagnostic")
        forbidden = {"/cmd_vel", "/follow/command", "/follow/test_cmd_vel"}
        self.assertFalse(forbidden.intersection(remaps.values()))

        parameters = {
            parameter.get("name"): parameter.get("value")
            for parameter in planner.findall("param")}
        self.assertEqual(parameters.get("fsm/navi_mode"), "1")
        self.assertEqual(parameters.get("fsm/authority_mode"), "true")
        self.assertEqual(
            parameters.get("fsm/authority_max_goal_distance"), "20.0")
        self.assertEqual(
            parameters.get("fsm/authority_max_coordinate_abs"),
            "1000000.0")
        self.assertEqual(parameters.get("grid_map/frame_id"), "odom")
        self.assertEqual(
            parameters.get("grid_map/sliding_map_frame_id"),
            "follow_scan_sliding_map")
        arguments = {
            argument.get("name"): argument.get("default")
            for argument in root.findall("arg")}
        self.assertEqual(arguments.get("authority_goal_timeout"), "0.30")
        self.assertEqual(arguments.get("authority_odom_timeout"), "0.20")
        self.assertEqual(arguments.get("authority_sensor_timeout"), "0.20")
        self.assertEqual(arguments.get("execution_frozen_timeout"), "0.20")

    def test_candidate_wrapper_is_opt_in_and_test_topic_only(self):
        launch = PACKAGE_ROOT / "launch" / "visual_range_scan_candidate.launch"
        root = ET.parse(str(launch)).getroot()
        root_arguments = {
            argument.get("name"): argument.get("default")
            for argument in root.findall("arg")}
        self.assertEqual(root_arguments.get("scan_candidate_enabled"), "false")
        self.assertNotIn("cmd_vel_topic", root_arguments)

        groups = root.findall("group")
        self.assertEqual(len(groups), 1)
        self.assertEqual(groups[0].get("if"), "$(arg scan_candidate_enabled)")
        includes = root.findall(".//include")
        core = next(include for include in includes
                    if include.get("file", "").endswith(
                        "/launch/visual_range_follow.launch"))
        values = {argument.get("name"): argument.get("value")
                  for argument in core.findall("arg")}
        self.assertEqual(values.get("planner_backend"), "scan_planner")
        self.assertEqual(values.get("planner_shadow_backend"), "none")
        self.assertEqual(values.get("planner_authority_mode"), "goal_bound")
        self.assertEqual(values.get("planner_allow_vy"), "true")
        self.assertEqual(values.get("planner_max_vx"), "0.25")
        self.assertEqual(values.get("planner_max_vy"), "0.15")
        self.assertEqual(values.get("planner_max_wz"), "0.60")
        self.assertEqual(values.get("planner_command_timeout"), "0.15")
        self.assertEqual(values.get("planner_goal_timeout"), "0.15")
        self.assertEqual(values.get("planner_goal_rate"), "50.0")
        self.assertEqual(values.get("controller_max_vx"), "0.25")
        self.assertEqual(values.get("controller_max_vy"), "0.15")
        self.assertEqual(values.get("controller_max_wz"), "0.60")
        self.assertEqual(values.get("controller_max_accel_vx"), "0.40")
        self.assertEqual(values.get("controller_max_accel_vy"), "0.30")
        self.assertEqual(values.get("controller_max_accel_wz"), "1.20")
        self.assertEqual(values.get("controller_command_timeout"), "0.15")
        self.assertEqual(values.get("cmd_vel_topic"), "/follow/test_cmd_vel")

        candidate = ET.parse(str(
            PACKAGE_ROOT / "launch" / "scan_candidate.launch")).getroot()
        candidate_arguments = {
            argument.get("name"): argument.get("default")
            for argument in candidate.findall("arg")}
        self.assertEqual(
            candidate_arguments.get("scan_candidate_enabled"), "false")
        identities = {
            (node.get("pkg"), node.get("type"), node.get("name"))
            for node in candidate.findall(".//node")}
        self.assertEqual(identities, {
            ("hand_up_follow_scan_adapter",
             "scan_authority_bridge_node.py",
             "scan_authority_bridge_node"),
            ("hand_up_follow_scan_adapter",
             "scan_trajectory_tracker_node.py",
             "scan_trajectory_tracker_node"),
        })
        self.assertFalse(any(
            node[0] == "scan_planner" or node[1] == "closed_loop_controller"
            for node in identities))
        forbidden = {"/cmd_vel", "/follow/command", "/follow/test_cmd_vel"}
        self.assertFalse(forbidden.intersection(
            remap.get("to") for remap in candidate.findall(".//remap")))

    def test_registered_tests_need_no_external_scan_package(self):
        for package in (CORE_ROOT, PACKAGE_ROOT):
            manifest = ET.parse(str(package / "package.xml")).getroot()
            dependency_names = {
                (element.text or "").strip()
                for element in manifest
                if element.tag.endswith("depend")}
            self.assertNotIn("scan_planner", dependency_names)

        cmake = (PACKAGE_ROOT / "CMakeLists.txt").read_text(
            encoding="utf-8")
        registered = re.findall(r"add_rostest\(test/([^\)]+\.test)\)", cmake)
        self.assertTrue(registered)
        for relative in registered:
            launch = PACKAGE_ROOT / "test" / relative
            root = ET.parse(str(launch)).getroot()
            includes = [element.get("file", "")
                        for element in root.findall(".//include")]
            self.assertFalse(any(
                name in included for included in includes
                for name in ("scan_runtime.launch",
                             "scan_candidate_runtime.launch")),
                "%s registers an optional overlay runtime" % launch.name)
            self.assertFalse(any(
                node.get("pkg") == "scan_planner"
                for node in root.findall(".//node")),
                "%s starts the optional SCAN package" % launch.name)

    def test_candidate_patch_digest_and_static_gate_are_read_only(self):
        with mock.patch.object(SCAN_CANDIDATE_OVERLAY.base, "run") as run_mock, \
                mock.patch.object(
                    SCAN_CANDIDATE_OVERLAY.subprocess,
                    "run") as process_mock:
            patch = SCAN_CANDIDATE_OVERLAY.patch_path()
            self.assertEqual(
                SCAN_CANDIDATE_OVERLAY.hashlib.sha256(
                    patch.read_bytes()).hexdigest(),
                SCAN_CANDIDATE_OVERLAY.EXPECTED_PATCH_SHA256)
            SCAN_CANDIDATE_OVERLAY.static_runtime_check()
            run_mock.assert_not_called()
            process_mock.assert_not_called()

    def test_candidate_workspace_path_is_dedicated_and_absolute(self):
        self.assert_candidate_check_error(
            "absolute path", SCAN_CANDIDATE_OVERLAY.workspace_path,
            "relative/scan_candidate_ws", must_exist=False)
        self.assert_candidate_check_error(
            "basename must be 'scan_candidate_ws'",
            SCAN_CANDIDATE_OVERLAY.workspace_path,
            "/tmp/scan_ws", must_exist=False)
        accepted = SCAN_CANDIDATE_OVERLAY.workspace_path(
            "/tmp/scan_candidate_ws", must_exist=False)
        self.assertEqual(accepted, Path("/tmp/scan_candidate_ws"))

    def test_candidate_output_layout_rejects_external_links(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_candidate_output_contract_") as directory:
            root = Path(directory)
            workspace = root / "scan_candidate_ws"
            workspace.mkdir()
            outside = root / "outside"
            outside.mkdir()
            (workspace / "build").symlink_to(
                outside, target_is_directory=True)
            self.assert_candidate_check_error(
                "build path must not be a symbolic link",
                SCAN_CANDIDATE_OVERLAY.validate_output_layout,
                workspace, require_binary=False)

            (workspace / "build").unlink()
            (workspace / "build").mkdir()
            binary = (workspace / "devel" / "lib" / "scan_planner"
                      / "scan_planner_node")
            binary.parent.mkdir(parents=True)
            outside_binary = outside / "scan_planner_node"
            outside_binary.write_bytes(b"not-a-candidate")
            binary.symlink_to(outside_binary)
            self.assert_candidate_check_error(
                "planner binary must not be a symbolic link",
                SCAN_CANDIDATE_OVERLAY.validate_output_layout,
                workspace, require_binary=False)

    def test_candidate_patch_digest_rejects_modified_bundle(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_candidate_patch_contract_") as directory:
            adapter = Path(directory)
            (adapter / "patches").mkdir()
            (adapter / "patches" / "scan_planner_authority.patch").write_bytes(
                b"not the audited patch\n")
            with mock.patch.object(
                    SCAN_CANDIDATE_OVERLAY.base,
                    "adapter_root", return_value=adapter), \
                    mock.patch.object(
                        SCAN_CANDIDATE_OVERLAY.base, "run") as run_mock:
                self.assert_candidate_check_error(
                    "patch digest mismatch",
                    SCAN_CANDIDATE_OVERLAY.patch_path)
                run_mock.assert_not_called()

    def test_candidate_build_attestation_binds_binary_and_patch_markers(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_candidate_attestation_") as directory:
            workspace = Path(directory)
            binary = workspace / "scan_planner_node"
            message_md5 = {
                message_type: ("%032x" % (index + 1))
                for index, message_type in enumerate(
                    SCAN_CANDIDATE_OVERLAY.AUTHORITY_MESSAGE_TYPES)
            }
            binary.write_bytes(
                b"ELF-test\0"
                + b"\0".join(
                    SCAN_CANDIDATE_OVERLAY.EXPECTED_BINARY_MARKERS
                    + tuple(digest.encode("ascii")
                            for digest in message_md5.values())))
            SCAN_CANDIDATE_OVERLAY.write_build_attestation(
                workspace, binary, message_md5)
            SCAN_CANDIDATE_OVERLAY.check_build_attestation(
                workspace, binary, message_md5)

            binary.write_bytes(
                b"ELF-test-missing-one-message-md5\0"
                + b"\0".join(
                    SCAN_CANDIDATE_OVERLAY.EXPECTED_BINARY_MARKERS
                    + tuple(digest.encode("ascii") for digest in
                            list(message_md5.values())[1:])))
            SCAN_CANDIDATE_OVERLAY.write_build_attestation(
                workspace, binary, message_md5)
            self.assert_candidate_check_error(
                "lacks current authority-message MD5",
                SCAN_CANDIDATE_OVERLAY.check_build_attestation,
                workspace, binary, message_md5)

            binary.write_bytes(
                b"ELF-test\0"
                + b"\0".join(
                    SCAN_CANDIDATE_OVERLAY.EXPECTED_BINARY_MARKERS
                    + tuple(digest.encode("ascii")
                            for digest in message_md5.values())))
            SCAN_CANDIDATE_OVERLAY.write_build_attestation(
                workspace, binary, message_md5)

            changed_md5 = dict(message_md5)
            changed_md5[
                SCAN_CANDIDATE_OVERLAY.AUTHORITY_MESSAGE_TYPES[0]
            ] = "f" * 32
            self.assert_candidate_check_error(
                "attestation or planner binary hash is stale",
                SCAN_CANDIDATE_OVERLAY.check_build_attestation,
                workspace, binary, changed_md5)

            binary.write_bytes(binary.read_bytes() + b"changed")
            self.assert_candidate_check_error(
                "attestation or planner binary hash is stale",
                SCAN_CANDIDATE_OVERLAY.check_build_attestation,
                workspace, binary, message_md5)

            binary.write_bytes(b"ELF-test-without-authority-markers")
            SCAN_CANDIDATE_OVERLAY.write_build_attestation(
                workspace, binary, message_md5)
            self.assert_candidate_check_error(
                "lacks audited authority-patch markers",
                SCAN_CANDIDATE_OVERLAY.check_build_attestation,
                workspace, binary, message_md5)

    def test_candidate_source_rejects_extra_changes_and_wrong_diff(self):
        with tempfile.TemporaryDirectory(
                prefix="scan_candidate_source_contract_") as directory:
            repository = Path(directory) / "SCAN-Planner"
            repository.mkdir()

            def git_output(_repository, *args):
                command = tuple(args)
                responses = {
                    ("rev-parse", "--is-inside-work-tree"): "true",
                    ("rev-parse", "--show-toplevel"):
                        str(repository.resolve()),
                    ("rev-parse", "HEAD"):
                        SCAN_CANDIDATE_OVERLAY.base.EXPECTED_COMMIT,
                    ("remote", "get-url", "origin"):
                        SCAN_CANDIDATE_OVERLAY.base.EXPECTED_REPOSITORY,
                    ("submodule", "status"): "",
                }
                if command not in responses:
                    raise AssertionError("unexpected git query: %r" % (command,))
                return responses[command]

            with mock.patch.object(
                    SCAN_CANDIDATE_OVERLAY.base, "git_output",
                    side_effect=git_output), \
                    mock.patch.object(
                        SCAN_CANDIDATE_OVERLAY,
                        "git_bytes",
                        return_value=b"?? unexpected.txt\n") as diff_mock:
                self.assert_candidate_check_error(
                    "differs outside the audited patch",
                    SCAN_CANDIDATE_OVERLAY.validate_patched_repository,
                    repository)
                diff_mock.assert_called_once_with(
                    repository, "status", "--porcelain=v1",
                    "--untracked-files=all")

            expected_status = "\n".join(
                " M " + name
                for name in SCAN_CANDIDATE_OVERLAY.EXPECTED_CHANGED_FILES)

            def exact_bytes(_repository, *args):
                command = tuple(args)
                if command == (
                        "status", "--porcelain=v1", "--untracked-files=all"):
                    # Preserve the leading porcelain status column on the
                    # first line; stripping it was a real prepare-time bug.
                    return (expected_status + "\n").encode("utf-8")
                if command == (
                        "diff", "--binary", "--no-ext-diff",
                        "--src-prefix=a/", "--dst-prefix=b/"):
                    return b"different patch bytes\n"
                raise AssertionError("unexpected git bytes: %r" % (command,))

            with mock.patch.object(
                    SCAN_CANDIDATE_OVERLAY.base, "git_output",
                    side_effect=git_output), \
                    mock.patch.object(
                        SCAN_CANDIDATE_OVERLAY, "git_bytes",
                        side_effect=exact_bytes), \
                    mock.patch.object(
                        SCAN_CANDIDATE_OVERLAY.base, "run") as run_mock:
                self.assert_candidate_check_error(
                    "not byte-identical",
                    SCAN_CANDIDATE_OVERLAY.validate_patched_repository,
                    repository)
                run_mock.assert_not_called()

    def test_unified_workspace_path_is_dedicated_and_absolute(self):
        with self.assertRaisesRegex(SCAN_OVERLAY.CheckError, "absolute path"):
            SCAN_UNIFIED_WORKSPACE.workspace_path(
                "relative/follow_unified_ws", must_exist=False)
        with self.assertRaisesRegex(
                SCAN_OVERLAY.CheckError, "basename must be exactly"):
            SCAN_UNIFIED_WORKSPACE.workspace_path(
                "/tmp/follow_ws", must_exist=False)
        self.assertEqual(
            SCAN_UNIFIED_WORKSPACE.workspace_path(
                "/tmp/follow_unified_ws", must_exist=False),
            Path("/tmp/follow_unified_ws"))

    def test_unified_bringup_is_default_off_and_isolated(self):
        bringup = PACKAGE_ROOT.parent / "hand_up_follow_scan_bringup"
        manifest = ET.parse(str(bringup / "package.xml")).getroot()
        dependencies = {
            (item.text or "").strip() for item in manifest
            if item.tag.endswith("depend")}
        self.assertTrue({
            "hand_up_follow", "hand_up_follow_scan_adapter", "scan_planner",
        }.issubset(dependencies))

        shadow = ET.parse(str(
            bringup / "launch" /
            "visual_range_scan_shadow_full.launch")).getroot()
        candidate_launch = ET.parse(str(
            bringup / "launch" /
            "visual_range_scan_candidate_full.launch")).getroot()
        for root in (shadow, candidate_launch):
            arguments = {
                item.get("name"): item.get("default")
                for item in root.findall("arg")}
            self.assertEqual(arguments.get("enabled"), "false")
            groups = root.findall("group")
            self.assertEqual(len(groups), 1)
            self.assertEqual(groups[0].get("if"), "$(arg enabled)")
            self.assertFalse(root.findall("node"))

        shadow_files = {
            include.get("file") for include in shadow.findall(".//include")}
        self.assertTrue(any(
            item.endswith("/launch/scan_runtime.launch")
            for item in shadow_files))
        self.assertTrue(any(
            item.endswith("/launch/visual_range_scan_shadow.launch")
            for item in shadow_files))
        candidate_files = {
            include.get("file")
            for include in candidate_launch.findall(".//include")}
        self.assertTrue(any(
            item.endswith("/launch/scan_candidate_runtime.launch")
            for item in candidate_files))
        self.assertTrue(any(
            item.endswith("/launch/visual_range_scan_candidate.launch")
            for item in candidate_files))

    def test_unified_static_gate_is_read_only(self):
        with mock.patch.object(SCAN_OVERLAY, "run") as run_mock, \
                mock.patch.object(
                    SCAN_UNIFIED_WORKSPACE.subprocess,
                    "run") as process_mock:
            SCAN_UNIFIED_WORKSPACE.static_check()
            run_mock.assert_not_called()
            process_mock.assert_not_called()


if __name__ == "__main__":
    rostest.rosrun(
        "hand_up_follow_scan_adapter", "scan_overlay_contract",
        ScanOverlayContractTest)
