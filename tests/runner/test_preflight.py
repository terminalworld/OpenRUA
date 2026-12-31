"""Preflight generation contract: the gate is GENERATED from the assembly
config. Declared ports mint positive checks; simulator-specific expectations
stay in simulated trials. A regression that silently drops a check
would otherwise pass every trial unnoticed.
"""

from __future__ import annotations

import pytest

from openrua.config import load_config

from openrua.runner.preflight import build_checks


class _Agent:
    def credentials_check(self):
        return ("credentials_readable", "true")

    def sandbox_cli_check(self):
        return ("sandbox_cli_matches_pin", "true")


def _names(cfg):
    # The checks read the normalized resolved config, like the runner.
    # Deep copy first: normalize mutates, and the fixtures are shared.
    import copy

    from openrua.config import normalize_arms
    view = normalize_arms(copy.deepcopy(cfg))
    return {name: snippet for names, snippet in build_checks(view, _Agent())
            for name in ((names,) if isinstance(names, str) else names)}


def _camera_types() -> dict:
    """The camera types the loader resolves: the bridge's own, and a
    real camera named by path."""
    import yaml
    from openrua.config import paths
    sim = yaml.safe_load(paths.find("cameras", "openrua-sim").read_text())
    d405 = {"model": "Intel RealSense D405",
            "topics": {"color": "/{name}/color/image_raw", "info": "/{name}/color/camera_info",
                       "depth": "/{name}/aligned_depth_to_color/image_raw"},
            "depth": {"encoding": "16UC1", "aligned_to_color": True}}
    return {"openrua-sim": sim, "./d405.yaml": d405}


_ARM_CFG = {"machine": {
    "backend": {"kind": "sim"},
    "cameras": {"types": _camera_types()},
    "ports": {"trajectory": "/panda_arm_controller/follow_joint_trajectory",
              "twist": "/servo_node/delta_twist_cmds",
              "gripper": "/franka_gripper/gripper_action",
              "wrench": "/franka_robot_state_broadcaster/external_wrench"},
    "arm": {"joints": ["panda_joint1", "panda_joint2"]},
    "frames": {"world": "world", "base": "panda_link0"},
    "workspace_template": "workspace",
    "planning": {"moveit": True, "ik_service": "/compute_ik"},
}}


def test_every_promised_port_mints_its_check():
    checks = _names(_ARM_CFG)
    for expected in ("shell_sh_provisioned", "credentials_readable",
                     "sandbox_cli_matches_pin", "clock_topic",
                     "joint_states_flow", "joint_names_match_manual",
                     "tf_flow", "trajectory_action", "twist_subscribed",
                     "gripper_action", "wrench_flow", "camera_frame_flow",
                     "camera_depth_intrinsics_flow",
                     "workspace_tools_importable", "moveit_ik_answers"):
        assert expected in checks, expected
    # Check the complete group, including the last joint.
    assert "panda_joint1" in checks["joint_names_match_manual"]
    assert "panda_joint2" in checks["joint_names_match_manual"]
    assert "/compute_ik" in checks["moveit_ik_answers"]


def test_replay_skips_only_the_login_check():
    trial = dict(build_checks(_ARM_CFG, _Agent()))
    trial.pop('credentials_readable')
    assert dict(build_checks(_ARM_CFG, _Agent(), check_credentials=False)) == trial


def test_project_skips_only_the_import_of_packaged_programs():
    trial = dict(build_checks(_ARM_CFG, _Agent()))
    trial.pop('workspace_tools_importable')
    assert dict(build_checks(_ARM_CFG, _Agent(), check_template_tools=False)) == trial


def test_tool_probe_checks_the_seeded_trial_workspace(tmp_path):
    import subprocess
    root = tmp_path / "robot's current materials"
    tool = root / 'tools/perception/check.py'
    tool.parent.mkdir(parents=True)
    tool.write_text('VALUE = 1\n')
    checks = dict(build_checks(_ARM_CFG, _Agent(), check_template_tools=True))
    assert 'cv_bridge' in checks['camera_dependencies']
    command = checks['workspace_tools_importable']
    assert subprocess.run(['bash', '-c', command], cwd=root, capture_output=True).returncode == 0
    tool.write_text('raise RuntimeError("dependency unavailable")\n')
    assert subprocess.run(['bash', '-c', command], cwd=root, capture_output=True).returncode != 0


def test_absent_gripper_mints_the_negative_check():
    cfg = {"machine": {**_ARM_CFG["machine"],
                       "ports": {k: v for k, v in
                                 _ARM_CFG["machine"]["ports"].items()
                                 if k != "gripper"}}}
    checks = _names(cfg)
    assert "gripper_absent" in checks and "gripper_action" not in checks


def test_mobile_base_ports_mint_their_checks():
    cfg = {"machine": {**_ARM_CFG["machine"],
                       "ports": {**_ARM_CFG["machine"]["ports"],
                                 "base_twist": "/cmd_vel", "odom": "/odom"}}}
    checks = _names(cfg)
    assert "base_twist_subscribed" in checks and "odom_flow" in checks


def test_unpromised_capabilities_mint_no_check():
    checks = _names({"machine": {"ports": {}}})
    for absent in ("tf_flow", "joint_names_match_manual",
                   "workspace_tools_importable", "moveit_ik_answers",
                   "trajectory_action", "wrench_flow"):
        assert absent not in checks, absent


def test_benchmark_configs_generate_a_full_gate():
    # The shipped resolved configs must all mint the baseline plus their
    # own promised capabilities (drift guard between configs and gate).
    from pathlib import Path

    import yaml
    for bench in ("libero_pro", "capbench", "robocasa365"):
        cfg = load_config(Path(__file__).resolve().parents[2] / "openrua" / "configs" /
                          "benchmarks" / f"{bench}.yaml")
        checks = _names(cfg)
        for expected in ("clock_topic", "joint_states_flow",
                         "joint_names_match_manual", "tf_flow",
                         "trajectory_action"):
            assert expected in checks, (bench, expected)
        # a scene that decides its cameras is checked by pattern, a
        # declared list camera by camera
        assert "camera_frame_flow" in checks or any(
            c.startswith("camera_flow_") for c in checks), bench


def test_twoarm_view_mints_per_arm_checks():
    from pathlib import Path

    import yaml

    from openrua.runner.preflight import build_checks
    from openrua.config import apply_suite_overrides, normalize_arms

    class _A:
        def credentials_check(self):
            return ("credentials_readable", "true")

        def sandbox_cli_check(self):
            return ("sandbox_cli_matches_pin", "true")

    cfg = load_config(Path(__file__).resolve().parents[2] / "openrua" / "configs" /
                          "benchmarks" / "capbench.yaml")
    apply_suite_overrides(cfg, "capbench_twoarm_lift")
    normalize_arms(cfg)
    commands = build_checks(cfg, _A())
    grouped = [names for names, _ in commands if isinstance(names, tuple)]
    assert len(grouped) == 2
    assert "joint_states_flow" in grouped[0]
    assert grouped[1] == ("camera_frame_flow", "camera_depth_intrinsics_flow")
    names = _names(cfg)
    for side in ("left", "right"):
        assert f"trajectory_action_{side}" in names
        assert f"gripper_action_{side}" in names
        assert f"twist_subscribed_{side}" in names
        assert f"joint_names_match_manual_{side}" in names
    assert "moveit_ik_answers" not in names   # planner not promised
    assert "gripper_absent" not in names      # both arms have grippers


def test_flow_checks_carry_the_raised_ceiling():
    # Bimanual joint_states_flow/tf_flow take longer than 30 s to first
    # publish under heavy host load; the per-check ceiling is 60 s.
    # Guard against a silent revert (a lower ceiling would re-open the race
    # without changing any test that only counts check NAMES).
    from openrua.runner.preflight import _CHECK_TIMEOUT_S
    assert _CHECK_TIMEOUT_S >= 60
    checks = _names(_ARM_CFG)
    assert f"timeout {_CHECK_TIMEOUT_S} " in checks["tf_flow"]
    assert f'"timeout": {_CHECK_TIMEOUT_S}' in checks["joint_states_flow"]
    assert "timeout -k" in checks["joint_states_flow"]


def test_sandbox_timeout_reports_a_failure(monkeypatch):
    import subprocess
    from openrua.runner import preflight

    def timeout(argv, **kwargs):
        raise subprocess.TimeoutExpired(argv, kwargs["timeout"])

    monkeypatch.setattr(preflight.subprocess, "run", timeout)
    result = preflight.run_preflight({}, "sandbox", _Agent(), timeout_s=3)
    assert not result["ok"]
    assert "timed out after 3 seconds" in preflight.failure_summary(result)


def test_real_gate_does_not_require_a_simulation_clock():
    cfg = {"machine": {**_ARM_CFG["machine"], "backend": {"kind": "real"}}}
    checks = _names(cfg)
    assert "clock_topic" not in checks
    for name in ("trajectory_action", "wrench_flow", "joint_states_flow",
                 "joint_names_match_manual", "workspace_tools_importable"):
        assert name in checks


def test_real_gate_does_not_forbid_an_unlisted_gripper():
    cfg = {"machine": {**_ARM_CFG["machine"], "backend": {"kind": "real"},
                       "ports": {"trajectory": "/driver/follow_joint_trajectory"}}}
    checks = _names(cfg)
    assert "gripper_absent" not in checks
    assert "trajectory_action" in checks


@pytest.mark.parametrize("cameras", [None, []])
def test_camera_declaration_agrees_with_workspace_and_gate(tmp_path, cameras):
    # null: the scene decides its cameras, found by the type's pattern;
    # []: none declared, so neither the manifest nor the gate mentions one.
    import yaml
    from openrua.sandbox.workspace import write_machine_manifest
    cfg = {"machine": {"backend": {"kind": "sim"},
                       "cameras": {"list": cameras, "types": _camera_types()}}}
    target = tmp_path / "machine.yaml"
    write_machine_manifest(cfg, target)
    sensor_kinds = {entry["kind"] for entry in yaml.safe_load(target.read_text())["sensors"]}
    checks = _names(cfg)
    expected = cameras is None
    assert ("camera_set" in sensor_kinds) == expected
    assert ("camera_frame_flow" in checks) == expected
    assert ("camera_depth_intrinsics_flow" in checks) == expected


def test_each_declared_camera_is_checked_on_its_own_topics(tmp_path):
    import yaml
    from openrua.sandbox.workspace import write_machine_manifest
    cfg = {"machine": {"backend": {"kind": "real"}, "cameras": {
        "list": [{"name": "d405", "type": "./d405.yaml", "mount": "fixed"}],
        "types": _camera_types()}}}
    write_machine_manifest(cfg, tmp_path / "machine.yaml")
    cam = next(e for e in yaml.safe_load((tmp_path / "machine.yaml").read_text())["sensors"]
               if e["kind"] == "camera")
    assert cam["depth"] == "/d405/aligned_depth_to_color/image_raw"
    assert (cam["depth_encoding"], cam["mount"]) == ("16UC1", "fixed")
    check = _names(cfg)["camera_flow_d405"]
    assert "/d405/aligned_depth_to_color/image_raw" in check
    assert "/d405/color/camera_info" in check


def _write_action_verb(folder, current, stale, exit_code=0):
    """A native verb stand-in with distinct direct and cached graphs."""
    import json

    package = folder / 'ros2action'
    verb = package / 'verb'
    verb.mkdir(parents=True)
    (package / '__init__.py').touch()
    (verb / '__init__.py').touch()
    (folder / 'graph.json').write_text(json.dumps({
        'current': current, 'stale': stale, 'exit_code': exit_code}))
    (verb / 'list.py').write_text('''
import json
from pathlib import Path

class ListVerb:
    def main(self, *, args):
        data = json.loads(Path('graph.json').read_text())
        actions = data['current' if args.no_daemon else 'stale']
        for name, kind in actions.items():
            print(f'{name} [{kind}]' if args.show_types else name)
        return data['exit_code']
''')


@pytest.mark.parametrize('present', [False, True])
@pytest.mark.parametrize('exit_code', [0, 7])
def test_absent_gripper_requires_a_successful_current_graph_query(tmp_path, present, exit_code):
    import subprocess

    actions = {'/hand/gripper_cmd': 'control_msgs/action/GripperCommand'}
    _write_action_verb(tmp_path, actions if present else {},
                       {} if present else actions, exit_code)
    command = _names({'machine': {'backend': {'kind': 'sim'}}})['gripper_absent']
    result = subprocess.run(['bash', '-c', command], cwd=tmp_path,
                            capture_output=True, text=True, timeout=10)
    assert (result.returncode == 0) == (not present and exit_code == 0), result.stderr


def test_every_topic_check_bypasses_a_daemon_from_another_connection():
    import re

    configs = [_ARM_CFG, {'machine': {
        **_ARM_CFG['machine'], 'backend': {'kind': 'real'},
        'ports': {**_ARM_CFG['machine']['ports'], 'base_twist': '/cmd_vel', 'odom': '/odom'},
        'arm': {'joints': ['panda_joint1'], 'gripper': {'joint': 'finger'}},
        'cameras': {'types': _camera_types(), 'list': [{'name': 'd405', 'type': './d405.yaml'}]},
    }}]
    for cfg in configs:
        for name, command in _names(cfg).items():
            assert not re.search(r'ros2 topic (?:echo|list|info)(?! --no-daemon)', command), name


@pytest.mark.parametrize("report,expected", [
    ('echo \'{"gripper_action":null}\'', None),
    ('echo \'{"gripper_action":"No server at /hand"}\'', "No server at /hand"),
    ("echo '{}'", "incomplete"),
    ("echo invalid", "invalid"),
    ("echo diagnostics >&2 && echo fail >&2 && false", "fail"),
    ("(exit 137)", "time limit"),
    ("(exit 124)", "time limit"),
    ("true", "incomplete"),
    ('(echo \'{"gripper_action":null}\' && exit 1)', "status 1"),
])
def test_preflight_requires_the_whole_report(monkeypatch, report, expected):
    import subprocess
    from openrua.runner import preflight

    run = subprocess.run

    def local(argv, **kwargs):
        assert argv[:5] == ["docker", "exec", "sandbox", "bash", "-c"]
        return run(argv[3:], **kwargs)

    monkeypatch.setattr(preflight.subprocess, "run", local)
    monkeypatch.setattr(preflight, "build_checks", lambda *a, **kw: [
        ("ordinary", "echo version && true # plugin"), (("gripper_action",), report)])
    result = preflight.run_preflight({}, "sandbox", _Agent())
    assert result["ok"] == (expected is None)
    if expected:
        assert expected in preflight.failure_summary(result)
    else:
        assert result["checks"][-1] == ("gripper_action", True)


def test_duplicate_arm_labels_cannot_overwrite_checks():
    with pytest.raises(ValueError, match="distinct label"):
        _names({"machine": {"arms": [{"label": "left"}, {"label": "left"}]}})


def test_action_only_and_base_only_require_different_checks():
    action = _names({"machine": {"ports": {"trajectory": "/arm"}}})
    assert "trajectory_action" in action and "joint_states_flow" not in action
    base = _names({"machine": {"base": {"type": "mobile"}}})
    assert "joint_states_flow" in base and "trajectory_action" not in base


def test_missing_stream_is_explained_once():
    from openrua.runner.preflight import failure_summary
    reason = "No messages received on /joint_states"
    names = ["joint_states_flow", "joint_names_match_manual", "gripper_joint_reported"]
    assert failure_summary({"failed": names, "details": dict.fromkeys(names, reason)}) == reason


def test_sandbox_report_isolated_from_native_stdout():
    import json
    import shlex
    import subprocess
    import sys

    from openrua.runner import preflight

    keys, command = preflight._motion_check({"arms": [{"ports": {"trajectory": "/arm"}}]})
    argv = shlex.split(command)
    # Run the actual sandbox entry point with a noisy ROS implementation.
    argv[-2] = """
import os, sys
from types import SimpleNamespace
def init(args):
    os.write(1, b"Native startup message\\n")
def client(node, kind, port):
    assert port == "/arm"
    return SimpleNamespace(server_is_ready=lambda: True)
node = SimpleNamespace(destroy_node=lambda: None)
sys.modules["rclpy"] = SimpleNamespace(init=init, create_node=lambda name: node, shutdown=lambda: None)
sys.modules["rclpy.action"] = SimpleNamespace(ActionClient=client)
sys.modules["control_msgs.action"] = SimpleNamespace(FollowJointTrajectory=object, GripperCommand=object)
sys.modules["rclpy.qos"] = SimpleNamespace(qos_profile_sensor_data=object)
sys.modules["sensor_msgs.msg"] = SimpleNamespace(JointState=object)
""" + argv[-2]
    result = subprocess.run([sys.executable, *argv[argv.index("-I"):]],
                            capture_output=True, text=True, check=True, timeout=10)
    assert "Native startup message" in result.stderr
    assert json.loads(result.stdout) == dict.fromkeys(keys)
