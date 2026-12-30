"""Check declared interfaces from the trial sandbox before starting its agent.

The resolved config supplies the same port names used in machine.yaml.
Simulation checks also verify the bridge's clock and gripper absence.
An external real graph may contain interfaces beyond the profile's index.
These checks validate selected apparatus properties, not task success or
physical safety. Interactive startup separately waits for graph visibility.

Leaf: no openrua imports; the agent and container name are explicit inputs.
"""

from __future__ import annotations

import json
import shlex
import subprocess
from pathlib import Path

# Per-check ceiling for the ROS topic/action/flow probes. A ceiling, not
# a settle time: `topic echo --once` returns the instant the first
# message lands, so a healthy bring-up pays nothing; the timeout only
# bounds a slow one. 60 s covers a bimanual bring-up under heavy host
# load, where two arm controllers and doubled TF take longer to publish
# their first message.
_CHECK_TIMEOUT_S = 60


def _action_list() -> str:
    """Use ROS's list verb with direct discovery on both supported distros.

    The action CLI does not expose --no-daemon on Humble or Jazzy, but
    its native verb passes that setting to NodeStrategy.
    """
    code = ('from argparse import Namespace; '
            'from ros2action.verb.list import ListVerb; '
            'raise SystemExit(ListVerb().main(args=Namespace('
            'no_daemon=True, show_types=True, count_actions=False)))')
    return 'python3 -c ' + shlex.quote(code)


def _arrives(topic: str) -> str:
    """A snippet passing once ``topic`` delivers a message. A topic the
    sandbox has not discovered yet makes ``ros2 topic echo`` give up at
    once, and a real robot's graph is found over the network a moment
    after the sandbox starts (a simulated one is waited for through
    /clock first): so it is asked again until it answers, within the
    ceiling."""
    return (f"timeout {_CHECK_TIMEOUT_S} bash -c 'until ros2 topic echo --no-daemon --once {topic} "
            ">/dev/null 2>&1; do sleep 1; done'")


def _motion_check(machine: dict) -> tuple[tuple[str, ...], str] | None:
    """One sandbox process reports every declared action and joint group."""
    groups, actions = {}, {}
    arms = machine.get("arms", [])
    labels = [arm.get("label", "") for arm in arms]
    if len(set(labels)) != len(labels):
        raise ValueError("Give each arm a distinct label in the robot configuration.")
    if machine.get("base") or any(a.get("joints") or a.get("gripper") for a in arms):
        groups["joint_states_flow"] = []
    for arm in arms:
        suffix = f"_{arm['label']}" if arm.get("label") else ""
        if arm.get("joints"):
            groups["joint_names_match_manual" + suffix] = arm["joints"]
        joint = (arm.get("gripper") or {}).get("joint")
        if joint:
            groups["gripper_joint_reported" + suffix] = [joint]
        for kind in ("trajectory", "gripper"):
            port = arm.get("ports", {}).get(kind)
            if port:
                actions[kind + "_action" + suffix] = (kind, port)
    if not (groups or actions):
        return None
    params = json.dumps(dict(groups=groups, actions=actions, timeout=_CHECK_TIMEOUT_S))
    script = Path(__file__).with_name("check_motion.py").read_text()
    # Bound startup and shutdown inside the sandbox too. Killing the host
    # docker client alone can leave the ROS process running.
    command = shlex.join(["timeout", "-k", "2", str(_CHECK_TIMEOUT_S + 5),
                          "python3", "-I", "-c", script, params])
    return (*groups, *actions), command


def build_checks(
    cfg: dict, agent, *, materials_root: str = '/workspace',
) -> list[tuple[str | tuple[str, ...], str]]:
    """Pair each command with its check name or the names in its JSON report."""
    m = cfg.get("machine", {})
    ports = m.get("ports", {})
    checks = [
        # The workspace docs say ROS is sourced in every shell, /bin/sh
        # included.
        ("shell_sh_provisioned", "sh -c 'command -v ros2'"),
        # The agent's credentials are mounted readably, and the sandbox
        # CLI is the version the manifest pins. Both commands are the
        # agent's own knowledge; either is None for an agent without
        # that arrangement, and a None check is not minted.
        *(c for c in (agent.credentials_check(), agent.sandbox_cli_check()) if c),
    ]
    simulated = m.get("backend", {}).get("kind") == "sim"
    if simulated:
        checks.append(("clock_topic",
                       f"timeout {_CHECK_TIMEOUT_S} bash -c "
                       "'until ros2 topic list --no-daemon | grep -qx /clock; do sleep 1; done'"))
    motion = _motion_check(m)
    if motion:
        checks.append(motion)
    # Declared frames are a promise: the pixel-to-world tool needs the
    # camera/world transform as much as depth and intrinsics, so the
    # transform stream is asserted, not assumed.
    if m.get("frames"):
        checks.append(("tf_flow", _arrives("/tf")))
    # Per-arm checks over the normalized view (normalize_arms wrote
    # machine.arms into the resolved config); a single-arm machine has
    # one unlabeled arm and mints the unsuffixed check names.
    for arm in m.get("arms", []):
        sfx = f"_{arm['label']}" if arm.get("label") else ""
        aports = arm.get("ports", {})
        if aports.get("twist"):
            checks.append((f"twist_subscribed{sfx}",
                           f"timeout {_CHECK_TIMEOUT_S} bash -c \"ros2 topic info --no-daemon "
                           f"'{aports['twist']}'"
                           f" | grep -q 'Subscription count: [1-9]'\""))
        if aports.get("wrench"):
            checks.append((f"wrench_flow{sfx}",
                           f"timeout {_CHECK_TIMEOUT_S} ros2 topic echo --no-daemon --once "
                           f"'{aports['wrench']}'"))
    if simulated and not any(a.get("ports", {}).get("gripper") for a in m.get("arms", [])):
        # A scene that removed the gripper must not still serve one: no
        # GripperCommand action at all, whatever its name.
        command = (f"actions=$({_action_list()}) && "
                   "! printf '%s\\n' \"$actions\" | grep -Fq 'control_msgs/action/GripperCommand'")
        checks.append(("gripper_absent",
                       f"timeout {_CHECK_TIMEOUT_S} bash -c {shlex.quote(command)}"))
    if ports.get("base_twist"):
        checks.append(("base_twist_subscribed",
                       f"timeout {_CHECK_TIMEOUT_S} bash -c \"ros2 topic info --no-daemon "
                       f"'{ports['base_twist']}' | grep -q "
                       f"'Subscription count: [1-9]'\""))
    if ports.get("odom"):
        checks.append(("odom_flow",
                       f"timeout {_CHECK_TIMEOUT_S} ros2 topic echo --no-daemon --once '{ports['odom']}'"))
    # Cameras: every declared camera's streams must deliver (the
    # pixel-to-world tool dies without depth and intrinsics); a scene
    # that decides its cameras (list: null) must deliver at least one,
    # found by its type's topic pattern. [] declares none.
    cams = m.get("cameras", {})
    types = cams.get("types") or {}
    entries = cams.get("list")
    if entries is None and types.get("openrua-sim"):
        t = types["openrua-sim"]["topics"]
        color, depth, info = (t[k].split("{name}")[-1] for k in ("color", "depth", "info"))
        checks.append(("camera_frame_flow",
                       f"timeout 60 bash -c 'cam=$(ros2 topic list --no-daemon | grep -m1 {color}$) && "
                       "[ -n \"$cam\" ] && ros2 topic echo --no-daemon --once \"$cam\" >/dev/null'"))
        checks.append(("camera_depth_intrinsics_flow",
                       f"timeout 60 bash -c 'cam=$(ros2 topic list --no-daemon | grep -m1 {color}$) && "
                       f"[ -n \"$cam\" ] && base=${{cam%{color}}} && "
                       f"ros2 topic echo --no-daemon --once \"$base{depth}\" >/dev/null && "
                       f"ros2 topic echo --no-daemon --once \"$base{info}\" >/dev/null'"))
    cameras = {}
    for e in entries or []:
        e = {"name": e, "type": "openrua-sim"} if isinstance(e, str) else e
        topics = {**types[e["type"]]["topics"], **(e.get("topics") or {})}
        key = f"camera_flow_{e['name']}"
        if key in cameras:
            raise ValueError(f"Duplicate camera name: {e['name']}")
        cameras[key] = {k: topics[k].replace("{name}", e["name"])
                        for k in ("color", "depth", "info") if topics.get(k)}
    if cameras:
        script = Path(__file__).with_name("check_cameras.py").read_text()
        command = shlex.join(["timeout", "-k", "2", str(_CHECK_TIMEOUT_S + 5),
                              "python3", "-I", "-c", script, "--report", json.dumps(cameras),
                              "--timeout", str(_CHECK_TIMEOUT_S)])
        checks.append((tuple(cameras), command))
    # The workspace tools must actually run: import each tool module
    # (all carry __main__ guards, so an import checks dependencies and
    # syntax without side effects).
    if m.get("workspace_template"):
        # cam_snap defers its ROS and image imports until after --help.
        if entries or (entries is None and types):
            checks.append(("camera_dependencies",
                           "timeout 60 python3 -c 'import cv2, cv_bridge, sensor_msgs.msg, rclpy.qos, yaml'"))
        code = ('import glob, importlib.util as u; '
                f'fs = glob.glob({(materials_root + "/tools/*/*.py")!r}); '
                "assert fs, 'no tools in robot materials'; "
                "[(s := u.spec_from_file_location('tool_smoke', f))"
                '.loader.exec_module(u.module_from_spec(s)) for f in fs]')
        checks.append(("workspace_tools_importable", f'timeout 60 python3 -c {shlex.quote(code)}'))
    if m.get("planning", {}).get("moveit"):
        ik = m["planning"].get("ik_service", "/compute_ik")
        # The service must answer, not merely be listed.
        checks.append(("moveit_ik_answers",
                       f"timeout 45 ros2 service call '{ik}' "
                       f"moveit_msgs/srv/GetPositionIK '{{}}'"))
    return checks


def run_preflight(cfg: dict, sandbox_name: str, agent,
                 timeout_s: float | None = None, *, materials_root: str = '/workspace') -> dict:
    """Return individual verdicts and failure reasons from the sandbox."""
    # Motion and named cameras each get one shared deadline per group.
    checks = build_checks(cfg, agent, materials_root=materials_root)
    if timeout_s is None:
        timeout_s = len(checks) * _CHECK_TIMEOUT_S + 60.0
    lines = ["set -u"]
    for name, snippet in checks:
        if isinstance(name, tuple):
            lines.append(f"(\n{snippet}\n) || exit $?")
        else:
            lines.append(f"if (\n{snippet}\n) >/dev/null 2>&1; then echo OK; else echo FAIL; fi")
    try:
        r = subprocess.run(
            ["docker", "exec", sandbox_name, "bash", "-c", "\n".join(lines)],
            capture_output=True, text=True, timeout=timeout_s,
        )
    except subprocess.TimeoutExpired:
        return _script_failure(f"Sandbox checks timed out after {timeout_s:g} seconds")
    output = r.stdout.splitlines()
    if r.returncode:
        if r.returncode in (124, 137):
            return _script_failure(r.stderr.strip() + "\nThe ROS check exceeded its time limit or was killed")
        return _script_failure(f"Sandbox checks exited with status {r.returncode}\n" + r.stderr.strip())
    if len(output) != len(checks):
        return _script_failure("The sandbox returned an incomplete preflight report")

    results, details = [], {}
    for (name, _), line in zip(checks, output):
        if isinstance(name, str):
            if line not in ("OK", "FAIL"):
                return _script_failure("Unexpected output from the sandbox checks")
            results.append((name, line == "OK"))
            continue
        try:
            report = json.loads(line)
        except ValueError:
            report = None
        if (not isinstance(report, dict) or report.keys() != set(name)
                or any(v is not None and not isinstance(v, str) for v in report.values())):
            return _script_failure("The ROS check returned an incomplete or invalid report")
        for key in name:
            results.append((key, report[key] is None))
            if report[key]:
                details[key] = report[key]
    failed = [name for name, passed in results if not passed]
    return {"ok": not failed, "checks": results, "failed": failed, "details": details}


def _script_failure(reason):
    return {"ok": False, "checks": [], "failed": ["preflight_script_did_not_run"],
            "details": {"preflight_script_did_not_run": reason.strip()}}


def failure_summary(verdict):
    """Explain failures in both the connection check and the trial record."""
    details = verdict.get("details", {})
    reasons = (details.get(name, name).splitlines()[-1] for name in verdict["failed"])
    return ". ".join(dict.fromkeys(reasons))
