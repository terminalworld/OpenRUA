"""Stopping a robot's motion: which action servers move it, and asking
each of them, from the sandbox, to cancel every goal it holds. Used when
a person interrupts the agent (a conversation's Esc) and when a run is
stopped (Ctrl-C during ``openrua exec`` or ``bench``)."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path


def motion_actions(machine: dict) -> list[str]:
    """The action servers the robot moves through: each arm's trajectory
    and gripper ports, and the motion planner's move action."""
    names: list[str] = []
    for arm in machine.get("arms") or []:
        for key in ("trajectory", "gripper"):
            port = (arm.get("ports") or {}).get(key)
            if port and port not in names:
                names.append(port)
    move = (machine.get("planning") or {}).get("move_action")
    if move and move not in names:
        names.append(move)
    return names


def request_cancellation(sandbox: str, actions: list[str], timeout_s: float = 10) -> dict[str, str]:
    """Ask in parallel from one ROS node. A lost response leaves the outcome unknown."""
    if not actions:
        return {}
    unknown = dict.fromkeys(actions, "unknown")
    script = Path(__file__).with_name("cancel_goals.py").read_text()
    try:
        result = subprocess.run(
            ["docker", "exec", "-i", sandbox, "bash", "-c", 'exec python3 -I - "$@"',
             "cancel", str(timeout_s), *actions], input=script, text=True,
            capture_output=True, timeout=timeout_s + 5)
        if result.returncode == 0:
            replies = json.loads(result.stdout.splitlines()[-1])
            return {a: replies.get(a, "unknown") for a in actions}
    except (OSError, subprocess.TimeoutExpired, ValueError, IndexError, AttributeError):
        pass
    return unknown


def cancel_motion(sandbox: str, actions: list[str], timeout_s: float = 10) -> dict[str, bool]:
    """The existing session interface reports which servers answered successfully."""
    return {a: status in ("accepted", "canceled", "no matching goals")
            for a, status in request_cancellation(sandbox, actions, timeout_s).items()}
