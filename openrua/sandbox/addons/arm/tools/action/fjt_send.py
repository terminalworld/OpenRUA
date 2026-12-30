#!/usr/bin/env python3
"""Send one joint-space trajectory goal, wait for the result, then read
where the arm actually is.

Usage: python3 tools/action/fjt_send.py <p1,p2,...,pN> <seconds> [--arm LABEL]
Joint names and action port come from machine.yaml (kind
joint_trajectory); N must match that entry's joint count. --arm picks the
arm on a multi-arm machine. On hardware this direct move requires verified
single_point settings. Exit zero requires a successful action and measured
arrival. A nonzero exit after sending does not mean the arm stayed still.
"""
import argparse
import math
import time
import re
import signal
import sys
from pathlib import Path

import yaml


def manifest_entry(arm: str | None, m=None, *, machine=None) -> dict:
    root = Path(__file__).resolve().parents[2]
    default = root / (".openrua/runtime/machine.yaml" if (root / ".openrua").is_dir() else "machine.yaml")
    if m is None:
        m = yaml.safe_load((machine or default).read_text())
    entries = [a for a in m["actuators"] if a["kind"] == "joint_trajectory"]
    if not entries:
        raise SystemExit("machine.yaml lists no joint_trajectory port")
    if arm is None and len(entries) > 1:
        raise SystemExit("this machine has several arms; pick one with --arm "
                         + "/".join(e.get("arm", "?") for e in entries))
    entry = next((e for e in entries if arm in (None, e.get("arm"))), None)
    if entry is None:
        raise SystemExit(f"no joint_trajectory port for arm {arm!r} (see machine.yaml)")
    if "simulation" in m:
        entry["simulation_tolerance"] = m["simulation"]["trajectory_goal_tolerance_rad"]
    return entry


def positional_last(argv: list[str]) -> list[str]:
    """Options first, then the positions and seconds after "--": a list
    that starts with a negative number (-0.5,0.2,...) reads to argparse
    as an option otherwise."""
    options, values, words = [], [], iter(argv)
    for word in words:
        if word in ("--arm", "--machine"):
            options += [word, next(words, "")]
        elif word.startswith("-") and not re.fullmatch(r"-[\d.][\d.,eE+-]*", word):
            options.append(word)
        else:
            values.append(word)
    return options + ["--"] + values


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("positions", help="comma-separated joint positions, radians")
    ap.add_argument("seconds", type=float, help="time to reach them")
    ap.add_argument("--arm", default=None, help="arm label on a multi-arm machine")
    ap.add_argument("--machine", type=Path, help="path to the machine manifest")
    args = ap.parse_args(positional_last(sys.argv[1:]))
    entry = manifest_entry(args.arm, machine=args.machine)
    joints = entry["joints"]
    positions = [float(x) for x in args.positions.split(",")]
    seconds = args.seconds
    if len(positions) != len(joints):
        raise SystemExit(f"need {len(joints)} positions ({joints}), "
                         f"got {len(positions)}")
    return move(entry, seconds, positions)


def read_joints(node, joints, *, hardware, timeout=3.0):
    """Require one complete observation acquired after this phase began."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    start = node.get_clock().now().nanoseconds
    sample = []

    def receive(msg):
        if hardware:
            stamp = msg.header.stamp
            ns = stamp.sec * 10**9 + stamp.nanosec
            if not start <= ns <= node.get_clock().now().nanoseconds or ns <= 0:
                return
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        values = dict(zip(msg.name, msg.position))
        if all(j in values and math.isfinite(values[j]) for j in joints):
            sample[:] = [values[j] for j in joints]

    sub = node.create_subscription(JointState, "/joint_states", receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + timeout
        while not sample:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
        return sample
    finally:
        node.destroy_subscription(sub)


def check_target(entry, current, positions, seconds):
    joints = entry["joints"]
    limits = entry.get("limits_rad", [])
    bounds = entry.get("single_point")
    if len(positions) != len(joints) or not all(map(math.isfinite, positions)):
        raise SystemExit("invalid joint target, no motion sent")
    if len(limits) != len(joints):
        raise SystemExit("need travel limits for every joint, no motion sent")
    for joint, (low, high), before, target in zip(joints, limits, current, positions):
        if not (math.isfinite(low) and math.isfinite(high) and low <= target <= high):
            raise SystemExit(f"{joint} target {target} outside [{low}, {high}], no motion sent")
        if bounds:
            delta = abs(target - before)
            if delta > bounds["max_delta_rad"] or delta / seconds > bounds["max_mean_speed_rad_s"]:
                raise SystemExit(f"{joint} change {delta:.4f} rad in {seconds:g}s exceeds "
                                 "project limits, no motion sent. Check the solution or plan a path.")


def move(entry, seconds, target):
    """Solve and dispatch on the same node, using a current start pose."""
    joints, action = entry["joints"], entry["port"]
    if not joints or len(set(joints)) != len(joints):
        raise SystemExit("need distinct joint names, no motion sent")
    if not math.isfinite(seconds) or not 1e-9 <= seconds < 2**31:
        raise SystemExit("invalid trajectory duration, no motion sent")
    hardware = "simulation_tolerance" not in entry
    if hardware:
        bounds = entry.get("single_point") or {}
        if bounds.get("interpolates") is not True or not all(
                type(bounds.get(k)) in (int, float) and math.isfinite(bounds[k]) and bounds[k] > 0
                for k in ("max_delta_rad", "max_mean_speed_rad_s", "goal_tolerance_rad")):
            raise SystemExit("No motion sent. Use the project's motion program or verify "
                             "interpolation and single_point limits in robot.yaml, then reconnect.")
        tolerance = bounds["goal_tolerance_rad"]
    else:
        tolerance = entry["simulation_tolerance"]
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node("fjt_send")
    handlers = {}
    try:
        client = ActionClient(node, FollowJointTrajectory, action)
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit(f"no action server at {action}")
        current = read_joints(node, joints, hardware=hardware)
        if current is None:
            raise SystemExit("no fresh complete /joint_states, no motion sent")
        positions = target(node, current) if callable(target) else target
        print(f"{action} joints={joints} start={current} target={positions} seconds={seconds}", flush=True)
        if hardware and callable(target):
            latest = read_joints(node, joints, hardware=True)
            if latest is None or max(abs(a - b) for a, b in zip(current, latest)) > tolerance:
                raise SystemExit("start pose changed or unavailable, no motion sent. Read the arm again.")
            current = latest
        check_target(entry, current, positions, seconds)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        pt = JointTrajectoryPoint(positions=positions)
        pt.time_from_start = Duration(sec=int(seconds),
                                      nanosec=int((seconds % 1) * 1e9))
        goal.trajectory.points = [pt]
        # A signal only sets a flag: the cancel request goes out from this
        # loop, which wakes often enough to see it.
        stop: list[int] = []
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.signal(sig, lambda signum, _frame: stop.append(signum))
        print("sending trajectory", flush=True)
        if stop:
            return 128 + stop[0]
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
        handle = send.result()
        if handle is None:
            print("trajectory acceptance unknown, check the arm before retrying", file=sys.stderr)
            return 1
        if not handle.accepted:
            print(f"trajectory goal rejected by {action}; no trajectory accepted", file=sys.stderr)
            return 1
        result = handle.get_result_async()
        deadline = time.monotonic() + seconds + 10 if hardware else math.inf
        while not result.done() and not stop and time.monotonic() < deadline:
            rclpy.spin_until_future_complete(node, result, timeout_sec=0.2)
        if stop or not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
            answer = cancel.result()
            print(("interrupted" if stop else "result timed out") + ": trajectory goal "
                  + ("cancellation accepted, motion unconfirmed" if answer is not None and answer.goals_canceling
                     else "cancel not confirmed; the arm may still be moving"), file=sys.stderr)
            return 128 + stop[0] if stop else 1
        outcome = result.result()
        if outcome is None:
            print(f"trajectory result unavailable from {action}; outcome unknown", file=sys.stderr)
            return 1
        code = outcome.result.error_code
        # What happened to the goal first: a goal canceled or aborted by
        # someone else is not "done", whatever its error code says.
        said = {GoalStatus.STATUS_SUCCEEDED: "controller succeeded", GoalStatus.STATUS_CANCELED: "canceled",
                GoalStatus.STATUS_ABORTED: "aborted"}.get(outcome.status, f"status {outcome.status}")
        print(f"{said} error_code={code}" + ("" if code == 0 else " (nonzero = tracking problem)"))
        # Where the arm is, by its own sensors.
        actual = read_joints(node, joints, hardware=hardware)
        if actual is None:
            print("arrival unknown: no fresh complete /joint_states", file=sys.stderr)
        else:
            gaps = [abs(a - b) for a, b in zip(actual, positions)]
            worst = gaps.index(max(gaps))
            print(f"actual={actual}, largest gap to target: {gaps[worst]:.4f} rad ({joints[worst]})")
        if outcome.status != GoalStatus.STATUS_SUCCEEDED or code != 0:
            print(f"trajectory failed: status={outcome.status} error_code={code} "
                  f"error_string={outcome.result.error_string}", file=sys.stderr)
            return 1
        if actual is None:
            return 1
        if not max(gaps) <= tolerance:
            print(f"target not reached within {tolerance:g} rad", file=sys.stderr)
            return 1
        print("arrival confirmed")
        return 0
    finally:
        for sig, previous in handlers.items():
            signal.signal(sig, previous)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
