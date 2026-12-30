#!/usr/bin/env python3
"""Move the hand to a planning-frame pose through IK and one trajectory.

Usage: python3 tools/action/ik_move.py <x> <y> <z> <qx> <qy> <qz> <qw> \
           [seconds=4] [--at tcp|hand]
Pose targets machine.yaml frames.hand; --at tcp aims the fingertip point
instead, using machine.yaml hand.tcp_offset_m along the hand's +Z axis.
Coordinates are in machine.yaml planning.planning_frame, not necessarily
the world frame. IK failures
exit loudly with the MoveIt error code; no solution means NO MOTION
happened. Approach direction, grasp logic, verification stay yours.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml


def manifest(machine=None) -> dict:
    root = Path(__file__).resolve().parents[2]
    default = root / (".openrua/runtime/machine.yaml" if (root / ".openrua").is_dir() else "machine.yaml")
    return yaml.safe_load((machine or default).read_text())


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("x", "y", "z", "qx", "qy", "qz", "qw"):
        parser.add_argument(name, type=float)
    parser.add_argument("seconds", type=float, nargs="?", default=4.0,
                        help="trajectory duration in seconds (default: 4)")
    parser.add_argument("--at", choices=("tcp", "hand"), default="hand",
                        help="point to place at the target pose (default: hand)")
    parser.add_argument("--machine", type=Path, help="path to the machine manifest")
    return parser.parse_intermixed_args(argv)


def main(argv=None) -> None:
    args = parse_args(argv)
    x, y, z, qx, qy, qz, qw = (getattr(args, name)
                               for name in ("x", "y", "z", "qx", "qy", "qz", "qw"))
    seconds = args.seconds
    at_tcp = args.at == "tcp"

    m = manifest(args.machine)
    if not all(map(math.isfinite, (x, y, z, qx, qy, qz, qw))):
        raise SystemExit("pose must be finite")
    norm = math.hypot(qx, qy, qz, qw)
    if not math.isclose(norm, 1.0, abs_tol=1e-3):
        raise SystemExit("expected a unit quaternion, no motion sent")
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
    planning = m.get("planning", {})
    if not planning.get("group"):
        raise SystemExit("machine.yaml names no planning group (planning.group); "
                         "list the robot's groups with: ros2 param get /move_group "
                         "robot_description_semantic")
    if at_tcp:
        if (m.get("hand") or {}).get("tcp_offset_m") is None:
            raise SystemExit("--at tcp needs machine.yaml hand.tcp_offset_m, the hand "
                             "frame -> fingertip distance; without it, aim the hand")
        off = float(m["hand"]["tcp_offset_m"])
        # shift the target back along the hand's approach (+Z of the
        # hand frame, expressed in the planning frame via the quaternion)
        R = _quat_to_R(qx, qy, qz, qw)
        x, y, z = np.array([x, y, z]) - off * R[:, 2]

    from fjt_send import manifest_entry, move
    entry = manifest_entry(None, m)
    raise SystemExit(move(entry, seconds, lambda node, current: solve(
        node, m, entry["joints"], current, (x, y, z, qx, qy, qz, qw))))


def solve(node, m, joints, current, target):
    from moveit_msgs.srv import GetPositionIK
    from sensor_msgs.msg import JointState
    import rclpy

    x, y, z, qx, qy, qz, qw = target
    planning = m["planning"]
    cli = node.create_client(GetPositionIK, planning.get("ik_service",
                                                         "/compute_ik"))
    if not cli.wait_for_service(timeout_sec=10):
        raise SystemExit("IK service unavailable")
    req = GetPositionIK.Request()
    req.ik_request.group_name = planning["group"]
    req.ik_request.ik_link_name = m["frames"]["hand"]
    # an empty frame_id is the planner's model frame, machine.yaml
    # planning.planning_frame, the frame this tool's pose is given in
    req.ik_request.pose_stamped.header.frame_id = ""
    p = req.ik_request.pose_stamped.pose
    p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.x, p.orientation.y = qx, qy
    p.orientation.z, p.orientation.w = qz, qw
    # seed with the arm's joints only: the IK request is about the arm,
    # and some planners stall on joints outside the group
    seed = JointState()
    seed.name = joints
    seed.position = current
    req.ik_request.robot_state.joint_state = seed
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=60)
    res = fut.result()
    if res is None:
        raise SystemExit("IK service did not answer within 60s; no motion "
                         "sent (service load, not necessarily unreachable)")
    if res.error_code.val != 1:
        raise SystemExit(f"IK FAILED (error_code={res.error_code.val}) "
                         "; no motion sent")

    state = res.solution.joint_state
    sol = dict(zip(state.name, state.position))
    if len(sol) != len(state.name) or len(sol) != len(state.position) or not set(joints) <= sol.keys():
        raise SystemExit("invalid or incomplete IK solution, no motion sent")
    return [sol[j] for j in joints]


def _quat_to_R(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


if __name__ == "__main__":
    main()
