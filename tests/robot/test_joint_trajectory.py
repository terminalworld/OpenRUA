"""The trajectory port checks every point before moving the arm."""

import asyncio
import runpy
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest


class Result:
    SUCCESSFUL = 0
    INVALID_GOAL = -1
    INVALID_JOINTS = -2
    GOAL_TOLERANCE_VIOLATED = -5


@pytest.fixture
def bridge(monkeypatch):
    callbacks = {}
    monkeypatch.setitem(sys.modules, "rclpy.action", NS(
        ActionServer=lambda node, kind, port, callback, **kw: callbacks.update({port: callback}),
        CancelResponse=NS(ACCEPT=1)))
    monkeypatch.setitem(sys.modules, "rclpy.task", NS(Future=asyncio.Future))
    monkeypatch.setitem(sys.modules, "control_msgs.action", NS(
        FollowJointTrajectory=NS(Result=Result), GripperCommand=object))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", NS(TwistStamped=object))
    ports = runpy.run_module("openrua.robot.sim.bridge.ros.controllers")["CommandPorts"]
    q = np.zeros(2)
    steps = []

    def step(dq):
        q[:] += dq
        steps.append(q.copy())

    engine = NS(control_dt=lambda: .05, joints=lambda: [("robot0_a", 0, 0), ("robot0_b", 1, 1)],
                bind_arms=lambda arms: None, has_gripper=lambda i: False, mobile=lambda: False,
                qpos=lambda: q, action=lambda i, dq, grips, base: dq, step=step)
    arm = {"joints": ["panda_a", "panda_b"], "hand_body": "hand", "ports": {"trajectory": "/move"}}
    machine = {"arms": [arm], "control": {"trajectory": {"settle_steps": 1}}}
    ports(None, engine, {"machine": machine}, on_step=lambda: None, sim=NS(submit=lambda job, wait: job()))

    def send(names, positions, nanosec=0):
        points = [NS(positions=p, time_from_start=NS(sec=0, nanosec=nanosec)) for p in positions]
        trajectory = NS(joint_names=names, points=points)
        goal = NS(request=NS(trajectory=trajectory), is_cancel_requested=False,
                  abort=lambda: outcomes.append("aborted"),
                  succeed=lambda: outcomes.append("succeeded"))
        return asyncio.run(callbacks["/move"](goal))

    outcomes = []
    return NS(send=send, steps=steps, outcomes=outcomes)


@pytest.mark.parametrize("names,positions,code,diagnostic", [
    (["panda_a"], [], Result.INVALID_GOAL, "point"),
    ([], [[]], Result.INVALID_JOINTS, "joint"),
    ([""], [[.1]], Result.INVALID_JOINTS, "empty"),
    (["panda_a", "panda_a"], [[.1, .1]], Result.INVALID_JOINTS, "duplicate"),
    (["other"], [[.1]], Result.INVALID_JOINTS, "other"),
    (["panda_a", "panda_b"], [[.1]], Result.INVALID_GOAL, "positions"),
    (["panda_a"], [[.1, .2]], Result.INVALID_GOAL, "positions"),
    (["panda_a"], [[.1], []], Result.INVALID_GOAL, "positions"),
    (["panda_a"], [[.1], [np.nan]], Result.INVALID_GOAL, "finite"),
    (["panda_a"], [[np.inf]], Result.INVALID_GOAL, "finite"),
    (["panda_a"], [[-np.inf]], Result.INVALID_GOAL, "finite"),
])
def test_invalid_goal_never_steps(bridge, names, positions, code, diagnostic):
    result = bridge.send(names, positions)
    assert not bridge.steps
    assert bridge.outcomes == ["aborted"]
    assert result.error_code == code
    assert diagnostic in result.error_string


def test_partial_trajectory_with_duplicate_timestamps(bridge):
    result = bridge.send(["panda_b"], [[.1], [.2]], nanosec=100_000_000)
    assert bridge.outcomes == ["succeeded"]
    assert result.error_code == Result.SUCCESSFUL
    np.testing.assert_allclose(bridge.steps[-1], [0., .2])
