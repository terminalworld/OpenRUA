"""Command ordering and cancellation on the simulator's paused clock."""

import runpy
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest


@pytest.fixture
def bridge(monkeypatch):
    callbacks, cancels = {}, {}

    def server(node, kind, port, callback, *, cancel_callback=None):
        callbacks[port] = callback
        cancels[port] = cancel_callback

    class Result(NS):
        SUCCESSFUL = 0
        GOAL_TOLERANCE_VIOLATED = -5

    monkeypatch.setitem(sys.modules, "rclpy.action", NS(
        ActionServer=server, CancelResponse=NS(ACCEPT=1)))
    monkeypatch.setitem(sys.modules, "control_msgs.action", NS(
        FollowJointTrajectory=NS(Result=Result), GripperCommand=NS(Result=NS)))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", NS(Twist=object, TwistStamped=object))
    ports = runpy.run_module("openrua.robot.sim.bridge.ros.controllers")["CommandPorts"]
    node = NS(create_subscription=lambda kind, port, callback, depth: callbacks.update({port: callback}))

    pending, steps = [], []

    def submit(job, wait):
        # Hold the base tick until the following gripper goal has queued.
        pending.append(job)
        if wait:
            while pending:
                result = pending.pop(0)()
            return result

    engine = NS(control_dt=lambda: .05, joints=lambda: [("robot0_joint1", 0, 0)],
                qpos=lambda: np.zeros(1),
                bind_arms=lambda arms: None, has_gripper=lambda i: True, mobile=lambda: True,
                action=lambda i, dq, grips, base: (base[0], grips[0]), step=steps.append)
    arm = {"joints": ["panda_joint1"], "hand_body": "hand",
           "ports": {"gripper": "/grip", "trajectory": "/move"},
           "gripper": {"open": .04, "closed": 0.}}
    machine = {"arms": [arm], "ports": {"base_twist": "/cmd_vel"},
               "control": {"gripper": {"settle_steps": 2}, "trajectory": {"settle_steps": 2}}}
    published = []
    ports(node, engine, {"machine": machine}, on_step=lambda: published.append(len(steps)),
          sim=NS(submit=submit))
    return NS(callbacks=callbacks, cancels=cancels, steps=steps, published=published)


def test_queued_moves_keep_their_gripper_state(bridge):
    callbacks = bridge.callbacks
    for position in (0., .04):
        callbacks["/cmd_vel"](NS(linear=NS(x=.1, y=0.), angular=NS(z=0.)))
        callbacks["/grip"](NS(request=NS(command=NS(position=position)),
                              is_cancel_requested=False, succeed=lambda: None))
    assert bridge.steps == [(.1, -1), (0, 1), (0, 1), (.1, 1), (0, -1), (0, -1)]


@pytest.mark.parametrize("port,after", [
    ("/grip", 0), ("/grip", 1), ("/move", 0), ("/move", 1), ("/move", 3),
])
def test_cancel_stops_queued_running_and_settling_goals(bridge, port, after):
    point = NS(positions=[.02], time_from_start=NS(sec=0, nanosec=100_000_000))
    request = NS(command=NS(position=0.),
                 trajectory=NS(joint_names=["panda_joint1"], points=[point]))
    outcomes = []

    class Goal(NS):
        @property
        def is_cancel_requested(self):
            return len(bridge.steps) >= after

    goal = Goal(request=request, canceled=lambda: outcomes.append("canceled"),
                succeed=lambda: outcomes.append("succeeded"))
    assert bridge.cancels[port](goal) == 1
    bridge.callbacks[port](goal)
    assert outcomes == ["canceled"]
    assert len(bridge.steps) == after
    assert bridge.published == ([after] if after else [])

    # Only a close that already ran can affect the next command.
    bridge.callbacks["/move"](NS(request=request, is_cancel_requested=False, succeed=goal.succeed))
    assert outcomes == ["canceled", "succeeded"]
    assert bridge.steps[after][1] == (1 if port == "/grip" and after else -1)
