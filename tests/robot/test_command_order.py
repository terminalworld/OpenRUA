"""Command ordering and cancellation on the simulator's paused clock."""

import asyncio
import runpy
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest


@pytest.fixture
def bridge(monkeypatch):
    callbacks, actions, cancels = {}, {}, {}

    def server(node, kind, port, callback, *, cancel_callback=None):
        actions[port] = callback
        callbacks[port] = lambda goal: asyncio.run(execute([(port, goal)]))[0]
        cancels[port] = cancel_callback

    class Result(NS):
        SUCCESSFUL = 0
        INVALID_GOAL = -1
        INVALID_JOINTS = -2
        GOAL_TOLERANCE_VIOLATED = -5

    monkeypatch.setitem(sys.modules, "rclpy.action", NS(
        ActionServer=server, CancelResponse=NS(ACCEPT=1)))
    monkeypatch.setitem(sys.modules, "rclpy.task", NS(Future=asyncio.Future))
    monkeypatch.setitem(sys.modules, "control_msgs.action", NS(
        FollowJointTrajectory=NS(Result=Result), GripperCommand=NS(Result=NS)))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", NS(Twist=object, TwistStamped=object))
    ports = runpy.run_module("openrua.robot.sim.bridge.ros.controllers")["CommandPorts"]
    node = NS(create_subscription=lambda kind, port, callback, depth: callbacks.update({port: callback}))

    pending, steps = [], []
    on_sim = False

    def submit(job, wait):
        if on_sim:
            return job()
        if wait:
            pytest.fail("a goal must leave the ROS executor free to handle cancellation")
        pending.append(job)

    async def execute(goals, interrupt=None):
        nonlocal on_sim
        # Give all callbacks one turn on the same executor before the sim advances.
        before = len(pending)
        tasks = [asyncio.create_task(actions[port](goal)) for port, goal in goals]
        await asyncio.sleep(0)
        assert len(pending) == before + len(tasks)
        assert not any(task.done() for task in tasks)
        if interrupt:
            interrupt()
        on_sim = True
        try:
            while pending:
                pending.pop(0)()
        finally:
            on_sim = False
        return await asyncio.gather(*tasks)

    joints = [("robot0_joint1", 0, 0), ("robot0_finger", 1, 1)]
    engine = NS(control_dt=lambda: .05, joints=lambda: joints, qpos=lambda: np.zeros(2),
                bind_arms=lambda arms: None, has_gripper=lambda i: True, mobile=lambda: True,
                action=lambda i, dq, grips, base: (base[0], grips[0]), step=steps.append)
    arm = {"joints": ["panda_joint1"], "hand_body": "hand",
           "ports": {"gripper": "/grip", "trajectory": "/move"},
           "gripper": {"open": .04, "closed": 0., "joint": "panda_finger"}}
    machine = {"arms": [arm], "ports": {"base_twist": "/cmd_vel"},
               "control": {"gripper": {"settle_steps": 2}, "trajectory": {"settle_steps": 2}}}
    published = []
    ports(node, engine, {"machine": machine}, on_step=lambda: published.append(len(steps)),
          sim=NS(submit=submit))
    return NS(callbacks=callbacks, cancels=cancels, steps=steps, published=published,
              execute=execute, engine=engine)


def test_queued_moves_keep_their_gripper_state(bridge):
    callbacks = bridge.callbacks
    for position in (0., .04):
        callbacks["/cmd_vel"](NS(linear=NS(x=.1, y=0.), angular=NS(z=0.)))
        callbacks["/grip"](NS(request=NS(command=NS(position=position)),
                              is_cancel_requested=False, succeed=lambda: None))
    assert bridge.steps == [(.1, -1), (0, 1), (0, 1), (.1, 1), (0, -1), (0, -1)]


def test_gripper_result_samples_each_goal_before_the_next_one(bridge):
    # The finger stops short of the request. Both ROS callbacks resume
    # only after the simulation has processed the second goal.
    bridge.engine.qpos = lambda: np.array([0., {2: .007, 4: .038}[len(bridge.steps)]])
    goals = [("/grip", NS(request=NS(command=NS(position=target)),
                          is_cancel_requested=False, succeed=lambda: None))
             for target in (0., .04)]
    results = asyncio.run(bridge.execute(goals))
    assert [r.position for r in results] == [.007, .038]
    assert bridge.published == [2, 4]


def test_sim_error_reaches_the_trajectory_goal(bridge):
    outcomes = []
    point = NS(positions=[.02], time_from_start=NS(sec=0, nanosec=100_000_000))
    goal = NS(request=NS(trajectory=NS(joint_names=["panda_joint1"], points=[point])),
              is_cancel_requested=False, abort=lambda: outcomes.append("aborted"))
    bridge.engine.qpos = lambda: (_ for _ in ()).throw(RuntimeError("sim step failed"))
    result = bridge.callbacks["/move"](goal)
    assert outcomes == ["aborted"]
    assert result.error_code == result.INVALID_GOAL
    assert "sim step failed" in result.error_string
    assert not bridge.steps


def test_interrupt_reaches_both_queued_goals_on_one_executor(bridge):
    canceled = []
    point = NS(positions=[.02], time_from_start=NS(sec=1, nanosec=0))
    request = NS(command=NS(position=0.), trajectory=NS(joint_names=["panda_joint1"], points=[point]))
    goals = [(port, NS(request=request, is_cancel_requested=False,
                       canceled=lambda p=port: canceled.append(p))) for port in ("/move", "/grip")]

    def interrupt():
        for port, goal in goals:
            assert bridge.cancels[port](goal) == 1
            goal.is_cancel_requested = True

    asyncio.run(bridge.execute(goals, interrupt))
    assert canceled == ["/move", "/grip"]
    assert not bridge.steps and not bridge.published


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
