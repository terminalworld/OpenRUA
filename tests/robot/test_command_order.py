"""A gripper goal takes effect in the same queue as the moves around it."""

import runpy
import sys
from types import SimpleNamespace as NS


def test_queued_moves_keep_their_gripper_state(monkeypatch):
    callbacks = {}
    monkeypatch.setitem(sys.modules, "rclpy.action", NS(
        ActionServer=lambda node, kind, port, callback: callbacks.update({port: callback})))
    monkeypatch.setitem(sys.modules, "control_msgs.action", NS(
        FollowJointTrajectory=object, GripperCommand=NS(Result=NS)))
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", NS(Twist=object, TwistStamped=object))
    ports = runpy.run_module("openrua.robot.sim.bridge.ros.controllers")["CommandPorts"]
    node = NS(create_subscription=lambda kind, port, callback, depth: callbacks.update({port: callback}))

    pending, steps = [], []

    def submit(job, wait):
        # Hold the base tick until the following gripper goal has queued.
        pending.append(job)
        if wait:
            while pending:
                pending.pop(0)()

    engine = NS(control_dt=lambda: .05, joints=lambda: [("robot0_joint1", 0, 0)],
                bind_arms=lambda arms: None, has_gripper=lambda i: True, mobile=lambda: True,
                action=lambda i, dq, grips, base: (base[0], grips[0]), step=steps.append)
    arm = {"joints": ["panda_joint1"], "hand_body": "hand", "ports": {"gripper": "/grip"},
           "gripper": {"open": .04, "closed": 0.}}
    machine = {"arms": [arm], "ports": {"base_twist": "/cmd_vel"},
               "control": {"gripper": {"settle_steps": 2}}}
    ports(node, engine, {"machine": machine}, on_step=lambda: None, sim=NS(submit=submit))

    for position in (0., .04):
        callbacks["/cmd_vel"](NS(linear=NS(x=.1, y=0.), angular=NS(z=0.)))
        callbacks["/grip"](NS(request=NS(command=NS(position=position)), succeed=lambda: None))
    assert steps == [(.1, -1), (0, 1), (0, 1), (.1, 1), (0, -1), (0, -1)]
