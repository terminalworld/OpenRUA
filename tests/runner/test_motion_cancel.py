"""An interrupt also cancels the robot's motions, whatever started them."""

import asyncio
from types import SimpleNamespace

from openrua.runner import live, motion
from openrua.runner.managed import ManagedSession
from openrua.sessions.core import Session, initial_state
from openrua.sessions.store import SQLiteStore
from tests.sessions.test_execution import setup


def test_the_motion_actions_are_each_arms_trajectory_and_gripper_and_the_planners():
    machine = {"arms": [{"ports": {"trajectory": "/left/fjt", "gripper": "/left/grip", "twist": "/servo"}},
                        {"ports": {"trajectory": "/right/fjt"}}],
               "planning": {"move_action": "/move_action"}}
    assert motion.motion_actions(machine) == ["/left/fjt", "/left/grip", "/right/fjt", "/move_action"]
    assert motion.motion_actions({"arms": []}) == []


def test_cancel_sends_one_batch_and_distinguishes_refusal_from_missing_reply(monkeypatch):
    calls = []
    def invoke(argv, **kw):
        calls.append(argv)
        return SimpleNamespace(returncode=0, stdout='{"/arm": "accepted", "/hand": "refused (code 1)"}')
    monkeypatch.setattr(motion.subprocess, "run", invoke)
    assert motion.request_cancellation("box", ["/arm", "/hand", "/lost"]) == {
        "/arm": "accepted", "/hand": "refused (code 1)", "/lost": "unknown"}
    assert len(calls) == 1 and calls[0][-3:] == ["/arm", "/hand", "/lost"]


def test_use_the_live_graph_or_ask_from_the_sandbox_once(monkeypatch):
    from openrua.runner import connection

    calls = []
    cfg = {"machine": {"arms": [{"ports": {"trajectory": "/arm", "gripper": "/grip"}}]}}
    robot = SimpleNamespace(sandbox="box", resolved=SimpleNamespace(cfg=cfg), machine=None)
    monkeypatch.setattr(connection, "cancel_motion",
                        lambda box, actions: calls.append((box, actions)) or dict.fromkeys(actions, True))
    assert connection.Connection.stop_motion(robot) == {}
    robot.machine = SimpleNamespace(try_cancel_motion=lambda actions: {"/arm": True, "/grip": False})
    assert connection.Connection.stop_motion(robot) == {"/arm": True, "/grip": False}
    assert not calls
    robot.machine = SimpleNamespace(try_cancel_motion=lambda actions: None)
    assert connection.Connection.stop_motion(robot) == {"/arm": True, "/grip": True}
    assert calls == [("box", ["/arm", "/grip"])]


def test_an_interrupt_cancels_motion_and_says_so(tmp_path):
    async def run():
        store, session, native, execution = await setup(tmp_path)
        asked = []
        robot = SimpleNamespace(stop_motion=lambda: asked.append(True) or {"/arm/fjt": True, "/grip": False})
        managed = ManagedSession(robot, execution, store)
        execution.on_interrupt = managed.cancel_motion
        message = await execution.command("enqueue", client_id="c", request_id="r", text="move")
        await native.frames.put({"kind": "turn_started", "turn_id": message["id"]})
        for _ in range(200):
            if store.snapshot()["state"]["messages"][0]["status"] == "running":
                break
            await asyncio.sleep(0.01)
        await execution.command("interrupt", message_id=message["id"])
        for _ in range(200):
            events = [e for e in store.events(0, 1000) if e["kind"] == "motion_canceled"]
            if events:
                break
            await asyncio.sleep(0.01)
        assert asked == [True]
        assert events[0]["data"] == {"canceled": ["/arm/fjt"], "failed": ["/grip"]}
        await execution.close()
        store.close()
    asyncio.run(run())


def test_cancel_waits_for_each_goal_on_its_own_port(monkeypatch):
    import sys
    from openrua.runner import cancel_goals
    from types import SimpleNamespace as NS

    goal = NS(goal_id=NS(uuid=[7]))
    callbacks = {}
    def client(kind, topic):
        answer = NS(return_code=int(topic.startswith("/refuse")), goals_canceling=[goal])
        return NS(service_is_ready=lambda: True, call_async=lambda req: NS(
            done=lambda: True, result=lambda: answer))
    node = NS(create_client=client, create_subscription=lambda t, topic, fn, qos:
              callbacks.setdefault(topic, fn))
    def spin(*args, **kw):
        callbacks["/arm/_action/status"](NS(status_list=[NS(goal_info=goal, status=5)]))
    monkeypatch.setitem(sys.modules, "rclpy", NS(spin_once=spin))
    monkeypatch.setitem(sys.modules, "rclpy.qos", NS(QoSProfile=NS, DurabilityPolicy=NS(TRANSIENT_LOCAL=1)))
    monkeypatch.setitem(sys.modules, "action_msgs.msg", NS(GoalStatus=NS(STATUS_CANCELED=5), GoalStatusArray=NS))
    monkeypatch.setitem(sys.modules, "action_msgs.srv", NS(
        CancelGoal=NS(Request=NS, Response=NS(ERROR_NONE=0))))
    monkeypatch.setattr(cancel_goals, "time", NS(monotonic=iter(range(10)).__next__))
    assert cancel_goals.cancel(node, ["/arm", "/hand", "/refuse"], 5) == {
        "/arm": "canceled", "/hand": "accepted", "/refuse": "refused (code 1)"}
