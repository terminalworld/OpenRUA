"""A live bridge can send cancel requests while the sim worker is busy."""

import runpy
import sys
from concurrent.futures import Future, ThreadPoolExecutor
from types import SimpleNamespace as NS

from openrua.robot.sim.client import BridgeClient


def test_ready_ports_do_not_wait_for_missing_ones(monkeypatch):
    monkeypatch.setitem(sys.modules, "action_msgs.srv", NS(CancelGoal=NS(Request=object)))
    canceler = runpy.run_module("openrua.robot.sim.bridge.ros.cancel")["MotionCanceler"]
    now, sent, created = [0], [], []
    silent = Future()

    def create(kind, service):
        created.append(service)

        def send(request):
            sent.append((service, now[0]))
            if service.startswith("/silent/"):
                return silent
            reply = Future()
            reply.set_result(object())
            return reply

        return NS(service_is_ready=lambda: not service.startswith("/missing/"), call_async=send)

    def advance(_):
        now[0] += 1

    monkeypatch.setitem(canceler.__call__.__globals__, "time", NS(monotonic=lambda: now[0], sleep=advance))
    cancel = canceler(NS(create_client=create))
    assert cancel({"actions": ["/missing", "/silent", "/grip"]})["answered"] == {
        "/missing": False, "/silent": False, "/grip": True}
    assert sent == [("/silent/_action/cancel_goal", 0), ("/grip/_action/cancel_goal", 0)]
    assert silent.cancelled()
    assert cancel({"actions": ["/grip"]})["answered"] == {"/grip": True}
    assert len(created) == 3


def test_busy_or_old_bridge_leaves_the_request_to_the_sandbox(monkeypatch):
    bridge = BridgeClient(None, "test", "test-id")
    calls = []

    def rpc(obj, **kw):
        calls.append(obj)
        return {"ok": False, "error": "KeyError: 'cancel_motion'"}

    monkeypatch.setattr(bridge, "rpc", rpc)
    with ThreadPoolExecutor(max_workers=1) as pool:
        with bridge._rpc_lock:
            assert pool.submit(bridge.try_cancel_motion, ["/arm"]).result(timeout=2) is None
    assert not calls
    assert bridge.try_cancel_motion(["/arm"]) is None
    assert calls == [{"cmd": "cancel_motion", "actions": ["/arm"]}]


def test_lost_answer_does_not_reissue_cancel_against_later_goals(monkeypatch):
    bridge = BridgeClient(None, "test", "test-id")

    def no_answer(*args, **kw):
        raise RuntimeError("bridge rpc timeout")

    monkeypatch.setattr(bridge, "rpc", no_answer)
    assert bridge.try_cancel_motion(["/arm"]) == {"/arm": False}
    monkeypatch.setattr(bridge, "rpc", lambda *a, **kw: {"ok": False, "error": "handler failed"})
    assert bridge.try_cancel_motion(["/arm"]) == {"/arm": False}
