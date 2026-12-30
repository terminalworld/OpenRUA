"""A person stops a run (Ctrl-C, or the terminal closing): the agent is
ended, owned motion ports receive cancellation requests,
and the record says it was stopped, not that something broke."""

import pytest

from openrua.runner import session as R
from openrua.runner import trial
from tests.runner.test_trial_real import _harness


def test_ctrl_c_during_the_agent_ends_its_segment_as_stopped(tmp_path, monkeypatch):
    stopped = []

    def interrupted(cmd, **kw):
        assert kw.get("start_new_session")   # the terminal's Ctrl-C is the runner's alone
        raise KeyboardInterrupt

    monkeypatch.setattr(R.subprocess, "run", interrupted)
    monkeypatch.setattr(R, "stop_processes", stopped.append)
    (tmp_path / "transcript.jsonl").write_text('{"type": "system", "subtype": "init"}\n')
    meta = R.agent_operator({
        "cfg": {"agent": {"name": "claude-code", "model": "m", "options": {}}, "protocol": {}},
        "sandbox": "rc-x-sandbox", "task_language": "T", "trial_dir": tmp_path,
        "profile_dir": tmp_path / "profile", "proxy": "", "sim": "rc-x-sim",
        "limits": {"internet": "open", "web_search": True, "account_connectors": True},
        "active_wall_clock_min": 5})
    assert meta["termination"] == "stopped" and meta["segments"] == 1
    assert stopped == ["rc-x-sandbox"]   # the CLI outlives its launcher otherwise


def test_a_stopped_real_robot_has_its_motions_cancelled_and_is_recorded_stopped(
        monkeypatch, tmp_path, proxy_address, capsys):
    handle, cfg, token = _harness(monkeypatch, tmp_path)
    cfg["machine"]["backend"]["launch"] = "driver"
    handle.stopped = lambda: None
    def shutdown():
        assert "/arm cancellation: rejected" in capsys.readouterr().out
        handle.calls.append("shutdown")
    handle.shutdown = shutdown
    cancelled, ended = [], []
    monkeypatch.setattr(trial, "request_cancellation", lambda sandbox, actions: cancelled.append(sandbox) or {"/arm": "rejected"})
    monkeypatch.setattr(trial, "stop_processes", ended.append)
    rec = trial.run_trial(cfg, tmp_path / "bench.yaml", tmp_path / "runs" / "r1", "suite", 0, 0,
                          lambda ctx: {"operator": "agent", "termination": "stopped"}, 1.0,
                          token_file=str(token), task="open the drawer", home=tmp_path / "home",
                          judge=lambda _: pytest.fail("stop must not wait for a verdict"))
    assert rec["termination"] == "stopped" and rec["anomaly"] is None
    assert rec["motion_cancellation"] == {"/arm": "rejected"}
    assert len(cancelled) == 1 and ended == []   # the operator already ended the agent
    assert handle.calls[-1] == "shutdown"


def test_ctrl_c_during_bring_up_is_a_stop_not_an_anomaly(monkeypatch, tmp_path, proxy_address):
    handle, cfg, token = _harness(monkeypatch, tmp_path)

    def bring_up(*a, **k):
        raise KeyboardInterrupt

    monkeypatch.setattr(trial, "bring_up", bring_up)
    rec = trial.run_trial(cfg, tmp_path / "bench.yaml", tmp_path / "runs" / "r2", "suite", 0, 0,
                          lambda ctx: {"operator": "none"}, 1.0, token_file=str(token),
                          task="open the drawer", home=tmp_path / "home")
    assert rec["termination"] == "stopped" and rec["anomaly"] is None
    assert rec["success"] is None


@pytest.mark.parametrize("reason", ["wall_clock_cap", "launcher_failed", "max_turns", "quota_limit", "sandbox_lost"])
def test_forced_exit_stops_producers_without_judgment_and_leaves_external_goals_alone(
        monkeypatch, tmp_path, proxy_address, reason):
    _, cfg, token = _harness(monkeypatch, tmp_path)
    events = []
    monkeypatch.setattr(trial, "request_cancellation", lambda *args: events.append("cancel all"))
    monkeypatch.setattr(trial, "stop_processes", lambda name: events.append("stop"))
    rec = trial.run_trial(cfg, tmp_path / "robot.yaml", tmp_path / "runs/r1", "suite", 0, 0,
                          lambda ctx: {"operator": "agent", "termination": reason}, 1.0,
                          token_file=str(token), task="inspect", home=tmp_path / "home",
                          judge=lambda words: events.append("judge"))
    assert rec["termination"] == reason
    assert events == ["stop"]
