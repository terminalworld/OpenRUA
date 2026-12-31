"""The up process owns the robot across native agent changes."""

import asyncio
from contextlib import ExitStack
from types import SimpleNamespace
import threading

import pytest

from openrua.cli.commands import down
from openrua.errors import UnavailableError, UsageError
from openrua.runner import control, handoff, live_state as state


@pytest.fixture
def session(tmp_path, monkeypatch):
    home, project = tmp_path / "home", tmp_path / "project"
    project.mkdir()
    request = SimpleNamespace(home=home, name="desk")
    events = []
    limits = dict(internet="model-only", web_search=False, account_connectors=False)
    state.save("desk", home, agent="codex", agent_spec="codex", sim="desk-sim", sandbox="old",
               project=str(project), project_identity=state.project_identity(project),
               robot="panda", sim_id="robot", limits=limits, native_history="work", mounts=["original"])
    machine = SimpleNamespace(container_id="robot", stopped=lambda: None, shutdown=lambda: events.append("robot"))
    cfg = {"machine": {"backend": dict(kind="sim", ros_distro="jazzy")}}
    monkeypatch.setenv("CLAUDE_CONFIG_DIR", str(home / "account"))
    monkeypatch.setattr(handoff, "down", events.append)
    monkeypatch.setattr(handoff.live, "sandbox_down", events.append)
    monkeypatch.setattr(handoff.bringup, "set_sim_peer",
                        lambda cid, sim, net: events.append((cid, sim.container_id, net)))
    monkeypatch.setattr(handoff, "idle", lambda cid: events.append(("idle", cid)))
    monkeypatch.setattr(handoff.live, "profile_mounts", lambda *a: ("new-profile",))
    monkeypatch.setattr(handoff.live, "project_mounts", lambda *a: (None, a[-1]))
    monkeypatch.setattr(handoff.live, "check_agent_cli", lambda *a: "2.1.310")
    monkeypatch.setattr(handoff.live, "ensure_proxy", lambda *a: "http://new-proxy")

    def start(cfg, dest, sim, name, network, internet, mounts, domain, workspace, seed):
        assert cfg["agent"]["name"] == "claude-code" and sim == "desk-sim"
        assert (network, domain, workspace, seed) == ("private", 27, project, False)
        assert "new-profile" in mounts and "original" not in mounts
        (dest / "login").touch()
        return None, domain, "next"

    monkeypatch.setattr(handoff.bringup, "prepare_sandbox", start)
    monkeypatch.setattr(handoff.subprocess, "run", lambda *a, **kw: SimpleNamespace(returncode=0))
    with ExitStack() as history:
        history.callback(events.append, "unlock")
        owner = handoff.Handoff(request, cfg, project, "private", 27, machine, "old", history)
        yield owner, events


def change(owner, **kw):
    values = dict(sandbox="old", agent="claude-code", source=str(owner.home / "account"))
    return owner(**{**values, **kw})


def test_switch_transfers_only_workspace_and_releases_previous_history(session):
    owner, events = session
    assert change(owner, history="next-chat") == "next"
    facts = state.load(owner.name, owner.home)
    assert facts["sandbox"] == "next" and facts["sim_id"] == "robot"
    assert facts["native_history"] == "next-chat" and facts["agent_version"] == "2.1.310"
    assert facts["proxy"] == "http://new-proxy" and "pending_sandbox" not in facts
    assert events == [("idle", "old"), ("next", "robot", "private"), ("idle", "old"), "old", "unlock"]
    with pytest.raises(UnavailableError, match="changed"):
        change(owner)
    owner.shutdown()
    assert events[-2:] == ["next", "robot"]


def test_busy_login_and_manifest_guards(session):
    owner, events = session
    directory = state.path(owner.name, owner.home).parent
    with control.terminal_lock(directory), pytest.raises(UnavailableError, match="terminals"):
        change(owner)
    with control.terminal_lock(directory, switch=True), pytest.raises(UnavailableError, match="in progress"):
        with control.terminal_lock(directory):
            pytest.fail()
    with pytest.raises(UsageError, match="different login"):
        change(owner, source="/other")
    with pytest.raises(UsageError, match="bundled"):
        change(owner, agent="./plugin.yaml")
    assert "old" not in events
    assert not list(directory.glob("claude-code-*"))


@pytest.mark.parametrize("during_probe", [False, True])
def test_switch_keeps_original_sandbox_if_project_changes(session, monkeypatch, during_probe):
    owner, events = session

    def replace_directory(*args, **kwargs):
        owner.project.rename(owner.home / "original")
        owner.project.mkdir()
        return SimpleNamespace(returncode=0)

    if during_probe:
        monkeypatch.setattr(handoff.subprocess, "run", replace_directory)
    else:
        replace_directory()
    with pytest.raises(UsageError, match="project directory"):
        change(owner)
    assert state.load(owner.name, owner.home)["sandbox"] == "old"
    assert "old" not in events and not owner.pending
    assert ("next" in events) == during_probe


def test_probe_failure_removes_candidate_login_and_preserves_owner(session, monkeypatch):
    owner, events = session

    def probe(*args, **kw):
        assert state.load(owner.name, owner.home)["pending_sandbox"] == "next"
        return SimpleNamespace(returncode=1, stderr="no topics")

    monkeypatch.setattr(handoff.subprocess, "run", probe)
    with pytest.raises(UnavailableError, match="no topics"):
        change(owner)
    facts = state.load(owner.name, owner.home)
    assert facts["sandbox"] == "old" and facts["native_history"] == "work"
    assert "pending_sandbox" not in facts and not owner.pending
    assert events == [("idle", "old"), ("next", "robot", "private"), "next"]
    assert not list(state.path(owner.name, owner.home).parent.glob("claude-code-*"))


@pytest.mark.parametrize("failure", ["old", "next"])
def test_failed_removal_keeps_both_ids_until_shutdown(session, monkeypatch, failure):
    owner, events = session

    def remove(cid):
        raise RuntimeError("cleanup failed")

    if failure == "next":
        owner.machine.stopped = lambda: "simulator exited"
    monkeypatch.setattr(handoff, "down", remove)
    with pytest.raises(RuntimeError, match="cleanup failed"):
        change(owner)
    facts = state.load(owner.name, owner.home)
    assert facts["pending_sandbox"] == owner.pending == failure
    assert facts["sandbox"] == owner.current != failure
    assert "unlock" not in events
    monkeypatch.setattr(handoff, "down", events.append)
    monkeypatch.setattr(handoff.live, "sandbox_down", events.append)
    owner.shutdown()
    assert events[-3:] == [failure, owner.current, "robot"]


def test_ownerless_sim_release_validates_both_sandboxes(monkeypatch):
    removed = []
    monkeypatch.setattr(down, "sandbox_down", removed.append)
    monkeypatch.setattr(down.robot, "down", removed.append)
    facts = dict(sandbox="a"*64, sim_id="b"*64, backend="sim")
    with pytest.raises(UnavailableError):
        down.release(dict(facts, pending_sandbox="other"))
    assert not removed
    down.release(dict(facts, pending_sandbox="c"*64))
    assert removed == ["c"*64, "a"*64, "b"*64]


def test_idle_allows_discovery_but_protects_user_processes(monkeypatch):
    top = SimpleNamespace(returncode=0, stdout=(
        "PID STAT COMMAND COMMAND\n1 Ss bash bash\n"
        "2 S python3 /usr/bin/python3 -c from ros2cli.daemon.daemonize import main; main() "
        "--name ros2-daemon --ros-domain-id 27\n"))
    monkeypatch.setattr(handoff.subprocess, "run", lambda *a, **kw: top)
    handoff.idle("old")
    top.stdout += "3 S python3 python3 task.py --key private\n"
    with pytest.raises(UnavailableError, match="python3") as error:
        handoff.idle("old")
    assert "private" not in str(error.value)


def test_switch_finishes_before_shutdown():
    started, finish = threading.Event(), threading.Event()
    calls = []

    def replace():
        started.set()
        assert finish.wait(3)
        calls.append("switch")

    async def run():
        owner = control.ResourceControl(lambda: calls.append("shutdown"), handoff=replace)
        task = asyncio.create_task(owner.switch({}))
        assert await asyncio.to_thread(started.wait, 2)
        ending = asyncio.create_task(owner.end())
        await asyncio.sleep(0)
        assert "Changing" in owner.snapshot()["state"]["failure"] and not calls
        finish.set()
        await asyncio.gather(task, ending)
        assert calls == ["switch", "shutdown"]
        with pytest.raises(RuntimeError, match="ended"):
            await owner.switch({})

    asyncio.run(run())
