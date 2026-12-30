"""A new process can inspect and recover an exec attempt after owner loss."""
import json
import multiprocessing
import os
import shlex
import signal
import subprocess
import sys
from types import SimpleNamespace

import pytest

from openrua.cli import main
from openrua.runner import recovery
from openrua.robot.real.up import launch_argv


@pytest.fixture
def rig(tmp_path, monkeypatch):
    project = tmp_path / "project"
    run = project / ".openrua/runs/exec-one"
    run.mkdir(parents=True)
    home = tmp_path / "home"
    machine = {"backend": {"launch": "script --label {run_label}", "stop_timeout_s": 2}}
    events = []
    inventory = {"box": ("sandbox-id", "running"), "arm": ("arm-id", "running")}
    def docker(*args, **kwargs):
        if args[0] == "info":
            return "engine"
        if args[0] == "ps":
            assert "--no-trunc" in args
            assert any(a.startswith("label=openrua.exec=") for a in args)
            return "".join(f"{cid} {name} {state}\n" for name, (cid, state) in inventory.items())
        events.append(args)
        name = next(k for k, v in inventory.items() if v[0] == args[-1])
        del inventory[name]
    monkeypatch.setattr(recovery, "_docker", docker)
    monkeypatch.setattr(recovery, "stop_processes", lambda cid: events.append(("end", cid)))
    return SimpleNamespace(home=home, project=project, run=run, machine=machine,
                           events=events, inventory=inventory)


def owner_gone(rig, *, started=True):
    resources = recovery.register(rig.home, rig.run, "box", rig.machine, rig.project)
    resources.facts["runner"][1] = "an earlier boot"
    if started:
        resources.started(None)
    else:
        recovery.record.write_json(resources.path, resources.facts)
    return resources


def test_killed_owner_during_bringup_still_allows_ordered_stop(rig, tmp_path, capsys):
    ctx = multiprocessing.get_context("fork")
    ready = ctx.Event()
    launcher_ready = tmp_path / "ready"
    released = tmp_path / "released"
    def owner():
        resources = recovery.register(rig.home, rig.run, "box", rig.machine, rig.project)
        code = """import signal, time, sys
from pathlib import Path
def stop(*_):
    Path(sys.argv[2]).touch()
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
Path(sys.argv[1]).touch()
time.sleep(20)
"""
        proc = subprocess.Popen([sys.executable, "-c", code, launcher_ready, released],
                                start_new_session=True)
        resources.started(proc)
        while not launcher_ready.exists() and proc.poll() is None:
            ready.wait(.01)
        ready.set()
        proc.wait()
    runner = ctx.Process(target=owner)
    runner.start()
    try:
        assert ready.wait(5)
        assert recovery.inspect_run(rig.home, rig.run)["state"] == "running"
        with pytest.raises(ValueError, match="active"):
            recovery.inspect_run(rig.home, rig.run, stop=True)
        assert not rig.events
    finally:
        runner.kill()
        runner.join(5)
    assert runner.exitcode == -signal.SIGKILL
    # The project cannot supply new identities for either the launcher or sandbox.
    (rig.run / "resources.json").write_text(json.dumps({"launcher": [os.getpid()], "sandbox": "other"}))
    def cli(verb):
        return main(["--home", str(rig.home), verb, "--run", str(rig.run), "--json"])
    assert cli("ps") != 0
    assert json.loads(capsys.readouterr().out)["state"] == "orphaned"
    assert cli("down") == 0
    assert json.loads(capsys.readouterr().out)["state"] == "released"
    assert released.exists()
    assert cli("down") == 0
    assert rig.events == [("end", "sandbox-id"), ("rm", "-f", "sandbox-id"),
                          ("stop", "--time", "2", "arm-id")]


def test_external_services_are_never_stopped_and_query_errors_are_unknown(rig, monkeypatch, capsys):
    rig.machine["backend"].pop("launch")
    owner_gone(rig)
    assert recovery.inspect_run(rig.home, rig.run, stop=True)["state"] == "orphaned"
    assert list(rig.inventory) == ["arm"]
    def unavailable(*args):
        raise RuntimeError("Docker offline")
    monkeypatch.setattr(recovery, "_containers", unavailable)
    assert main(["--home", str(rig.home), "ps", "--run", str(rig.run)]) != 0
    assert "Docker offline" in capsys.readouterr().err


def test_legacy_launcher_and_half_started_run_are_never_called_released(rig):
    rig.machine["backend"]["launch"] = "python3 driver/up.py"
    rig.inventory.pop("arm")
    resources = owner_gone(rig, started=False)
    report = recovery.inspect_run(rig.home, rig.run, stop=True)
    assert report["state"] == "unconfirmed" and len(report["problems"]) == 2
    assert json.loads(resources.path.read_text())["recovery"]["state"] == "unconfirmed"


def test_normal_cleanup_does_not_hide_remaining_driver(rig):
    resources = owner_gone(rig)
    resources.finished()
    assert recovery.inspect_run(rig.home, rig.run)["state"] == "orphaned"


def test_record_is_outside_project_and_blank_run_never_targets_a_session(rig, capsys):
    with pytest.raises(ValueError, match="outside"):
        recovery.register(rig.project / "home", rig.run, "box", rig.machine, rig.project)
    assert main(["--home", str(rig.home), "down", "--run", ""]) != 0
    assert "recorded directory" in capsys.readouterr().err


def test_launcher_gets_a_label_for_this_run_only():
    label = "openrua.exec=ab123"
    assert launch_argv("arm", "script --label {run_label}", None, run_label=label)[-1] == f"script --label {label}"
    argv = launch_argv("arm", "driver", "image", run_label=label)
    assert argv[argv.index("--label") + 1] == label


def test_bringup_links_launcher_and_sandbox_before_waiting_for_readiness(rig, monkeypatch):
    from openrua.runner import bringup
    rig.machine["backend"].update(kind="real", sandbox_image="test")
    resources = recovery.register(rig.home, rig.run, "box", rig.machine, rig.project)
    calls = {}
    def sandbox(cfg, root, **kw):
        calls["args"] = kw["run_args"]
    def driver(backend, **kw):
        calls["driver"] = kw["run_label"]
        def ready():
            state = json.loads(resources.path.read_text())
            assert state["launcher"] == recovery._process(os.getpid())
            assert state["sandbox"] == "box"
            calls["ready"] = True
        return SimpleNamespace(proc=SimpleNamespace(pid=os.getpid()), wait_ready=ready)
    monkeypatch.setattr(bringup, "sandbox_up", sandbox)
    monkeypatch.setattr(bringup.robot, "up", driver)
    bringup.bring_up({"machine": rig.machine}, rig.run, "robot", "box", None, None,
                     "network", "open", (), None, rig.run / "bridge.log", recovery=resources)
    assert calls == {"args": ("--label", resources.label), "driver": resources.label, "ready": True}


def test_switching_docker_context_cannot_make_a_run_look_released(rig, monkeypatch):
    owner_gone(rig)
    monkeypatch.setattr(recovery, "_engine", lambda: "other")
    with pytest.raises(ValueError, match="Docker engine"):
        recovery.inspect_run(rig.home, rig.run, stop=True)
    assert not rig.events


@pytest.mark.parametrize("image", [True, False])
def test_only_direct_image_can_stop_while_its_launcher_is_waiting(rig, monkeypatch, image):
    backend = rig.machine["backend"]
    backend["stop_timeout_s"] = 0
    if image:
        backend["image"] = "driver"
    resources = owner_gone(rig)
    resources.started(SimpleNamespace(pid=os.getpid()))
    monkeypatch.setattr(recovery, "_interrupt", lambda identity: None)
    report = recovery.inspect_run(rig.home, rig.run, stop=True)
    assert report["state"] == "orphaned"  # the launcher is still alive
    assert ("arm" in rig.inventory) != image


def test_sim_recovery_uses_labeled_containers_without_signaling_host(rig, capsys):
    rig.machine["backend"] = {"kind": "sim", "image": "simulator", "stop_timeout_s": 2}
    rig.run = rig.project / "trial one"
    rig.run.mkdir()
    resources = owner_gone(rig, started=False)
    resources.started(SimpleNamespace(pid=os.getpid()))
    assert "launcher" not in resources.facts
    args = ["--home", str(rig.home)]
    assert main([*args, "ps", "--run", str(rig.run)]) == 1
    cmd = capsys.readouterr().out.split("run openrua ", 1)[1]
    assert shlex.split(cmd) == [*args, "down", "--run", str(rig.run)]
    assert main(shlex.split(cmd)) == 0
    assert rig.events == [("end", "sandbox-id"), ("rm", "-f", "sandbox-id"),
                          ("stop", "--time", "2", "arm-id")]
    assert "physical" not in capsys.readouterr().out
    assert main(shlex.split(cmd)) == 0


def test_simulator_inherits_run_label_only_for_recoverable_runs(tmp_path, monkeypatch):
    from openrua import containers, robot

    calls = []
    def attach(argv, **kwargs):
        calls.append(argv)
        return "id", None
    monkeypatch.setattr(containers, "attach", attach)
    for label in (None, "openrua.exec=unique"):
        robot.up({"kind": "sim", "image": "simulator"}, name="box", task_suite="Lift",
                 task_id=0, config_path=str(tmp_path / "config.yaml"),
                 log_path=tmp_path / "bridge.log", run_label=label)
    assert "--label" not in calls[0]
    assert calls[1][calls[1].index("--label") + 1] == "openrua.exec=unique"
