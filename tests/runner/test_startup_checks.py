"""A real robot's startup checks: run before every start, all of them, each failure with its fix."""

import pytest

from openrua.config import compose
from openrua.doctor import checks as doctor_checks
from openrua.errors import UnavailableError
from openrua.robot.real.up import failed_checks
from openrua.runner.live import RobotRequest, open_robot

ROBOT = """machine:
  backend:
    kind: real
    ros_distro: jazzy
    launch: python3 driver/up.py
    discovery:
      network: host
    startup_checks:
      - name: the controller answers
        run: test -e controller-up
        fix: power the controller on
      - name: the gripper's adapter is plugged in
        run: "true"
        fix: plug the USB adapter in
  robot:
    model: Fake arm
    description: two joints
  cameras:
    list: []
"""


def test_every_check_runs_in_the_robot_files_directory(tmp_path):
    checks = [{"name": "here", "run": "test -e marker", "fix": "make it"},
              {"name": "never", "run": "false", "fix": "it cannot"},
              {"name": "slow", "run": "sleep 5", "fix": "wait less"}]
    assert [c["name"] for c in failed_checks(checks, str(tmp_path), timeout_s=1)] \
        == ["here", "never", "slow"]
    (tmp_path / "marker").touch()
    assert [c["name"] for c in failed_checks(checks, str(tmp_path), timeout_s=1)] == ["never", "slow"]


def test_a_robot_that_is_not_ready_does_not_start_and_says_what_to_do(tmp_path):
    (tmp_path / "arm").mkdir()
    file = tmp_path / "arm" / "robot.yaml"
    file.write_text(ROBOT)
    with pytest.raises(UnavailableError, match="the controller answers") as caught:
        open_robot(RobotRequest(home=tmp_path / "home", name="arm", robot=str(file)))
    assert "power the controller on" in caught.value.hint
    assert f"openrua connect --dir {tmp_path / 'arm'}" in caught.value.hint
    assert "adapter" not in str(caught.value)
    # Nothing was started or reserved.
    assert not (tmp_path / "home" / "sandboxes" / "arm").exists()


def test_doctor_shows_each_startup_check(tmp_path):
    (tmp_path / "arm").mkdir()
    file = tmp_path / "arm" / "robot.yaml"
    file.write_text(ROBOT)
    ctx = doctor_checks.Context(home=tmp_path, agents=[], cfg=compose(str(file), "", "", tmp_path).cfg,
                                robot=str(file))
    results = doctor_checks.check_robot_ready(ctx)
    assert [(r.label, r.severity) for r in results] == [
        ("the controller answers", "error"), ("the gripper's adapter is plugged in", "ok")]
    assert results[0].hint == "power the controller on"
    (tmp_path / "arm" / "controller-up").touch()
    assert all(r.severity == "ok" for r in doctor_checks.check_robot_ready(ctx))


def test_a_benchmark_run_on_a_robot_that_is_not_ready_starts_no_trial(tmp_path, monkeypatch):
    import argparse
    from openrua.runner import main
    (tmp_path / "arm").mkdir()
    file = tmp_path / "arm" / "robot.yaml"
    file.write_text(ROBOT)
    ran = []
    monkeypatch.setattr(main, "run_trial", lambda *a, **k: ran.append(a))
    ap = argparse.ArgumentParser()
    main.add_arguments(ap)
    args = ap.parse_args(["--config", "libero_pro", "--robot", str(file), "--run-id", "hw",
                          "--task-suite", "x", "--task", "pick", "--home", str(tmp_path / "home")])
    with pytest.raises(UnavailableError, match="the controller answers"):
        main.run(args)
    assert ran == []


def test_failure_reports_keep_a_bounded_diagnostic_without_mutating_config(tmp_path):
    checks = [
        dict(name='controller', run='echo private; echo ready >&2', fix='wait'),
        dict(name='controller', run='echo private; printf "%02000d" 0 >&2; echo unreachable >&2; exit 9',
             fix='check cable'),
        dict(name='driver', run='echo waiting >&2; exec sleep 10', fix='check process'),
    ]
    failed, slow = failed_checks(checks, str(tmp_path), timeout_s=.25)
    assert failed['index'] == 1 and failed['detail'].startswith('exit 9')
    assert failed['detail'].endswith('unreachable') and len(failed['detail']) < 1100
    assert 'private' not in failed['detail']
    assert slow['detail'] == 'timed out after 0.25s: waiting'
    assert all('detail' not in c for c in checks)
    cfg = {'machine': {'backend': {'kind': 'real', 'startup_checks': checks[:2]}}}
    ctx = doctor_checks.Context(home=tmp_path, agents=[], cfg=cfg, robot='fixture')
    ok, error = doctor_checks.check_robot_ready(ctx)
    assert ok.severity == 'ok' and not ok.detail
    assert error.detail == failed['detail'] and error.hint == 'check cable'
