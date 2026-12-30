"""SUMMARY.md is a view over the run's artifacts, regenerated each time."""

import fcntl
import json
import multiprocessing
from pathlib import Path

import pytest

from openrua.runner.record import write_run_summary


def _trial(run_dir, suite, task, seed, **rec):
    d = run_dir / "trials" / f"{suite}-{task}" / f"seed{seed}"
    d.mkdir(parents=True)
    (d / "result.json").write_text(json.dumps(
        {"task_suite": suite, "task_id": task, "init_state_id": seed, **rec}))


def test_summary_lists_trials_and_totals(tmp_path):
    run = tmp_path / "libero_pro" / "demo"
    run.mkdir(parents=True)
    assert write_run_summary(run) is None          # nothing recorded yet
    (run / "config.json").write_text(json.dumps({
        "config_file": "benchmarks/libero_pro.yaml", "config_sha256": "abc123def456ff",
        "agent_cli": {"name": "claude-code", "version_pin": None}, "operator": "agent",
        "openrua_version": "0.0.6", "openrua_commit": "0123456789abcdef", "git_dirty": False,
        "simulator_commit": "fedcba9876543210", "sim_image_digest": "sha256:aaaa",
        "sandbox_image_digest": "sha256:bbbb", "proxy_image_digest": "sha256:cccc",
        "config": {"task": {"benchmark": "libero_pro"}, "agent": {}}}))
    _trial(run, "libero_goal_task", 0, 0, success=True, termination="self_finished",
           wall_seconds=100.5, operator_meta={"num_turns": 42, "model": "claude-opus-5"},
           agent_version="2.1.226 (Claude Code)", anomaly=None)
    _trial(run, "libero_goal_task", 0, 1, success=False, termination="anomaly",
           wall_seconds=3.0, operator_meta={}, anomaly="RuntimeError: preflight failed: tf_flow")
    _trial(run, "libero_goal_task", 1, 0, success=None, termination="operator_done",
           wall_seconds=50.0, operator_meta={}, anomaly=None, verdict="not_applicable")
    out = write_run_summary(run)
    text = out.read_text()
    assert out.name == "SUMMARY.md" and "# demo" in text
    assert "1/2 succeeded" in text and "1 anomalies" in text
    assert "| libero_goal_task | 0 | 0 | yes | self_finished | 100.5 | 42 |" in text
    assert "| libero_goal_task | 1 | 0 | n/a | operator_done | 50.0 |  |" in text
    assert "preflight failed: tf_flow" in text
    assert "claude-code 2.1.226 (Claude Code)" in text and "claude-opus-5" in text
    assert not (run / ".SUMMARY.md.tmp").exists()


@pytest.mark.parametrize("pause_at", ["read_text", "replace"])
def test_concurrent_summaries_match_serial_rebuild(tmp_path, monkeypatch, pause_at):
    (tmp_path / "config.json").write_text("{}")
    _trial(tmp_path, "lift", 0, 0, success=True, termination="self_finished")
    context = multiprocessing.get_context("fork")
    paused, resume = context.Event(), context.Event()

    def first_writer():
        original = getattr(Path, pause_at)

        def pause(path, *args, **kwargs):
            if pause_at == "replace" or path.name == "result.json":
                paused.set()
                assert resume.wait(10)
            return original(path, *args, **kwargs)

        monkeypatch.setattr(Path, pause_at, pause)
        write_run_summary(tmp_path)

    # Resume the first writer when the second waits for it or publishes first.
    flock = fcntl.flock

    def notify_on_contention(file, flags):
        try:
            flock(file, flags | fcntl.LOCK_NB)
        except BlockingIOError:
            resume.set()
            flock(file, flags)

    first = context.Process(target=first_writer)
    first.start()
    try:
        assert paused.wait(5)
        _trial(tmp_path, "lift", 0, 1, success=False, termination="wall_clock_cap")
        with monkeypatch.context() as m:
            m.setattr(fcntl, "flock", notify_on_contention)
            write_run_summary(tmp_path)
    finally:
        resume.set()
        first.join(5)
        if first.is_alive():
            first.kill()
            first.join(5)
    assert first.exitcode == 0
    out = tmp_path / "SUMMARY.md"
    parallel = out.read_bytes()
    assert b"2 recorded; 1/2 succeeded" in parallel
    assert b"| lift | 0 | 0 | yes | self_finished |" in parallel
    assert b"| lift | 0 | 1 | no | wall_clock_cap |" in parallel
    write_run_summary(tmp_path)
    assert out.read_bytes() == parallel


def test_custom_observation_keeps_scene_score_and_resolved_model(tmp_path):
    (tmp_path / "config.json").write_text("{}")
    _trial(tmp_path, "Lift", 0, 0, success=False, termination="self_finished",
           task_language="Save an image.", scene_task_language="Lift the cube.",
           operator_meta={"model": "Codex default", "resolved_model": "actual-model"})
    text = write_run_summary(tmp_path).read_text()
    assert "scene goals: 0/1 succeeded" in text and "| scene success |" in text
    assert "Your custom task is unscored." in text
    assert "model actual-model" in text
