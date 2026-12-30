"""The trial as a sequence of segments.

Suspension is a config switch, off in the code: a quota wall comes from
running at scale on subscription accounts, not from the method, and a
single-trial reproduction never meets one. These cases turn it on except
where they say otherwise.

Drives agent_operator's real loop against a fake launcher that writes real
transcript records, so the adapter's own readers run too. What matters here
is not that a subprocess was called but that the loop SPENDS BOTH BUDGETS
ACROSS SEGMENTS and knows when to stop waiting.
"""

import json

import pytest

from openrua.runner import session as R

WALL = {"type": "rate_limit_event",
        "rate_limit_info": {"status": "rejected", "rateLimitType": "five_hour",
                            "resetsAt": 0}}          # resets_at patched per test
INIT = {"type": "system", "subtype": "init"}


def _result(turns, subtype="success"):
    return {"type": "result", "subtype": subtype, "num_turns": turns,
            "is_error": subtype != "success",
            "usage": {"output_tokens": 1}, "total_cost_usd": 0.1,
            "duration_ms": 1000}


@pytest.fixture
def harness(tmp_path, monkeypatch):
    """A trial whose segments are scripted, with waiting made instant."""
    slept: list[float] = []
    launched: list[list[str]] = []
    monkeypatch.setattr(R.time, "sleep", lambda s: slept.append(s))
    monkeypatch.setattr(R, "_container_running", lambda name: True)

    def build(segments, wait_min=1.0, on_end=None, codes=(), sim="rc-x-sim", **protocol):
        """segments: list of record-lists, one per launcher invocation."""
        transcript = tmp_path / "transcript.jsonl"
        pending = list(segments)

        def fake_run(cmd, **kw):
            launched.append(cmd)
            recs = pending.pop(0) if pending else [INIT, _result(1)]
            # Mirror the real launcher: it TRUNCATES for a fresh session and
            # APPENDS on resume. A fake that always appends cannot catch a
            # runner that mis-marks where the segment starts.
            mode = "a" if "--resume" in cmd else "w"
            with open(transcript, mode) as f:
                for r in recs:
                    r = dict(r)
                    info = r.get("rate_limit_info")
                    # Only fill in the numeric placeholder; a test that puts
                    # a deliberately malformed value there must get it back
                    # unchanged, or the fake quietly repairs the input and
                    # the case under test never happens.
                    if info and isinstance(info.get("resetsAt"), (int, float)):
                        r["rate_limit_info"] = {
                            **info, "resetsAt": R.time.time() + wait_min * 60}
                    f.write(json.dumps(r) + "\n")
            return type("P", (), {"returncode": codes[len(launched) - 1] if codes else 0})()

        monkeypatch.setattr(R.subprocess, "run", fake_run)
        cfg = {"agent": {"name": "claude-code", "model": "m", "options": {}},
               # suspension is off by default in the code; these cases are
               # about what happens when a campaign turns it on
               "protocol": {"max_turns": 100, "resume_on_quota_wall": True,
                            **protocol}}
        ctx = {"cfg": cfg, "sandbox": "rc-x-sandbox", "task_language": "T",
               "trial_dir": tmp_path, "profile_dir": tmp_path / "profile",
               "proxy": "http://p",
               "limits": {"internet": "model-only", "web_search": False,
                          "account_connectors": False},
               "sim": sim,
               "active_wall_clock_min": 240}
        if on_end:
            from openrua.runner.trial import operate
            ctx["on_execution_end"] = on_end
            return operate(cfg, None, ctx["sandbox"], R.agent_operator, ctx)
        return R.agent_operator(ctx)

    build.slept = slept
    build.launched = launched
    return build


def test_wall_suspends_and_the_same_session_resumes(harness):
    finished = []
    meta = harness([[INIT, WALL, _result(4, "error_during_execution")],
                    [INIT, _result(6)]], on_end=lambda: finished.append(len(harness.launched)))
    assert finished == [2]
    assert meta["segments"] == 2 and meta["resumes"] == 1
    assert meta["termination"] == "self_finished"
    # the whole point: a waited-out wall does not void the trial
    assert meta["quota_resolved"] is True
    # one session throughout; the second call continues it
    first, second = harness.launched
    sid = first[first.index("--session-id") + 1]
    assert second[second.index("--session-id") + 1] == sid
    assert "--resume" in second and "--resume" not in first
    # the trial's limits reach the launcher on every segment
    for cmd in (first, second):
        assert json.loads(cmd[cmd.index("--limits") + 1]) == {
            "internet": "model-only", "web_search": False, "account_connectors": False}


def test_empty_resume_preserves_previous_work_and_does_not_resolve_quota(harness):
    meta = harness([[INIT, WALL, _result(4, "error_during_execution")], []])
    assert meta["termination"] == "launcher_failed"
    assert meta["quota_resolved"] is False
    assert meta["num_turns"] == 4 and meta["usage"]["output_tokens"] == 1
    assert len(harness.launched) == 2


def test_manual_stop_before_resume_output_keeps_the_stop_reason(harness, monkeypatch):
    original = R.run_segment
    monkeypatch.setattr(R, "stop_processes", lambda sandbox: None)

    def run_segment(cmd, trial_dir, env, timeout_s, meta):
        result = original(cmd, trial_dir, env, timeout_s, meta)
        if "--resume" in cmd:
            meta["termination"] = "stopped"
        return result

    monkeypatch.setattr(R, "run_segment", run_segment)
    meta = harness([[INIT, WALL, _result(4, "error_during_execution")], []])
    assert meta["termination"] == "stopped" and meta["num_turns"] == 4
    assert meta["quota_resolved"] is False


def test_resumed_trial_that_runs_out_the_clock_is_resolved(harness, monkeypatch):
    # Regression (2026-09-28): the first segment met a wall and was waited
    # out; the second ran until the active wall clock expired. The loop
    # broke on the timeout before re-reading the segment, so the first
    # segment's wall stood as the last one, quota_resolved came out False,
    # and a complete 240-minute trial was voided and run again.
    real = R.run_segment
    calls = []

    def run_segment(cmd, trial_dir, env, timeout_s, meta):
        calls.append(cmd)
        t0, t1, _ = real(cmd, trial_dir, env, timeout_s, meta)
        if len(calls) == 2:
            meta["termination"] = "wall_clock_cap"
            return t0, t1, True
        return t0, t1, False

    monkeypatch.setattr(R, "run_segment", run_segment)
    meta = harness([[INIT, WALL, _result(4, "error_during_execution")],
                    [INIT, {"type": "assistant"}]])
    assert meta["segments"] == 2 and meta["resumes"] == 1
    assert meta["termination"] == "wall_clock_cap"
    assert meta["quota_resolved"] is True


def test_segment_that_times_out_at_its_own_wall_stays_unresolved(harness, monkeypatch):
    # The other side of the same line: if the timed-out segment itself
    # carries a wall, the trial ended at that wall and is not resolved.
    real = R.run_segment
    calls = []

    def run_segment(cmd, trial_dir, env, timeout_s, meta):
        calls.append(cmd)
        t0, t1, _ = real(cmd, trial_dir, env, timeout_s, meta)
        if len(calls) == 2:
            meta["termination"] = "wall_clock_cap"
            return t0, t1, True
        return t0, t1, False

    monkeypatch.setattr(R, "run_segment", run_segment)
    meta = harness([[INIT, WALL, _result(4, "error_during_execution")],
                    [INIT, WALL]])
    assert meta["resumes"] == 1
    assert meta["quota_resolved"] is False


def test_turn_budget_is_carried_not_restarted(harness):
    # The CLI restarts --max-turns on every resume, so
    # a loop that passed the full budget again would hand a resumed trial
    # more turns than an uninterrupted one ever gets.
    harness([[INIT, WALL, _result(30, "error_during_execution")],
             [INIT, _result(40)]], max_turns=100)
    first, second = harness.launched
    assert first[first.index("--max-turns") + 1] == "100"
    assert second[second.index("--max-turns") + 1] == "70"   # 100 - 30 spent


def test_suspension_is_not_charged_to_the_wall_clock(harness):
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")],
                    [INIT, _result(2)]], wait_min=90)
    assert meta["suspended_seconds"] == pytest.approx(90 * 60, rel=0.01)
    # active time is the agent's own; it must not include the wait
    assert meta["active_seconds"] < 60


def test_finished_trial_is_not_re_suspended_by_the_sticky_verdict(harness):
    # Regression: scan_transcript's quota verdict is sticky across the whole file,
    # so reading IT here would see segment 1's rejection again after segment
    # 2 finished, and keep suspending a completed trial until it ran out of
    # suspensions and the work was thrown away.
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")],
                    [INIT, _result(2)]])
    assert meta["segments"] == 2          # not 5, not quota_limit
    assert len(harness.slept) == 1


def test_wall_beyond_the_wait_bound_gives_up_for_the_caller(harness):
    # A weekly wall must not park the lane for days: give up as quota-limited
    # exactly as before resume existed, and let the caller requeue.
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")]],
                   wait_min=60 * 24 * 7, max_quota_wait_minutes=360)
    assert meta["termination"] == "quota_limit"
    assert meta["quota_gave_up_on"] == "wait"
    assert meta["quota_resolved"] is False
    assert harness.slept == []


def test_repeated_walls_stop_at_the_suspension_bound(harness):
    walled = [INIT, WALL, _result(1, "error_during_execution")]
    meta = harness([walled] * 8, max_suspensions=2)
    assert meta["termination"] == "quota_limit"
    assert meta["quota_gave_up_on"] == "suspensions"
    assert meta["quota_resolved"] is False


@pytest.mark.parametrize("gone", ["rc-x-sandbox", "rc-x-sim"])
def test_a_missing_body_stops_instead_of_resuming_into_nothing(
        harness, monkeypatch, gone):
    # Either body missing is fatal: the sandbox holds the session to resume,
    # the sim holds the world. Resuming into a half-present world would
    # produce a trial that looks complete and measured nothing.
    monkeypatch.setattr(R, "_container_running", lambda name: name != gone)
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")]])
    assert meta["termination"] == "sandbox_lost"
    assert meta["lost_containers"] == [gone]
    assert meta["quota_resolved"] is False
    assert harness.slept == []


def test_wall_is_judged_without_relying_on_the_init_marker(harness):
    # The segment boundary is the runner's line mark, not a record shape:
    # a CLI that stopped emitting system/init on resume must not turn a
    # finished trial back into an endlessly re-suspended one.
    meta = harness([[WALL, _result(1, "error_during_execution")],   # no INIT
                    [_result(2)]])                                  # no INIT
    assert meta["segments"] == 2 and meta["quota_resolved"] is True
    assert len(harness.slept) == 1


def test_uninterrupted_trial_is_one_segment_and_unflagged(harness):
    meta = harness([[INIT, _result(9)]])
    assert meta["segments"] == 1 and meta["resumes"] == 0
    assert meta["quota_resolved"] is False   # nothing to resolve
    assert meta["num_turns"] == 9
    assert "--resume" not in harness.launched[0]


WALL_NO_RESET = {"type": "result", "subtype": "error_during_execution",
                 "is_error": True, "num_turns": 1,
                 "result": "You've hit your weekly limit · resets Monday"}


def test_wall_without_a_reset_time_is_not_counted_as_resolved(harness):
    # A weekly limit carries an error phrase and no resetsAt.
    # The loop cannot wait for a time it was not given, so it stops -- but
    # the trial ended AT a wall, and calling that resolved would slip a
    # truncated trial into the denominator.
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")],
                    [INIT, WALL_NO_RESET]])
    assert meta["termination"] == "quota_limit"
    assert meta["resumes"] == 1                 # the first wall was waited out
    assert meta["quota_resolved"] is False      # the second one ended it


def test_retry_reuses_the_directory_and_still_sees_a_wall(harness, tmp_path):
    # Trial directories are reused across retries, so a dead attempt's
    # transcript is still on disk when a fresh one starts. The launcher
    # truncates for the first segment, so the first segment's mark must be
    # 0: carrying the old length forward would scan past the new file's end
    # and miss the wall entirely, and resume would never fire.
    (tmp_path / "transcript.jsonl").write_text("\n".join(
        json.dumps({"type": "assistant"}) for _ in range(400)) + "\n")
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")],
                    [INIT, _result(2)]])
    assert meta["resumes"] == 1 and meta["quota_resolved"] is True


def test_segments_carry_absolute_bounds(harness):
    # Post-hoc budget judging asks how much ACTIVE time had passed when a
    # success latched; only per-segment timestamps can answer that once a
    # trial has been suspended.
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")],
                    [INIT, _result(2)]])
    for seg in meta["segment_detail"]:
        assert seg["started_unix"] <= seg["ended_unix"]
    a, b = meta["segment_detail"]
    assert b["started_unix"] >= a["ended_unix"]


def test_unreadable_reset_time_ends_the_trial_instead_of_crashing(harness):
    # A reset time we cannot read is a reset time we cannot wait for. The
    # trial stops; the wall is still in the transcript and still unresolved,
    # so post-hoc classification voids it and the caller requeues: the old path.
    bad = {"type": "rate_limit_event",
           "rate_limit_info": {"status": "rejected", "rateLimitType": "five_hour",
                               "resetsAt": "soon-ish"}}
    meta = harness([[INIT, bad, _result(1, "error_during_execution")]])
    assert meta["termination"] == "quota_limit"
    assert meta["quota_gave_up_on"] == "unreadable-reset-time"
    assert meta["quota_resolved"] is False
    assert harness.slept == []


def test_switched_off_a_wall_ends_the_trial_as_it_always_did(harness):
    # The default is one segment with no waiting.
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")],
                    [INIT, _result(2)]],
                   resume_on_quota_wall=False)
    assert meta["segments"] == 1 and meta["resumes"] == 0
    assert meta["quota_resolved"] is False
    assert harness.slept == []
    assert meta["termination"] == "quota_limit"
    assert meta["resume_on_quota_wall"] is False


def test_the_switch_is_recorded_on_the_trial(harness):
    # Which way a trial ran must be readable from the trial, not inferred
    # from a config file's history.
    assert harness([[INIT, _result(1)]])["resume_on_quota_wall"] is True


def test_agent_files_are_collected_after_every_segment_before_they_are_read(
        harness, tmp_path, monkeypatch):
    """An agent that keeps files from its profile directory (a session
    log) sees them collected after each segment, and the totals the
    runner records come from the collected state, not the stream."""
    from openrua.plugins.agents.claude_code import ClaudeCode
    calls: list[tuple] = []

    def collect(self, profile_dir, trial_dir):
        calls.append((profile_dir, trial_dir))
        kept = trial_dir / "kept.jsonl"
        kept.write_text(f"segments seen: {len(calls)}\n")
        return [kept]

    real_read_final = ClaudeCode.read_final

    def read_final(self, transcript):
        fin = real_read_final(self, transcript)
        kept = transcript.with_name("kept.jsonl")
        if kept.is_file():             # the finer source wins, as codex's does
            fin["num_turns"] = 10 + int(kept.read_text().split()[-1])
        return fin

    monkeypatch.setattr(ClaudeCode, "collect", collect)
    monkeypatch.setattr(ClaudeCode, "read_final", read_final)
    meta = harness([[INIT, WALL, _result(4, "error_during_execution")],
                    [INIT, _result(6)]])
    assert meta["segments"] == 2
    assert [c[0] for c in calls] == [tmp_path / "profile"] * 2
    assert meta["num_turns"] == 12


def test_partial_output_does_not_hide_failure(harness):
    meta = harness([[INIT]], codes=[2])
    assert meta["termination"] == "launcher_failed"
    assert meta["launcher_returncode"] == 2


def test_known_limits_take_precedence_over_exit_code(harness):
    meta = harness([[INIT, WALL], [INIT, _result(1)]], codes=[1, 0])
    assert meta["termination"] == "self_finished" and meta["quota_resolved"]
    assert meta["launcher_returncode"] == 0


def test_max_turns_exit_keeps_its_reason(harness):
    meta = harness([[INIT, _result(10, "error_max_turns")]], codes=[1])
    assert meta["termination"] == "max_turns"


@pytest.mark.parametrize("code", [0, 1])
def test_rejection_without_reset_is_a_failed_attempt(harness, code):
    meta = harness([[INIT, WALL_NO_RESET]], codes=[code])
    assert meta["termination"] == "quota_limit"
    assert not harness.slept


def test_success_after_a_transient_rejection_ends_the_same_segment(harness):
    meta = harness([[INIT, WALL, _result(1)]])
    assert meta["termination"] == "self_finished"
    assert not harness.slept


@pytest.mark.parametrize("settings", [{"sim": None}, {"max_turns": 1}])
def test_no_wait_without_a_simulator_and_remaining_budget(harness, settings):
    meta = harness([[INIT, WALL, _result(1, "error_during_execution")]], **settings)
    assert meta["termination"] == "quota_limit"
    assert not harness.slept


def test_error_text_does_not_hide_the_reset_time(harness):
    error = {**_result(1, "error_during_execution"), "result": "You have reached your session limit"}
    meta = harness([[INIT, WALL, error], [INIT, _result(2)]])
    assert meta["termination"] == "self_finished" and meta["quota_resolved"]
    assert len(harness.slept) == 1


def test_simulator_disappears_during_wait(harness, monkeypatch):
    monkeypatch.setattr(R, "_container_running", lambda name: name != "rc-x-sim" or not harness.slept)
    meta = harness([[INIT, WALL]])
    assert meta["termination"] == "sandbox_lost"
    assert len(harness.launched) == 1 and len(harness.slept) == 1
