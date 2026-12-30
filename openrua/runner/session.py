"""The agent operator: a headless agent run as one session of segments.

The agent is launched as a subprocess of the agents launcher (never
imported). Simulation trials can wait for an account quota reset with the
sandbox and simulator still running. The simulation clock follows the
configured protocol during the wait. A physical scene needs a fresh check
before retrying, so a real trial ends at a quota rejection.

Suspension is off by default: a quota wall is an artifact of running at
scale on subscription accounts, not part of the method. The protocol
switches it on (``resume_on_quota_wall``), and the record says which way
a trial ran.

Both budgets are spent across segments, never per segment: the wall
clock counts active seconds only, and the turn budget is carried
because the CLI restarts its own count on every resume. Turns already
spent come from the transcript's count, which runs slightly ahead of the
budget scale, so a resumed trial ends up with marginally fewer turns
than an uninterrupted one, the safe direction for comparability.
"""

from __future__ import annotations

import json
import math
import os
import sys
import subprocess
import threading
import time
import uuid
from pathlib import Path

from openrua import agents
from openrua.config import paths
from openrua.sandbox.down import stop_processes


def launcher_command(ctx: dict, agent, model: str, options: dict,
                     session_id: str, transcript: Path) -> list[str]:
    """The launcher invocation for this trial, without the per-segment
    turn budget and resume flag."""
    spec = ctx.get("cfg", {}).get("agent", {}).get("name") or agent.name
    spec = paths.agent_spec(spec, version=getattr(agent, 'version', None))
    return [
        sys.executable, "-m", "openrua.agents.launcher",
        "--sandbox", ctx["sandbox"],
        "--task", ctx["task_language"],
        "--transcript", str(transcript),
        "--agent", spec,
        "--model", model,
        *(x for k, v in options.items() for x in ("--option", f"{k}={v}")),
        *(["--home", str(ctx["home"])] if ctx.get("home") else []),
        "--session-id", session_id,
        "--proxy", ctx["proxy"],
        "--limits", json.dumps(ctx["limits"]),
        *(['--prompt-file', str(ctx['prompt_file'])] if ctx.get('prompt_file') else []),
        *(["--token-file", str(ctx["token_file"])] if ctx.get("token_file")
          else []),
    ]


def launcher_env() -> dict:
    """The launcher runs with cwd=trial_dir, where relative PYTHONPATH
    entries would no longer resolve: absolutize them against this
    process's cwd."""
    env = dict(os.environ)
    if env.get("PYTHONPATH"):
        env["PYTHONPATH"] = os.pathsep.join(
            str(Path(p).resolve()) for p in env["PYTHONPATH"].split(os.pathsep) if p)
    return env


def run_segment(cmd: list[str], trial_dir: Path, env: dict, timeout_s: float,
                meta: dict) -> tuple[float, float, bool]:
    """One launcher run under the remaining active time. Returns
    ``(started, ended, timed_out)`` as unix times; the termination it
    implies is written into ``meta`` (a later segment may overwrite)."""
    t0 = time.time()
    meta.pop("launcher_returncode", None)
    try:
        proc = subprocess.run(
            cmd, cwd=trial_dir, timeout=timeout_s, env=env,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            # A session of its own: a Ctrl-C at the terminal reaches the
            # runner alone, which stops the agent and the robot in order.
            start_new_session=True,
        )
        meta["termination"] = "self_finished"
        meta["launcher_returncode"] = proc.returncode
        timed_out = False
    except subprocess.TimeoutExpired:
        meta["termination"] = "wall_clock_cap"
        timed_out = True
    except KeyboardInterrupt:
        # A person stopped the run (subprocess.run has killed the launcher).
        meta["termination"] = "stopped"
        timed_out = False
    return t0, time.time(), timed_out


def follow(transcript: Path, agent, progress, stop: threading.Event,
           offset: int = 0) -> None:
    """Hand each record the agent writes to its transcript, from byte
    ``offset`` on, to ``progress`` as the agent's steps (``Agent.steps``),
    until ``stop`` is set; what is written by then is read first. A view
    only: a progress that fails is dropped, the trial goes on."""
    pending = b""
    while True:
        done = stop.is_set()
        try:
            with open(transcript, "rb") as stream:
                stream.seek(offset)
                chunk = stream.read()
        except OSError:
            chunk = b""
        offset += len(chunk)
        *lines, pending = (pending + chunk).split(b"\n")
        for line in lines:
            try:
                record = json.loads(line)
            except ValueError:
                continue
            try:
                for step in agent.steps(record) if isinstance(record, dict) else []:
                    progress(step)
            except Exception:  # noqa: BLE001; the view must never stop the run
                return
        if done:
            return
        stop.wait(0.5)


def last_words(transcript: Path, agent) -> str:
    """What the agent said last in its transcript (its own account of how
    the task went), '' when it said nothing."""
    said = ""
    try:
        lines = transcript.read_text(errors="replace").splitlines()
    except OSError:
        return said
    for line in lines:
        try:
            record = json.loads(line)
        except ValueError:
            continue
        for step in agent.steps(record) if isinstance(record, dict) else []:
            if step.get("kind") == "text":
                said = step["text"]
    return said.strip()


def can_resume(ctx: dict, meta: dict) -> bool:
    """The original sandbox holds the session and the simulator holds its scene."""
    missing = [n for n in (ctx["sandbox"], ctx["sim"]) if not _container_running(n)]
    if missing:
        meta["termination"] = "sandbox_lost"
        meta["lost_containers"] = missing
    return not missing


def wait_for_window(resets_at, meta: dict, max_wait_s: float,
                    segments: int, max_suspensions: int) -> float | None:
    """Calculate a bounded wait until the agent's next quota window."""
    try:
        reset = float(resets_at)
        if not math.isfinite(reset):
            raise ValueError
        wait_s = max(0.0, reset - time.time())
    except (TypeError, ValueError, OverflowError):
        # A reset time that cannot be read cannot be waited for; the
        # wall stays in the transcript and the caller requeues.
        meta["quota_gave_up_on"] = "unreadable-reset-time"
        return None
    if wait_s > max_wait_s or segments > max_suspensions:
        why = "wait" if wait_s > max_wait_s else "suspensions"
        meta["quota_gave_up_on"] = why
        print("[trial] The quota reset is beyond the allowed wait." if why == "wait" else
              "[trial] This run has used all its quota retries.", flush=True)
        return None
    return wait_s


def summarize(meta: dict, segments: list[dict], last_quota: dict, active_s: float,
              suspended_s: float, fin: dict) -> None:
    """Totals and verdicts over all segments, into ``meta``."""
    meta["segments"] = len(segments)
    meta["resumes"] = max(0, len(segments) - 1)
    # Whether a quota wall was waited out rather than fatal. A transcript
    # carrying a quota rejection voids a trial that was cut off; a
    # resumed trial was not cut off, and this flag tells the two apart.
    # Only a trial whose last segment came back clean counts as
    # resolved: a wall can arrive with no reset time, and such a trial
    # ended at a wall however it is labelled.
    meta["quota_resolved"] = bool(
        meta["resumes"] and not last_quota and meta.get("termination") not in
        ("quota_limit", "sandbox_lost", "launcher_failed"))
    meta["active_seconds"] = round(active_s, 1)
    meta["suspended_seconds"] = round(suspended_s, 1)
    meta["segment_detail"] = segments
    if fin:
        meta["num_turns"] = fin.get("num_turns")
        for k in ("usage", "cost_usd", "duration_ms", "resolved_model", "failure_hint"):
            if fin.get(k) is not None:
                meta[k] = fin[k]
        if fin.get("hit_max_turns") and meta["termination"] == "self_finished":
            meta["termination"] = "max_turns"


def agent_operator(ctx: dict) -> dict:
    """Run the agent on the trial; returns the metadata recorded under
    ``operator_meta`` (termination, turns, segments, quota facts).

    The agent runs in segments: one launcher run per segment, a new
    segment only after a quota wall was waited out. Both budgets (active
    wall clock, turns) are spent across segments, never per segment."""
    cfg = ctx["cfg"]
    agent_cfg = cfg.get("agent", {})
    agent = agents.get(agent_cfg.get("name"), ctx.get("home"), version=agent_cfg.get("version"))
    # The trial materializes defaults before writing its config. Launch
    # exactly that snapshot, including after a quota wait.
    model = agent_cfg["model"]
    options = agent_cfg["options"]
    # Naming the session up front is what makes a suspended trial
    # resumable without scraping an id out of a half-written transcript.
    session_id = str(uuid.uuid4())
    trial_dir: Path = ctx["trial_dir"]
    transcript = trial_dir / "transcript.jsonl"
    protocol = cfg.get("protocol", {})
    max_turns = int(protocol.get("max_turns", 100))
    base = launcher_command(ctx, agent, model, options, session_id, transcript)
    env = launcher_env()
    meta: dict = {"operator": "agent", "agent": agent.name, "model": model,
                  "options": options, "session_id": session_id}
    progress = ctx.get("progress")   # a person watching (openrua exec), else None
    if progress is not None:
        progress({"kind": "begin", "agent": agent.name})
    resume_on_wall = bool(ctx.get("sim") and protocol.get("resume_on_quota_wall", False))
    meta["resume_on_quota_wall"] = resume_on_wall
    max_wait_s = float(protocol.get("max_quota_wait_minutes", 360)) * 60
    max_suspensions = int(protocol.get("max_suspensions", 4))
    budget_s = ctx["active_wall_clock_min"] * 60
    active_s = 0.0
    suspended_s = 0.0
    turns_used = 0
    totals: dict = {}
    segments: list[dict] = []
    resumed = False
    last_quota: dict = {}
    while True:
        remaining_s = budget_s - active_s
        remaining_turns = max_turns - turns_used
        if remaining_s <= 0:
            meta["termination"] = "wall_clock_cap"
            break
        if remaining_turns < 1:
            meta["termination"] = "max_turns"
            break
        cmd = base + ["--max-turns", str(remaining_turns)] + (["--resume"] if resumed else [])
        # Where this segment starts in the transcript. The runner owns
        # this boundary rather than inferring it from record shapes. The
        # first segment starts at 0 because the launcher truncates for
        # it; trial directories are reused across retries, so reading the
        # length here would carry a dead attempt's line count into a
        # fresh file and scan past its end.
        mark = _line_count(transcript) if resumed else 0
        if not resumed:
            transcript.write_text("")   # as the launcher does; a retry's old lines are not shown
        offset = transcript.stat().st_size if transcript.exists() else 0
        watching = threading.Event()
        if progress is not None:
            viewer = threading.Thread(target=follow, daemon=True, args=(
                transcript, agent, progress, watching, offset))
            viewer.start()
        try:
            t0, t1, timed_out = run_segment(cmd, trial_dir, env, remaining_s, meta)
            stopped = meta["termination"] == "stopped"
            # Release capture before draining progress or parsing large logs.
            # A resumable segment can still be followed by another prompt.
            if not resume_on_wall or timed_out or stopped:
                if on_end := ctx.pop("on_execution_end", None):
                    on_end()
            if stopped:
                # The CLI and its tools can outlive the launcher.
                stop_processes(ctx["sandbox"])
        finally:
            if progress is not None:
                watching.set()
                viewer.join(5)
        active_s += t1 - t0
        # Absolute bounds, not just a duration: post-hoc budget judging
        # asks how much active time had passed when a success latched,
        # and only per-segment timestamps can answer that for a
        # suspended trial.
        segments.append({"started_unix": round(t0, 1),
                         "ended_unix": round(t1, 1),
                         "active_s": round(t1 - t0, 1),
                         "turn_budget": remaining_turns,
                         "resumed": resumed})
        # A failed resume can leave a perfectly readable *previous* segment.
        # Keep its totals and quota verdict until the CLI writes new output.
        if not _has_output(transcript, offset):
            if not stopped and not timed_out:
                meta["termination"] = "launcher_failed"
            break
        if ctx.get("profile_dir"):
            agent.collect(Path(ctx["profile_dir"]), trial_dir)
        totals = agent.read_final(transcript)
        if totals.get("num_turns") is not None:
            turns_used = totals["num_turns"]
        # A quota rejection is the one reason to wait rather than
        # finish; success, max turns and a dead CLI all end the trial.
        # Read this segment only: a whole-file verdict would re-suspend a
        # trial that already finished. Read it before the timeout check:
        # a resumed segment that runs out the wall clock must not keep the
        # previous segment's wall as its own, or a trial that ended at the
        # clock is voided as quota-limited and run again.
        last_quota = agent.quota_since(transcript, mark) or {}
        if timed_out or stopped:
            break
        # A CLI can report a rejection while exiting successfully. A
        # subsequent segment replaces this verdict if it actually runs.
        if not last_quota:
            if meta.get("launcher_returncode") and not totals.get("hit_max_turns"):
                meta["termination"] = "launcher_failed"
            break
        meta["termination"] = "quota_limit"
        resets_at = last_quota.get("resets_at")
        if not resume_on_wall or not resets_at or turns_used >= max_turns or active_s >= budget_s:
            break
        wait_s = wait_for_window(resets_at, meta, max_wait_s,
                                 len(segments), max_suspensions)
        if wait_s is None or not can_resume(ctx, meta):
            break
        if wait_s:
            print(f"[trial] Waiting {math.ceil(wait_s)} seconds for the agent's quota to reset.", flush=True)
            time.sleep(wait_s)
            suspended_s += wait_s
            if not can_resume(ctx, meta):
                break
        resumed = True
    summarize(meta, segments, last_quota, active_s, suspended_s, totals)
    if progress is not None:
        progress({"kind": "done"})   # the agent is gone, whatever it left running
    return meta


def _has_output(path: Path, offset: int) -> bool:
    try:
        with path.open("rb") as stream:
            stream.seek(offset)
            return any(line.strip() for line in stream)
    except FileNotFoundError:
        return False


def _line_count(path: Path) -> int:
    """Lines a file has right now, 0 if it is not there yet."""
    try:
        return len(path.read_text(errors="replace").splitlines())
    except OSError:
        return 0


def _container_running(name: str) -> bool:
    """Whether a container is still up (consulted before waiting out a
    quota wall: resuming needs the containers left mid-task)."""
    try:
        out = subprocess.run(
            ["docker", "inspect", "-f", "{{.State.Running}}", name],
            capture_output=True, text=True, timeout=30)
    except (subprocess.TimeoutExpired, OSError):
        return False
    return out.stdout.strip() == "true"
