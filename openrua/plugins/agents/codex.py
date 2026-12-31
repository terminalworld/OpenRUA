"""Codex hooks: the behaviour behind the codex manifest.

Headless launch is ``codex exec --json``: one JSONL event per line
(``thread.started``, ``turn.started``, ``item.started`` /
``item.completed`` with an item of type ``command_execution``,
``file_change`` or ``agent_message``, ``turn.completed`` with token
usage). Approvals and the CLI's own sandbox are switched off because the
container is the sandbox; web search is disabled because it cannot be
routed through the proxy. A resumed launch continues the most recent
session in the sandbox's own CODEX_HOME (``codex exec resume --last``).

The stdout stream is coarse: one ``turn`` per prompt, however many
commands ran inside it, and no quota state. The CLI's own session log
(the rollout under ``$CODEX_HOME/sessions/``) has the fine grain: one
``token_count`` event per model response, each with the account's rate
limits, and one ``token_usage_record`` per response. ``collect`` keeps
that log beside the transcript as ``rollout.jsonl`` before the sandbox
profile is discarded, and the reading hooks prefer it: ``read_final``
counts model responses as the agent's turns (the same unit Claude Code's
transcript counts), ``read_rate_limits`` reads the limits, and
``assistant_turns_before`` dates the responses. Without a rollout they
fall back to the stream (completed items as turns, no readings).

The CLI has no turn budget flag, so ``max_turns`` is not enforced by it;
the runner carries its budget across segments from ``read_final``. A
``file_change`` event names the file but not its content, so replay
covers shell commands only.
"""

from __future__ import annotations

import json
import os
import shlex
from datetime import datetime
from pathlib import Path
from typing import Any

from openrua.agents.base import Agent, PreparedProfile, SkillLocations, _copy_profile, read_api_key
from openrua.agents.conversation import Conversation
from openrua.plugins.agents.codex_conversation import CodexConversation, DEFAULT_MODEL

QUOTA_PHRASES = ("rate limit", "usage limit", "quota")
_ACTION_ITEMS = ("command_execution", "file_change", "agent_message")
ROLLOUT = "rollout.jsonl"           # the session log kept beside the transcript
_WINDOWS = {300: "five_hour", 10080: "seven_day"}


def _model_args(model: str) -> list[str]:
    return [] if model == DEFAULT_MODEL else ["--model", model]


def _model_unavailable(error) -> bool:
    """Codex wraps the service response in the failed turn's message."""
    if not isinstance(error, dict):
        return False
    try:
        response = json.loads(error.get("message"))
    except (TypeError, json.JSONDecodeError):
        return False
    cause = response.get("error") if isinstance(response, dict) else None
    return isinstance(cause, dict) and cause.get("code") == "model_not_found"


class Codex(Agent):
    """Hooks only; every fact comes from the manifest."""

    history_mount = '/codex-home/sessions'
    skills = SkillLocations('.agents/skills', '/codex-home/skills')
    permission_modes = tuple(CodexConversation.APPROVAL)
    default_permissions = CodexConversation.DEFAULT_PERMISSIONS
    legacy_permission_modes = {'ask': 'untrusted', 'auto-review': 'auto_review', 'auto': 'never'}

    def prepare_api_profile(self, key_file: Path, dest: Path, *,
                            limits: dict | None = None) -> PreparedProfile:
        key = read_api_key(key_file)
        directory, _ = _copy_profile(key_file, dest, None, False, "")
        auth = directory / "auth.json"
        with open(auth, "x", encoding="utf-8", opener=lambda path, flags: os.open(path, flags, 0o600)) as stream:
            json.dump({"auth_mode": "apikey", "OPENAI_API_KEY": key}, stream)
        (directory / "config.toml").write_text(
            'cli_auth_credentials_store = "file"\nforced_login_method = "api"\n')
        return PreparedProfile(directory, self.sandbox_mounts(directory), lambda: [key])

    def _env(self, proxy: str) -> list[str]:
        return [
            "-e", f"{self.credentials.config_env}={self.credentials.mount_point}",
            *(["-e", f"HTTPS_PROXY={proxy}", "-e", f"HTTP_PROXY={proxy}"] if proxy else []),
        ]

    def _opts(self, options: dict[str, Any] | None) -> dict[str, Any]:
        return {**self.default_options, **(options or {})}

    def _config_flags(self, opts: dict[str, Any], limits: dict | None) -> list[str]:
        # A limit the run leaves open passes nothing: the CLI then does what
        # its user's own config says. features.apps is the operator's
        # ChatGPT apps (about a hundred tools, one of them a web search
        # web_search does not govern).
        limits = limits or {}
        # The CLI is the sandbox image's: openrua offers updates, the CLI
        # does not look for them.
        return ["-c", f'model_reasoning_effort="{opts["effort"]}"',
                "-c", "check_for_update_on_startup=false",
                *(["-c", 'web_search="disabled"'] if limits.get("web_search") is False else []),
                *(["-c", "features.apps=false"] if limits.get("account_connectors") is False
                  else [])]

    def launch_argv(self, sandbox: str, prompt: str, model: str, max_turns: int,
                    proxy: str, options: dict[str, Any] | None = None,
                    session_id: str | None = None, resume: bool = False,
                    token_file: str | None = None, limits: dict | None = None,
                    **_: Any) -> list[str]:
        opts = self._opts(options)
        verb = ["exec", "resume", "--last"] if resume else ["exec"]
        return [
            *self.exec_argv(sandbox, self._env(proxy), token_file),
            "codex", *verb,
            "--json",
            "--skip-git-repo-check",
            "--dangerously-bypass-approvals-and-sandbox",
            *_model_args(model),
            *self._config_flags(opts, limits),
            prompt,
        ]

    def interactive_argv(self, sandbox: str, model: str, proxy: str,
                         options: dict[str, Any] | None = None,
                         prompt: str | None = None, limits: dict | None = None,
                         **_: Any) -> list[str]:
        opts = self._opts(options)
        return [
            *self.exec_argv(sandbox, self._env(proxy), interactive=True),
            # --skip-git-repo-check is exec's flag; the interactive CLI refuses it.
            "codex",
            "-C", "/workspace", *_model_args(model), *self._config_flags(opts, limits),
            *([prompt] if prompt else []),
        ]

    def resume_argv(self, sandbox: str, model: str, proxy: str, **kwargs: Any) -> list[str]:
        return [*self.interactive_argv(sandbox, model, proxy, **kwargs), "resume"]

    def conversation(self, sandbox: str, model: str, proxy: str,
                     options: dict[str, Any] | None = None,
                     session_id: str | None = None, limits: dict | None = None,
                     permissions: str | None = None, **_: Any) -> Conversation:
        opts = self._opts(options)
        argv = [*self.exec_argv(sandbox, self._env(proxy), stdin=True),
                self.binary, "app-server", "--listen", "stdio://",
                *self._config_flags(opts, limits)]
        return Conversation(argv, CodexConversation(model, session_id=session_id,
                                                    effort=opts["effort"],
                                                    permissions=self.default_permissions if permissions is None else permissions))

    def model_catalog(self, sandbox: str, model: str, proxy: str, **kwargs):
        connection = self.conversation(sandbox, model, proxy, **kwargs)
        connection.protocol.catalog_only = True
        return connection

    def token_hint(self, token_file: Path | str) -> str:
        return (f"write an API key as umask 077 && printf '{self.token_env}=%s\\n' "
                f"'<key>' > {token_file}")

    def quota_probe_argv(self, model: str) -> list[str]:
        return ["codex", "exec", "--json", "--skip-git-repo-check", "--ephemeral",
                *_model_args(model), "Reply with exactly: OK"]

    def quota_window_open(self, returncode: int, text: str) -> bool:
        return returncode == 0 and "limit" not in text.lower()

    def matches_quota_anomaly(self, text: str) -> bool:
        low = text.lower()
        return any(k in low for k in QUOTA_PHRASES)

    # ---- the session log ---------------------------------------------
    def collect(self, profile_dir: Path, trial_dir: Path) -> list[Path]:
        """Keep the CLI's session log(s) as ``rollout.jsonl``. A resumed
        segment continues the same session file, so one file is the
        rule; several (a fresh session after a lost one) are kept in
        the order they were written."""
        logs = sorted((profile_dir / "sessions").rglob("rollout-*.jsonl"),
                      key=lambda p: p.stat().st_mtime)
        if not logs:
            return []
        out = trial_dir / ROLLOUT
        with out.open("w") as f:
            for log in logs:
                text = log.read_text(errors="replace")
                f.write(text if text.endswith("\n") else text + "\n")
        return [out]

    @staticmethod
    def _rollout(transcript: Path) -> list[dict] | None:
        """Keep the native log intact, but read only this trial's prompts."""
        path = transcript.with_name(ROLLOUT)
        if not path.is_file():
            return None
        prompts = 0
        active = False
        for rec in _iter_records(transcript):
            if rec.get("type") == "turn.started":
                prompts += 1
            elif rec.get("type") in ("item.started", "item.completed", "turn.completed"):
                active = True
        if not active:
            return None
        # Codex appends one task per prompt to a restored session. The
        # transcript spans all segments here, but excludes earlier trials.
        records = list(_iter_records(path))
        starts = [i for i, rec in enumerate(records) if _event(rec) == "task_started"]
        if prompts and len(starts) > prompts:
            return records[starts[-prompts]:]
        return records

    def read_final(self, transcript: Path) -> dict:
        """Totals across every segment. The stream gives the segment
        count, and on its own completed items as turns with
        ``turn.completed`` usage; a rollout beside it gives the finer
        answer, model responses as turns and per-response usage, and
        takes precedence."""
        segments = turns = 0
        thread = None
        by_thread = {}
        details = {}
        for rec in _iter_records(transcript):
            t = rec.get("type")
            if t in ("thread.started", "turn.started", "turn.completed"):
                details.clear()
            elif t == "turn.failed" and _model_unavailable(rec.get("error")):
                details["failure_hint"] = (
                    "Codex could not use the selected model with this account. "
                    "Choose an available model with --model or change it in openrua --setup.")
            if t == "thread.started":
                thread = rec.get("thread_id")
            elif t == "item.completed" and rec.get("item", {}).get("type") in _ACTION_ITEMS:
                turns += 1
            elif t == "turn.completed":
                segments += 1
                # The native CLI reports cumulative usage on resume.
                by_thread[thread or segments] = rec.get("usage")
        usage: dict[str, int] = {}
        for reading in by_thread.values():
            _add(usage, reading)
        rollout = self._rollout(transcript)
        if rollout is not None:
            responses = 0
            fine: dict[str, int] = {}
            for rec in rollout:
                if rec.get("type") == "turn_context":
                    model = (rec.get("payload") or {}).get("model")
                    if isinstance(model, str) and model:
                        details["resolved_model"] = model
                if _event(rec) == "token_count":
                    responses += 1
                elif rec.get("type") == "token_usage_record":
                    _add(fine, rec.get("payload", {}).get("usage"))
            if responses:
                turns, usage = responses, fine
        if not segments and not turns:
            return details
        return {**details, "num_turns": turns, "hit_max_turns": False, "usage": usage or None,
                "segments": segments}

    def read_rate_limits(self, transcript: Path) -> list[dict]:
        """Every rate-limit reading in the rollout, one per model response,
        normalized to ``{window, utilization, resets_at, status, at}``
        like Claude Code's. A window is named by its length (five_hour,
        seven_day, else ``<minutes>_min``); ``status`` speaks the shared
        vocabulary, "allowed" or "rejected" (the CLI's
        ``rate_limit_reached_type`` set means rejected)."""
        rollout = self._rollout(transcript)
        if rollout is None:
            return []
        out: list[dict] = []
        for rec in rollout:
            if _event(rec) != "token_count":
                continue
            limits = rec.get("payload", {}).get("rate_limits") or {}
            at = _iso(rec.get("timestamp"))
            for key in ("primary", "secondary"):
                w = limits.get(key)
                if not w:
                    continue
                minutes = w.get("window_minutes")
                out.append({
                    "window": _WINDOWS.get(minutes, f"{minutes}_min"),
                    "utilization": (w.get("used_percent") or 0) / 100.0,
                    "resets_at": w.get("resets_at"),
                    "status": "rejected" if limits.get("rate_limit_reached_type") else "allowed",
                    "at": at,
                })
        return out

    def assistant_turns_before(self, transcript: Path, wall_unix: float) -> int | None:
        rollout = self._rollout(transcript)
        if rollout is None:
            return None
        n = 0
        for rec in rollout:
            if _event(rec) == "token_count":
                at = _iso(rec.get("timestamp"))
                if at is not None and at <= wall_unix:
                    n += 1
        return n

    def scan_transcript(self, transcript: Path) -> dict:
        ev: dict = {"quota": None, "malformed_lines": 0, "lines": 0,
                    "has_final_result": False, "final_is_error": False,
                    "api_transport_error": False, "logged_out_launch": False}
        try:
            lines = transcript.read_text(errors="replace").splitlines()
        except OSError as e:
            ev["read_error"] = str(e)
            return ev
        for i, line in enumerate(lines, 1):
            if not line.strip():
                continue
            ev["lines"] += 1
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                ev["malformed_lines"] += 1
                continue
            t = rec.get("type", "")
            if t == "turn.completed":
                ev["has_final_result"] = True
                ev["final_is_error"] = False
            elif t in ("turn.failed", "error") or rec.get("item", {}).get("type") == "error":
                text = json.dumps(rec)[:200]
                ev["has_final_result"] = True
                ev["final_is_error"] = True
                ev["final_text"] = text
                low = text.lower()
                if ev["quota"] is None and any(p in low for p in QUOTA_PHRASES):
                    ev["quota"] = {"evidence": f"{transcript.name}:{i}:error", "message": text[:160]}
                ev["logged_out_launch"] |= any(phrase in low for phrase in
                    ('not logged in', 'authentication required', 'authentication failed', 'unauthorized', 'invalid api key', 'refresh token')) or "login" in low and "auth" in low
        return ev

    def quota_since(self, transcript: Path, line: int = 0) -> dict | None:
        try:
            lines = transcript.read_text(errors="replace").splitlines()
        except OSError:
            return None
        # The CLI can retry a failed request and complete the same turn.
        # Only unresolved errors in this segment should end the run.
        for i in range(len(lines) - 1, max(0, line) - 1, -1):
            try:
                event = json.loads(lines[i])
            except json.JSONDecodeError:
                continue
            if not isinstance(event, dict):
                continue
            kind = event.get("type")
            if kind == "turn.completed":
                break
            if kind in ("turn.failed", "error") or (event.get("item") or {}).get("type") == "error":
                if any(p in lines[i].lower() for p in QUOTA_PHRASES):
                    return {"evidence": f"{transcript.name}:{i + 1}:error",
                            "message": lines[i][:160], "resets_at": None}
        return None

    def steps(self, record: dict) -> list[dict]:
        """``agent_message`` items, ``command_execution`` items (started,
        then completed with an exit code) and ``file_change`` items."""
        item = record.get("item") or {}
        event, kind, key = record.get("type"), item.get("type"), item.get("id")
        if event == "item.completed" and kind == "agent_message" and str(item.get("text", "")).strip():
            return [{"kind": "text", "text": item["text"]}]
        if kind == "command_execution" and event in ("item.started", "item.completed"):
            start = {"kind": "start", "id": key, "label": _unwrap(item.get("command", "")),
                     "shell": True}
            if event == "item.started":
                return [start]
            return [start, {"kind": "end", "id": key, "ok": item.get("exit_code") == 0}]
        if event == "item.completed" and kind == "file_change":
            paths = ", ".join(str(c.get("path", "")) for c in item.get("changes") or [])
            return [{"kind": "start", "id": key, "label": f"edit {paths}".strip(), "shell": False},
                    {"kind": "end", "id": key, "ok": item.get("status") == "completed"}]
        return []

    def replay_ops(self, transcript: Path) -> list[dict]:
        """Shell commands in order (``command_execution`` items); file
        changes carry no content in the transcript and are not replayed.
        The stream carries no timing; the rollout does (each tool call
        and its output are stamped), and when its exec calls line up one
        to one with the stream's commands each gets its duration, the
        bound a replay puts on it."""
        ops: list[dict] = []
        for rec in _iter_records(transcript):
            item = rec.get("item", {})
            if rec.get("type") == "item.completed" and item.get("type") == "command_execution":
                ops.append({"kind": "shell", "command": item.get("command", ""),
                            "output": item.get("aggregated_output", ""), "duration_s": 0.0})
        rollout = self._rollout(transcript)
        if rollout is not None:
            durations = _exec_durations(rollout)
            if len(durations) == len(ops):
                for op, d in zip(ops, durations):
                    op["duration_s"] = d
        return ops


def _unwrap(command: str) -> str:
    """The command as the agent wrote it: Codex runs each one as
    ``/bin/bash -lc '<command>'``."""
    try:
        words = shlex.split(command)
    except ValueError:
        return command
    if len(words) == 3 and words[0].rsplit("/", 1)[-1] == "bash" and words[1] == "-lc":
        return words[2]
    return command


def _exec_durations(rollout: list[dict]) -> list[float]:
    """Seconds from each exec tool call to its output, in call order,
    from the rollout's stamped ``custom_tool_call`` /
    ``custom_tool_call_output`` items matched by ``call_id``."""
    started: dict[str, float] = {}
    order: list[str] = []
    ended: dict[str, float] = {}
    for rec in rollout:
        if rec.get("type") != "response_item":
            continue
        p = rec.get("payload") or {}
        at = _iso(rec.get("timestamp"))
        if p.get("type") == "custom_tool_call" and p.get("name") == "exec" and at is not None:
            started[p.get("call_id")] = at
            order.append(p.get("call_id"))
        elif p.get("type") == "custom_tool_call_output" and at is not None:
            ended[p.get("call_id")] = at
    return [max(0.0, ended[c] - started[c]) for c in order if c in ended]


def _add(total: dict[str, int], usage: dict | None) -> None:
    """Sum a usage record's numeric fields into ``total``."""
    for k, v in (usage or {}).items():
        if isinstance(v, (int, float)):
            total[k] = total.get(k, 0) + v


def _event(rec: dict) -> str | None:
    """The event name of a rollout ``event_msg`` line, else None."""
    if rec.get("type") != "event_msg":
        return None
    return (rec.get("payload") or {}).get("type")


def _iso(stamp: str | None) -> float | None:
    """A rollout timestamp (RFC 3339, Z) as unix seconds, else None."""
    if not stamp:
        return None
    try:
        return datetime.fromisoformat(stamp.replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def _iter_records(transcript: Path):
    try:
        with transcript.open(errors="replace") as stream:
            for line in stream:
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue
    except OSError:
        return


HOOKS = Codex
