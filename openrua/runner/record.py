"""What a trial writes: provenance, secret scrubbing, the commands.sh
extract, and every file under a trial directory.

This module is the only writer under ``runs/``. Where and when to write
is the runner's decision and arrives as path parameters; what the files
say is decided here. Success predicates belong to the benchmark's own
code in the bridge and never appear on the agent's surface.

Leaf: no openrua imports. The agent, the workspace template hash, the
prompt text and the code root are handed in by the runner.
"""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import platform
import shlex
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable

import yaml

from openrua import __version__ as openrua_version


def secret_strings(creds_dir: Path, *, strict: bool = False) -> list[str]:
    """Every long string value in the credential files = a secret.

    Strict reads fail when existing files cannot be read or parsed, so a
    caller about to publish data can refuse an incomplete redaction list.
    An absent profile directory still supplies no credentials.
    """
    secrets: list[str] = []
    if strict:
        try:
            files = [f for f in creds_dir.iterdir() if f.name.endswith('.json')]
        except FileNotFoundError:
            return []
    else:
        files = creds_dir.glob("*.json")
    for f in files:
        try:
            blob = json.loads(f.read_text())
        except Exception:  # noqa: BLE001
            if strict:
                raise
            continue

        def walk(v):
            if isinstance(v, dict):
                for x in v.values():
                    walk(x)
            elif isinstance(v, list):
                for x in v:
                    walk(x)
            elif isinstance(v, str) and len(v) >= 20:
                secrets.append(v)

        walk(blob)
    return secrets


def secret_strings_from_env_file(path: Path, *, strict: bool = False) -> list[str]:
    """The values in a KEY=value env file = secrets, same rule as above.

    Used for the sandbox's minted auth token, which lives in a file rather
    than in the credential JSONs. Short values are skipped for the same
    reason secret_strings() skips them: a two-character value scrubbed out
    of a transcript would mangle it.
    """
    try:
        text = path.read_text()
    except OSError:
        if strict:
            raise
        return []
    out = []
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        value = line.split("=", 1)[1].strip()
        if len(value) >= 20:
            out.append(value)
    return out


def scrub_file(path: Path, secrets: list[str]) -> None:
    """Redact known secret strings before anything enters the record (the
    agent can print its own configuration). Byte-wise, so a binary file
    that carries none is left as it is."""
    if not path.is_file() or path.is_symlink() or not secrets:
        return
    data = path.read_bytes()
    out = data
    for s in secrets:
        out = out.replace(s.encode(), b"[REDACTED]")
    if out != data:
        mode = path.stat().st_mode & 0o777
        fd, temporary = tempfile.mkstemp(prefix='.redact-', dir=path.parent)
        try:
            with os.fdopen(fd, 'wb') as stream:
                stream.write(out)
            os.chmod(temporary, mode)
            os.replace(temporary, path)
        finally:
            Path(temporary).unlink(missing_ok=True)


def scrub_value(value, secrets: list[str]):
    """Redact known secrets before structured results reach a caller."""
    if isinstance(value, str):
        for secret in secrets:
            value = value.replace(secret, '[REDACTED]')
    elif isinstance(value, list):
        value = [scrub_value(item, secrets) for item in value]
    elif isinstance(value, dict):
        value = {key: scrub_value(item, secrets) for key, item in value.items()}
    return value


def scrub_tree(root: Path, secrets: list[str]) -> None:
    """scrub_file over every file under ``root`` (the archived workspace:
    the agent can copy its own environment into a file there)."""
    if not root.is_dir():
        return
    for p in root.rglob("*"):
        if p.is_file() and not p.is_symlink():
            scrub_file(p, secrets)


def _heredoc_marker(content: str) -> str:
    """A terminator line guaranteed absent from the content."""
    m = "OPENRUA_EOF"
    while m in content:
        m += "_X"
    return m


def _write_as_command(path: str, content: str) -> str:
    q = shlex.quote(path)
    m = _heredoc_marker(content)
    nl = "" if (not content or content.endswith("\n")) else "\n"
    return (f"mkdir -p \"$(dirname {q})\"\n"
            f"cat > {q} <<'{m}'\n{content}{nl}{m}")


def _edit_as_command(op: dict) -> str:
    payload = repr(json.dumps({
        "file_path": op.get("path", ""),
        "old_string": op.get("old", ""),
        "new_string": op.get("new", ""),
        "replace_all": bool(op.get("replace_all")),
    }))
    m = _heredoc_marker(payload)
    return (f"python3 - <<'{m}'\n"
            "import json\n"
            f"op = json.loads({payload})\n"
            "p = op['file_path']\n"
            "body = open(p).read()\n"
            "assert op['old_string'] in body, 'edit target not found: ' + p\n"
            "n = -1 if op['replace_all'] else 1\n"
            "open(p, 'w').write(body.replace(op['old_string'], op['new_string'], n))\n"
            f"{m}")


OP_MARKER = "# openrua op "
RAN_MARK = "  ran "     # the marker line's trailing "  ran 12.3s": how long it took the agent
OUTPUT_HEAD = 4000  # characters of an operation's output kept in ops.jsonl


def as_command(op: dict) -> str | None:
    """One operation as the shell that performs it: a shell command
    verbatim, a write or an edit as a here-doc. None for anything
    without a world effect."""
    kind = op.get("kind")
    if kind == "write":
        return _write_as_command(op.get("path", ""), op.get("content", ""))
    if kind == "edit":
        return _edit_as_command(op)
    if kind == "shell" and op.get("command"):
        return op["command"]
    return None


def extract_commands(transcript: Path, out: Path, agent) -> None:
    """The agent's world-facing operations in order, every detour
    included: shell commands verbatim, writes and edits as shell
    here-docs (agents keep scripts in the sandbox's /tmp, which is not
    in the archived workspace); reads are not extracted (no world
    effect; they stay in the transcript). A ``# openrua op N`` line
    opens each operation, which is how ``--operator script`` replays
    the file one operation at a time; ``ran 12.3s`` on that line is how
    long the operation took the agent, the replay's bound for it (the
    agent's tool cut a command that never returned; a bare bash would
    wait for it forever).

    Evidence first; the same file feeds ``--operator script`` for
    open-loop replay. The agent ran closed-loop, so an identical outcome
    is likely under a paused clock and a seeded reset, never guaranteed.
    No ``set -e``: the agent's commands failed and moved on, and the
    replay does the same. Transcript parsing is the agent's hook."""
    if not transcript.exists():
        return
    lines = ["#!/usr/bin/env bash",
             f"# auto-extracted from {transcript.name} "
             "(shell + write/edit condensate)", ""]
    for i, op in enumerate(agent.replay_ops(transcript)):
        cmd = as_command(op)
        if cmd is None:
            continue
        ran = op.get("duration_s")
        mark = f"{OP_MARKER}{i}" + (f"{RAN_MARK}{ran:.1f}s" if ran else "")
        lines += [mark, cmd, ""]
    out.write_text("\n".join(lines))


def write_ops(trial_dir: Path, ops: Iterable[dict]) -> Path:
    """``ops.jsonl``: the timed operation stream a demo is rendered from.
    One line per operation: ``i``, ``kind``, the shell text (``command``),
    the output's head and the wall times ``t0``/``t1`` at which it ran.
    From a transcript the times are the agent's; from a script replay
    the operator's own."""
    path = trial_dir / "ops.jsonl"
    with path.open("w") as f:
        for i, op in enumerate(ops):
            cmd = as_command(op)
            if cmd is None:
                continue
            f.write(json.dumps({
                "i": i, "kind": op.get("kind"), "command": cmd,
                "output": str(op.get("output", ""))[:OUTPUT_HEAD],
                "t0": op.get("t0"), "t1": op.get("t1"),
            }) + "\n")
    return path


def provenance(cfg_path: Path, cfg: dict, args, agent, template_hash: str,
               prompt: str, code_root: Path, proxy_image: str,
               resume_prompt: str | None = None) -> dict:
    """The reproduction record. ``prompt`` is the same string the launcher
    formats (the runner passes the selected template); ``resume_prompt``
    is the other string an agent can be shown, the one a trial resumed
    after a quota wall receives, pinned for the same reason."""

    def sh(cmd: list[str]) -> str:
        # Provenance must never kill a trial: a probe that fails records
        # "unavailable".
        try:
            return subprocess.run(cmd, capture_output=True, text=True).stdout.strip()
        except OSError:
            return "unavailable"

    # The images this trial actually ran in: the agent's toolchain
    # (sandbox) and the proxy are experiment conditions as much as the
    # robot image, and the robot image holds the benchmark content
    # itself (tasks, predicates, the vendored forks at their pinned
    # commits): its digest pins that whole chain.
    backend = cfg.get("machine", {}).get("backend", {})
    image = backend.get("image") or ""
    sandbox_image = backend.get("sandbox_image") or ""
    return {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "openrua_version": openrua_version,
        # A git commit when the code runs from a checkout (editable
        # install); "unavailable" from a wheel, where the version above
        # is the pin.
        "openrua_commit": sh(["git", "-C", str(code_root), "rev-parse", "HEAD"]),
        "git_dirty": bool(sh(["git", "-C", str(code_root), "status", "--porcelain"])),
        # Software rendering runs at host speed (llvmpipe scales with
        # cores); where a trial ran is a condition.
        "host": {"hostname": platform.node(), "cpu_count": os.cpu_count()},
        "ros_domain": getattr(args, "ros_domain", None),
        "sim_image": image,
        "sim_image_digest": sh(
            ["docker", "image", "inspect", "--format", "{{.Id}}", image]
        ),
        "sandbox_image_digest": sh(
            ["docker", "image", "inspect", "--format", "{{.Id}}", sandbox_image]
        ),
        "proxy_image_digest": sh(
            ["docker", "image", "inspect", "--format", "{{.Id}}", proxy_image]
        ),
        # Render device: physics is CPU either way, so results are
        # comparable across devices; recorded so nobody digs it out of
        # bridge.log.
        "gpu_render": bool(backend.get("gpus", False)),
        # Camera recording renders every step and costs wall clock, so a
        # recorded trial says so: None = off, [] = the profile's
        # cameras.record, else the names given.
        "record": (None if getattr(args, "record", None) is None
                   else list(args.record)),
        "record_every": int(getattr(args, "record_every", 1) or 1),
        "record_wait": getattr(args, "record_wait", None),
        "record_fps": getattr(args, "record_fps", None),
        "export_camera_videos": not getattr(args, "no_video", False),
        # Whatever answers to `docker` on this host (Docker Engine or a
        # podman with its docker-compatible command); one string as the
        # engine prints it, plus the flags the sandbox container took.
        "container_engine": sh(["docker", "--version"]) or "unavailable",
        "sandbox_run_args": list(cfg.get("sandbox", {}).get("run_args", [])),
        # Relative to where the run was started when it lives there
        # (records keep no absolute paths they can avoid); a bundled
        # config records its package path.
        "config_file": str(cfg_path.relative_to(Path.cwd())
                           if cfg_path.is_relative_to(Path.cwd())
                           else cfg_path),
        "config_sha256": hashlib.sha256(cfg_path.read_bytes()).hexdigest(),
        "prompt_sha256": hashlib.sha256(prompt.encode()).hexdigest(),
        # Hashed separately rather than blended into prompt_sha256: each
        # field then names exactly the text it pins, and the opening
        # prompt's hash keeps the meaning it has always had.
        "resume_prompt_sha256":
            hashlib.sha256(resume_prompt.encode()).hexdigest()
            if resume_prompt is not None else None,
        "workspace_template_sha256": template_hash,
        # The version that ran is read inside each trial's sandbox and
        # recorded there (agent_version); the pin, if any, is the config's.
        "agent_cli": {"name": agent.name, "version_pin": agent.version},
        "operator": args.operator,
        "task_suite": args.task_suite,
        "task_ids": args.task_ids,
        "seeds": args.seeds,
        "wall_clock_cap_min": args.wall_clock_min,
    }


def write_config(trial_dir: Path, cfg: dict) -> Path:
    """The trial's resolved config, computed once by the runner and
    written here as the file every party reads (workspace seeding, the
    robot's bring-up, the bridge)."""
    path = trial_dir / "config.yaml"
    path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    return path


def write_result(trial_dir: Path, record: dict) -> None:
    """Replace a result only after the complete new record is durable."""
    write_json(trial_dir / 'result.json', record)


def write_json(path: Path, record: dict, *, replace: bool = True) -> None:
    """Publish a complete, durable record, optionally only if absent."""
    data = json.dumps(record, indent=2) + "\n"
    fd, temporary = tempfile.mkstemp(prefix=f'.{path.stem}-', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        if replace:
            os.replace(temporary, path)
        else:
            try:
                os.link(temporary, path)
            except FileExistsError:
                return
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        Path(temporary).unlink(missing_ok=True)


def session_provenance(robot_file: Path | None, cfg: dict, code_root: Path,
                       agent_cli: dict | None = None, limits: dict | None = None) -> dict:
    """What an interactive session ran with, for comparing sessions later:
    OpenRUA's version and commit, the robot's config file (its hash, and
    the commit of the repository it lives in, which on a real robot holds
    the driver too), the images, the agent CLI as the sandbox reports it,
    and what the agent could reach."""
    def sh(cmd: list[str]) -> str:
        try:
            return subprocess.run(cmd, capture_output=True, text=True).stdout.strip()
        except OSError:
            return "unavailable"

    def git(where: Path) -> dict:
        commit = sh(["git", "-C", str(where), "rev-parse", "HEAD"])
        if not commit:
            return {}
        return {"commit": commit,
                "dirty": bool(sh(["git", "-C", str(where), "status", "--porcelain", "--", "."]))}

    from openrua import __version__
    out = {"created_utc": datetime.now(timezone.utc).isoformat(),
           "openrua_version": __version__, "openrua": git(code_root)}
    if robot_file is not None:
        out["robot_config"] = {"file": str(robot_file),
                               "sha256": hashlib.sha256(robot_file.read_bytes()).hexdigest(),
                               **git(robot_file.parent)}
    backend = cfg.get("machine", {}).get("backend", {})
    for key in ("image", "sandbox_image"):
        if backend.get(key):
            out[key] = {"name": backend[key], "id": sh(
                ["docker", "image", "inspect", "--format", "{{.Id}}", backend[key]])}
    if agent_cli is not None:
        out["agent_cli"] = agent_cli
    if limits is not None:
        out["limits"] = limits
    return out


def write_trial_provenance(trial_dir: Path, prov: dict) -> None:
    write_json(trial_dir / 'provenance.json', prov)


def write_run_config(run_dir: Path, prov: dict) -> None:
    """Run-level config.json is write-once (concurrent single-trial
    runners must not rewrite each other's copy); the per-execution record
    is each trial's provenance.json."""
    write_json(run_dir / 'config.json', prov, replace=False)


def write_run_summary(run_dir: Path) -> Path | None:
    """``SUMMARY.md`` for a run, regenerated from the artifacts under it
    (the run's config.json and every trial's result.json), so it is
    always a faithful view and never a second record. Written atomically:
    concurrent single-trial runners share a run directory."""
    cfg_file = run_dir / "config.json"
    if not cfg_file.is_file():
        return None
    prov = json.loads(cfg_file.read_text())
    # Lock before scanning so an older snapshot cannot replace a newer one.
    with (run_dir / ".summary.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        return _write_run_summary_locked(run_dir, prov)


def _write_run_summary_locked(run_dir: Path, prov: dict) -> Path:
    rows = []
    for result in sorted(run_dir.glob("trials/*/seed*/result.json")):
        try:
            r = json.loads(result.read_text())
        except (OSError, json.JSONDecodeError):
            continue
        meta = r.get("operator_meta") or {}
        rows.append({
            "suite": r.get("task_suite", result.parents[1].name.rsplit("-", 1)[0]),
            "task": r.get("task_id"), "seed": r.get("init_state_id"),
            "success": r.get("success"), "termination": r.get("termination"),
            "custom_task": "scene_task_language" in r,
            "wall_s": r.get("wall_seconds"), "turns": meta.get("num_turns"),
            "model": meta.get("resolved_model") or meta.get("model"), "agent_version": r.get("agent_version"),
            "anomaly": r.get("anomaly"),
        })
    scored = [x for x in rows if x["success"] is not None]
    successes = sum(1 for x in scored if x["success"])
    agent = prov.get("agent_cli", {})
    cfg = prov.get("config", {})
    custom = any(x["custom_task"] for x in rows)
    models = dict.fromkeys(x["model"] for x in rows if isinstance(x["model"], str) and x["model"])
    model = ", ".join(models) or cfg.get("agent", {}).get("model") or "?"
    version = agent.get("version_pin") or next(
        (x["agent_version"] for x in rows if x.get("agent_version")), "")
    lines = [f"# {run_dir.name}", "",
             f"- benchmark: {cfg.get('task', {}).get('benchmark', '?')}",
             f"- config: `{prov.get('config_file', '?')}` (sha256 {str(prov.get('config_sha256', ''))[:12]})",
             f"- agent: {agent.get('name', '?')} {version}, model "
             f"{model}, operator {prov.get('operator', '?')}",
             f"- code: openrua {prov.get('openrua_version', '?')} @ "
             f"{str(prov.get('openrua_commit', ''))[:12]}"
             f"{' (dirty)' if prov.get('git_dirty') else ''}",
             f"- images: robot {prov.get('sim_image', '?')} "
             f"{str(prov.get('sim_image_digest', ''))[:19]}, sandbox "
             f"{str(prov.get('sandbox_image_digest', ''))[:19]}, proxy "
             f"{str(prov.get('proxy_image_digest', ''))[:19]}",
             f"- trials: {len(rows)} recorded; "
             + ("scene goals: " if custom and scored else "")
             + (f"{successes}/{len(scored)} succeeded" if scored else "no automatic verdict")
             + f"; {sum(1 for x in rows if x['anomaly'])} anomalies", "",
             *(["Success measures the original scene goal. Your custom task is unscored.", ""] if custom else []),
             f"| suite | task | seed | {'scene success' if custom else 'success'} | termination | wall s | turns |",
             "|---|---|---|---|---|---|---|"]
    for x in rows:
        success = {True: "yes", False: "no", None: "n/a"}[x["success"]]
        lines.append(f"| {x['suite']} | {x['task']} | {x['seed']} | {success} | "
                     f"{x['termination']} | {x['wall_s']} | {x['turns'] if x['turns'] is not None else ''} |")
    anomalies = [x for x in rows if x["anomaly"]]
    if anomalies:
        lines += ["", "## Anomalies", ""]
        lines += [f"- {x['suite']} task {x['task']} seed {x['seed']}: {x['anomaly']}"
                  for x in anomalies]
    out = run_dir / "SUMMARY.md"
    tmp = run_dir / ".SUMMARY.md.tmp"
    tmp.write_text("\n".join(lines) + "\n")
    tmp.replace(out)
    return out


def archive_prior_attempt(trial_dir: Path, keep: Iterable[Path] = ()) -> Path | None:
    """Move any existing trial artifacts into attempts/attempt-NNNN before
    a rerun writes new ones. Evidence is never overwritten: the top level
    is always the latest attempt, superseded ones move down. ``keep``
    names entries that belong to the attempt about to run rather than
    to a previous one (its claim on the directory); they stay in place."""
    if not trial_dir.exists():
        return None
    kept = {Path(k).name for k in keep} | {"attempts"}
    entries = [p for p in trial_dir.iterdir() if p.name not in kept]
    if not any(p.name in ("result.json", "transcript.jsonl") for p in entries):
        return None
    attempts = trial_dir / "attempts"
    attempts.mkdir(exist_ok=True)
    n = len(list(attempts.glob("attempt-*"))) + 1
    dest = attempts / f"attempt-{n:04d}"
    dest.mkdir()
    for p in entries:
        p.rename(dest / p.name)
    return dest


def finalize_trial(trial_dir: Path, agent, secrets: list[str],
                   profile_dir: Path | None = None) -> None:
    """After a trial: let the agent keep what it wants from its sandbox
    profile directory (``agent.collect``; the caller discards the
    directory afterwards), scrub secrets from everything the agent or
    the sim could have echoed, then extract the replay script and the
    timed operation stream from the transcript (an operator that wrote
    ``ops.jsonl`` itself has no transcript)."""
    transcript = trial_dir / "transcript.jsonl"
    kept = agent.collect(profile_dir, trial_dir) if profile_dir is not None else []
    for path in kept:
        scrub_file(Path(path), secrets)
    scrub_file(transcript, secrets)
    scrub_file(trial_dir / "bridge.log", secrets)
    scrub_file(trial_dir / 'frames' / 'camera.log', secrets)
    scrub_tree(trial_dir / "workspace", secrets)
    if transcript.exists():
        extract_commands(transcript, trial_dir / "commands.sh", agent)
        write_ops(trial_dir, agent.replay_ops(transcript))
