"""Inspect or stop an exec attempt after its runner has disappeared.

Only a host record authorizes cleanup. A project, writable by the agent,
can identify the run directory but cannot supply a PID or a Docker ID.
"""
from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import uuid

from openrua.runner import record
from openrua.sandbox.down import stop_processes


def _path(home, run):
    if run.is_symlink():
        raise ValueError("Use the original run directory, not a symlink.")
    key = hashlib.sha256(os.fsencode(os.path.abspath(run))).hexdigest()
    return home / "exec" / key / "resources.json"


def _process(pid):
    """Linux boot and start ticks identify a process even after PID reuse."""
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    except FileNotFoundError:
        return None
    if fields[0] in ("Z", "X"):
        return None
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    return [pid, boot, fields[19]]


def _alive(identity):
    return identity is not None and _process(identity[0]) == identity


def _interrupt(identity):
    """Pin the process before checking identity. Never signal a reused PID."""
    try:
        if hasattr(os, "pidfd_open"):
            fd = os.pidfd_open(identity[0])
        else:
            # Some Python builds omit pidfd_open even on a capable host.
            import ctypes
            libc = ctypes.CDLL(None, use_errno=True)
            if not hasattr(libc, "pidfd_open"):
                raise RuntimeError("Cannot pin the driver process. Check the launcher on this host.")
            fd = libc.pidfd_open(identity[0], 0)
            if fd < 0:
                raise OSError(ctypes.get_errno(), "Cannot pin the driver process")
    except ProcessLookupError:
        return
    try:
        if _alive(identity):
            signal.pidfd_send_signal(fd, signal.SIGINT)
    finally:
        os.close(fd)


def _docker(*args, timeout=15):
    result = subprocess.run(["docker", *args], text=True, capture_output=True, timeout=timeout)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "Docker did not answer")
    return result.stdout


def _engine():
    try:
        identity = _docker("info", "--format", "{{.ID}}").strip()
    except RuntimeError:
        # Podman's docker-compatible CLI identifies a local container store.
        if "podman" not in _docker("--version").lower():
            raise
        identity = _docker("info", "--format", "{{.Host.Hostname}}:{{.Store.GraphRoot}}").strip()
    if not identity or identity == "<no value>":
        raise RuntimeError("Docker did not identify the engine. Check docker info.")
    return identity


def _containers(label):
    rows = _docker("ps", "--all", "--no-trunc", "--filter", f"label={label}",
                   "--format", "{{.ID}} {{.Names}} {{.State}}")
    return {name: (cid, state) for cid, name, state in (line.split() for line in rows.splitlines())}


class Resources:
    def __init__(self, path, facts):
        self.path = path
        self.facts = facts
        self.label = facts["label"]

    def started(self, proc):
        # The simulator is a labeled container. Its attached Docker client
        # exits on pipe EOF and needs no host signal.
        if proc is not None and self.facts["driver"] != "sim":
            identity = _process(proc.pid)
            if identity is None:
                raise RuntimeError("Driver exited during startup. Check bridge.log.")
            self.facts["launcher"] = identity
        self.facts["started"] = True
        record.write_json(self.path, self.facts)

    def finished(self):
        self.facts["finished"] = True
        record.write_json(self.path, self.facts)


def check_home(home, project):
    if home.resolve().is_relative_to(project):
        raise ValueError("Keep the OpenRUA home outside the writable project. "
                         "Use openrua --home /path/outside/project exec ...")


def register(home, run, sandbox, machine, project):
    path = _path(home, run)
    check_home(home, project)
    check_home(path, project)
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    backend = machine["backend"]
    launch = backend.get("launch") or ""
    driver = "external"
    if backend.get("kind") == "sim":
        driver = "sim"
    elif launch:
        driver = "managed" if "{run_label}" in launch else "script"
        if backend.get("image"):
            driver = "image"
    facts = dict(host=socket.gethostname(), engine=_engine(), runner=_process(os.getpid()), driver=driver,
                 sandbox=sandbox, label="openrua.exec=" + uuid.uuid4().hex,
                 timeout=backend.get("stop_timeout_s", 30))
    if not facts["runner"]:
        raise RuntimeError("Cannot identify the exec process on this host")
    if path.exists() and inspect_run(home, run)["state"] != "released":
        raise RuntimeError(f"An earlier run still owns this path. Inspect it with openrua ps --run {run}")
    record.write_json(path, facts)
    return Resources(path, facts)


def _stop(facts, containers):
    """End command producers first. Let project launchers release their own drivers."""
    problems = []
    sandbox = containers.get(facts["sandbox"])
    if sandbox and sandbox[1] == "running":
        cid = sandbox[0]
        try:
            stop_processes(cid)
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            problems.append(str(exc))
    if sandbox:
        try:
            _docker("rm", "-f", sandbox[0])
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            problems.append(str(exc))
    launcher = facts.get("launcher")
    if _alive(launcher):
        _interrupt(launcher)
        deadline = time.monotonic() + facts["timeout"]
        while _alive(launcher) and time.monotonic() < deadline:
            time.sleep(.1)
    # With backend.image the launcher is an attached Docker client. It waits for
    # the container to exit, even when the driver ignores the interrupt.
    if facts["driver"] in ("image", "sim") or (facts["driver"] == "managed" and not _alive(launcher)):
        grace = math.ceil(facts["timeout"])
        for name, (cid, state) in _containers(facts["label"]).items():
            if name == facts["sandbox"]:
                continue
            try:
                if state == "running":
                    _docker("stop", "--time", str(grace), cid, timeout=grace + 10)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                problems.append(str(exc))
        for cid, state in _containers(facts["label"]).values():
            if state in ("exited", "created"):
                _docker("rm", cid)
    return problems


def inspect_run(home, run, *, stop=False):
    path = _path(home, run)
    if not path.is_file():
        raise ValueError(f"No local exec record for {run}. Check the run directory and --home.")
    with (path.parent / "lock").open("a") as directory:
        fcntl.flock(directory, fcntl.LOCK_EX | fcntl.LOCK_NB)
        facts = json.loads(path.read_text())
        if facts["host"] != socket.gethostname():
            raise ValueError("Inspect this run on its original host.")
        owner = not facts.get("finished") and _alive(facts["runner"])
        if stop and owner:
            raise ValueError("The runner is still active. Use Ctrl-C in its terminal.")
        if facts.get("engine") != _engine():
            raise ValueError("Cannot confirm the original Docker engine. Check the local Docker context.")
        containers = _containers(facts["label"])
        problems = []
        if stop:
            problems = _stop(facts, containers)
            containers = _containers(facts["label"])
        launcher = _alive(facts.get("launcher"))
        if facts["driver"] == "script":
            problems.append("The project launcher does not label its drivers. Check them independently.")
        if not owner and not (facts.get("started") or facts.get("finished")):
            problems.append("Startup was interrupted before the runner could confirm ownership. "
                            "Check docker ps -a for containers that started late.")
        if owner:
            state = "running"
        elif containers or launcher:
            state = "orphaned"
        else:
            state = "unconfirmed" if problems else "released"
        report = dict(state=state, driver=facts["driver"], launcher=launcher,
                      containers={name: state for name, (_, state) in containers.items()},
                      problems=problems)
        if stop:
            if state == "released":
                facts["finished"] = True
            facts["recovery"] = {**report, "checked_at": time.time()}
            record.write_json(path, facts)
        return report
