"""Let another client end resources through the process that owns their handles.

Native terminal sessions need resource control without a managed conversation.
The existing local HTTP transport handles authentication and request lifetime.
"""

from __future__ import annotations

import asyncio
import fcntl
import hashlib
import logging
import os
import re
import secrets
import shlex
import subprocess
from contextlib import asynccontextmanager, contextmanager
from pathlib import Path
from typing import Callable

from openrua.config import paths, projects
from openrua.errors import UnavailableError, UsageError
from openrua.runner import live_state as state, service
from openrua.sessions.client import write_endpoint
from openrua.sessions.http import LocalServer


@contextmanager
def project_start(home: Path, project: Path, *, shared=False):
    """Serialize startup until the session owner has published its project record."""
    # Two terminals can both see an empty project before either owner publishes its state.
    directory = paths.home(home) / "launches"
    directory.mkdir(parents=True, exist_ok=True)
    key = hashlib.sha256(os.fsencode(projects.resolve(project))).hexdigest()
    with (directory / f"{key}.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            # A detached native owner inherits the lock for its whole lifetime.
            if shared:
                check_shared_start(home, project)
            raise UnavailableError("Another terminal is starting this project.",
                                   hint="Wait for startup to finish, then try again.") from exc
        if shared:
            check_shared_start(home, project)
        yield lock


def check_shared_start(home: Path, project: Path) -> None:
    """Leave a native session's robot with its current owner."""
    if names := native_sessions(home, project, warn=logging.getLogger(__name__).warning):
        location = [] if home == paths.home() else ["--home", str(home)]
        check = shlex.join(["openrua", *location, "ps", "--name", names[0]])
        stop = shlex.join(["openrua", *location, "down", "--name", names[0]])
        raise UnavailableError(
            f"Native session {names[0]} may still be using this project's robot.",
            hint=f"Check it with {check}. When you are ready to release its resources, run {stop}.")


@contextmanager
def terminal_lock(directory: Path, *, switch=False):
    """Keep a switch exclusive until publication, including the terminal's exit prompt."""
    hint = f"Check the session with openrua ps --name {directory.name}. To stop it, run openrua down --name {directory.name}."
    try:
        lock = (directory / "terminal.lock").open("a")
    except OSError as exc:
        raise UnavailableError(f"Cannot open the session lock. {exc}", hint=hint) from exc
    with lock:
        try:
            fcntl.flock(lock, (fcntl.LOCK_EX if switch else fcntl.LOCK_SH) | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise UnavailableError("Close the open terminals before switching agents." if switch else
                                   "An agent switch is in progress. Wait for it to finish.", hint=hint) from exc
        except OSError as exc:
            raise UnavailableError(f"Cannot lock the session. {exc}", hint=hint) from exc
        yield


class ResourceControl:
    def __init__(self, stop: Callable[[], None], stopped=None, handoff=None):
        self.handoff = handoff
        self.switching = False
        self._stopped = stopped
        self._stop = stop
        self._gate = asyncio.Lock()
        self.closed = False

    def snapshot(self) -> dict:
        reason = None
        if self.switching:
            reason = "Changing the agent sandbox. Wait for the switch to finish."
        elif self._gate.locked():
            reason = "Session shutdown is in progress. Wait for it to finish."
        elif self.handoff and self.handoff.pending:
            reason = f"Sandbox cleanup is incomplete. Run openrua down --name {self.handoff.name}."
        elif self._stopped and not self.closed:
            reason = self._stopped()
        return {"state": {"closed": self.closed, "mode": "native-terminal", "failure": reason}}

    async def switch(self, body):
        async with self._gate:
            if self.closed:
                raise RuntimeError("The session has ended.")
            if self._stopped and (reason := self._stopped()):
                raise RuntimeError(reason)
            self.switching = True
            try:
                return await asyncio.to_thread(self.handoff, **body)
            except Exception as exc:
                hint = getattr(exc, "hint", "")
                raise RuntimeError(f"{exc} {hint}".strip()) from exc
            finally:
                self.switching = False

    async def end(self) -> None:
        async with self._gate:
            if not self.closed:
                await asyncio.to_thread(self._stop)
                self.closed = True


@asynccontextmanager
async def serve_control(stop: Callable[[], None], directory: Path, *, stopped=None, handoff=None):
    """Publish a resource-only endpoint and retain all other session files.

    The caller supplies an already owned stop operation. A failed stop leaves
    the endpoint record for inspection; it never implies a successful shutdown.
    """
    control = ResourceControl(stop, stopped, handoff)
    server = None
    endpoint = directory / "control.json"
    published = False
    try:
        server = LocalServer(None, control.end, secrets.token_urlsafe(32), snapshot=control.snapshot,
                             actions={"switch-agent": control.switch} if handoff else None)
        write_endpoint(endpoint, server.url, server.token)
        published = True
        server.start()
        yield control, server
    finally:
        try:
            if server:
                await server.close()
        finally:
            await control.end()
            if published:
                endpoint.unlink(missing_ok=True)


def native_sessions(home: Path, project: Path | None = None, *, before_start=False,
                    warn: Callable[[str], None] | None = None) -> list[str]:
    """Find native sessions locally. Verify only the selected one before opening."""
    try:
        directory = projects.resolve(project) if project is not None else None
        identity = state.project_identity(directory) if directory and directory.exists() else None
        root = str(directory) if directory else None
    except (ValueError, OSError) as exc:
        raise UsageError(str(exc)) from exc
    found = []
    for directory in paths.sandboxes_dir(home).glob("*"):
        shared = (directory / "endpoint.json").exists()
        if shared and not before_start:
            continue
        control = directory / "control.json"
        record = directory / "state.yaml"
        if not control.is_file() and not record.is_file():
            continue
        try:
            facts = state.load(directory.name, home, require_running=False)
            modified = record.stat().st_mtime
        except (UnavailableError, UsageError, OSError) as exc:
            if warn:
                warn(f"Cannot identify the session in {directory}. Check its state.yaml.")
            elif control.is_file():
                raise UnavailableError(f"Cannot identify the session in {directory}.",
                                       hint="Check its state.yaml or choose another session with --name.") from exc
            continue
        # A shared owner can be between connection setup and driver startup.
        if facts.get("status") == "stopped" and not shared:
            continue
        if shared or facts.get("interactive") or facts.get("backend") == "connect":
            if before_start and root and facts.get("project") == root:
                location = [] if home == paths.home() else ["--home", str(home)]
                command = shlex.join(["openrua", *location, "session", "--name", directory.name])
                resume = shlex.join(["openrua", *location, "-C", root, "--resume", directory.name])
                raise UnavailableError(
                    f"Shared session {directory.name} in this project may still be using the robot.",
                    hint=f"Check it with {command} status. To return to shared chat, use {resume}. "
                         f"To release its resources, run {command} end. "
                         "If the service is unreachable, check the original session and drivers before starting again.")
            continue
        # A renamed workspace can still be mounted in the original session.
        moved = identity is not None and facts.get("project_identity") == identity
        if root is not None and facts.get("project") != root and not moved:
            project_path = facts.get("project")
            if control.is_file() and not (isinstance(project_path, str) and project_path):
                if warn:
                    warn(f"Session {directory.name} has no recorded project.")
                    continue
                raise UnavailableError(f"Session {directory.name} has no recorded project.",
                                       hint="Check its original terminal or choose a session with --name.")
            continue
        # A missing endpoint can mean the owner died while its drivers stayed up.
        if control.is_file() or facts.get("interactive") is False:
            found.append((modified, directory.name))
    return [name for _, name in sorted(found, reverse=True)]


def inspect_session(name, home):
    directory = paths.sandbox_dir(name, home)
    endpoint = directory / 'control.json'
    if not state.path(name, home).exists() and (endpoint.exists() or (paths.launch_dir(name, home) / 'up.log').exists()):
        raise UnavailableError(f"Session {name} has no confirmed startup result yet.",
                               hint=f"Check the original terminal and {directory} before trying again.")
    facts = state.load(name, home, require_running=False)
    if facts.get('interactive') or facts.get('backend') == 'connect' or (directory / 'endpoint.json').exists():
        raise UsageError("This session has a conversation. Use openrua session --name "
                         f"{name} status to inspect it.")
    if facts.get('status') == 'stopped':
        return facts
    try:
        service.connect(endpoint)
        ids = [facts['sandbox']]
        if facts.get('backend') == 'sim':
            ids.append(facts['sim_id'])
        if not all(isinstance(cid, str) and re.fullmatch('[0-9a-f]{64}', cid) for cid in ids):
            raise ValueError('Missing container ID')
        check = subprocess.run(['docker', 'inspect', '--type', 'container', '--format',
                                '{{.State.Running}}', *ids], text=True, capture_output=True, timeout=10)
        running = check.stdout.split()
        if check.returncode or len(running) != len(ids):
            raise ValueError(check.stderr.strip() or "Docker could not confirm the session containers.")
        for label, alive in zip(("agent sandbox", "simulator"), running):
            if alive != "true":
                raise UnavailableError(f"The {label} for session {name} is no longer running.",
                                       hint=f"Release the remaining resources with openrua down --name {name}.")
    except (KeyError, OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        raise UnavailableError(f"Cannot verify session {name}. {exc}",
                               hint=f"Check the original terminal or {directory} before restarting. "
                                    f"Use openrua down --name {name} to release remaining resources.") from exc
    return facts
