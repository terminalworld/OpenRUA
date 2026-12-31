"""Let another client end resources through the process that owns their handles.

Native terminal sessions need resource control without a managed conversation.
The existing local HTTP transport handles authentication and request lifetime.
"""

from __future__ import annotations

import asyncio
import re
import secrets
import subprocess
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Callable

from openrua.config import paths
from openrua.errors import UnavailableError, UsageError
from openrua.runner import live_state as state, service
from openrua.sessions.client import write_endpoint
from openrua.sessions.http import LocalServer


class ResourceControl:
    def __init__(self, stop: Callable[[], None], stopped=None):
        self._stopped = stopped
        self._stop = stop
        self._gate = asyncio.Lock()
        self.closed = False

    def snapshot(self) -> dict:
        reason = None
        if self._gate.locked():
            reason = "Session shutdown is in progress. Wait for it to finish."
        elif self._stopped and not self.closed:
            reason = self._stopped()
        return {"state": {"closed": self.closed, "mode": "native-terminal", "failure": reason}}

    async def end(self) -> None:
        async with self._gate:
            if not self.closed:
                await asyncio.to_thread(self._stop)
                self.closed = True


@asynccontextmanager
async def serve_control(stop: Callable[[], None], directory: Path, *, stopped=None):
    """Publish a resource-only endpoint and retain all other session files.

    The caller supplies an already owned stop operation. A failed stop leaves
    the endpoint record for inspection; it never implies a successful shutdown.
    """
    control = ResourceControl(stop, stopped)
    server = None
    endpoint = directory / "control.json"
    published = False
    try:
        server = LocalServer(None, control.end, secrets.token_urlsafe(32), snapshot=control.snapshot)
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
