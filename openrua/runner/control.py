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
        reason = self._stopped() if self._stopped and not self.closed else None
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
    if not state.path(name, home).exists() and (paths.launch_dir(name, home) / 'up.log').exists():
        raise UnavailableError(f"Session {name} has no confirmed startup result yet.",
                               hint=f"Check {paths.launch_dir(name, home) / 'up.log'} before trying again.")
    facts = state.load(name, home, require_running=False)
    if facts.get('interactive') or (directory / 'endpoint.json').exists():
        raise UsageError("This session has a conversation. Use openrua session --name "
                         f"{name} status to inspect it.")
    if facts.get('status') == 'stopped':
        return facts
    try:
        service.connect(directory / 'control.json')
        ids = [facts['sandbox']]
        if facts.get('backend') == 'sim':
            ids.append(facts['sim_id'])
        if not all(re.fullmatch('[0-9a-f]{64}', cid or '') for cid in ids):
            raise ValueError('Missing container ID')
        check = subprocess.run(['docker', 'inspect', '--type', 'container', '--format',
                                '{{.State.Running}}', *ids], text=True, capture_output=True, timeout=10)
        if check.returncode or check.stdout.split() != ['true'] * len(ids):
            raise ValueError(check.stderr.strip() or "A container is no longer running.")
    except (KeyError, OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        raise UnavailableError(f"Cannot verify session {name}. {exc}",
                               hint=f"Inspect {directory} before starting another environment.") from exc
    return facts
