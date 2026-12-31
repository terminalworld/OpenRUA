"""Discover retained conversations without moving files or restarting execution."""

from __future__ import annotations

import sqlite3
import asyncio
import secrets
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from openrua.config import paths
from openrua.artifacts import WorkspaceFiles
from openrua.runner import live_state
from openrua.errors import NotFound, UnavailableError, UsageError
from openrua.sessions.client import Client
from openrua.sessions.http import LocalServer
from openrua.sessions.store import SQLiteStore


def new_id() -> str:
    return uuid4().hex


def _read(path: Path, operation: str, *args):
    store = SQLiteStore.open_readonly(path)
    try:
        return getattr(store, operation)(*args)
    finally:
        store.close()


def _answers(endpoint: Path) -> bool:
    """Whether the session's owner answers with its conversation open."""
    try:
        client = Client.from_file(endpoint)
        return not client.snapshot(timeout=1)['state']['closed']
    except (OSError, RuntimeError, ValueError, KeyError, TypeError):
        return False


def describe(directory: Path, *, offline=False) -> dict:
    database = directory / 'conversation.sqlite'
    snapshot = _read(database, 'snapshot')
    state = snapshot['state']
    messages = state['messages']
    text = messages[0]['text'] if messages else 'New robot conversation'
    if not isinstance(text, str):
        raise ValueError("The saved opening message is not text.")
    title = ' '.join(text.split())[:80]
    updated = database.stat().st_mtime
    wal = directory / 'conversation.sqlite-wal'
    if wal.is_file() and wal.stat().st_size:
        updated = max(updated, wal.stat().st_mtime)
    if state['closed'] or offline:
        status = 'Ended' if state['closed'] else 'Saved'
    elif _answers(directory / 'endpoint.json'):
        status = 'Running'
    else:
        status = 'Not answering' if (directory / 'endpoint.json').exists() else 'Execution status unknown'
    return dict(id=directory.name, title=title, updated=updated,
                project=project_directory(directory.parent.parent, directory.name),
                time=datetime.fromtimestamp(updated, timezone.utc).strftime('%Y-%m-%d %H:%M UTC'),
                status=status)


def project_directory(home: Path, name: str) -> str | None:
    """A recorded project identity, without inferring one from nearby files."""
    return robot_facts(home, name).get('project')


def entries(home: Path, workspace: Path | None = None, *, offline=False) -> list[dict]:
    root = paths.sandboxes_dir(home)
    if not root.exists():
        return []
    records = []
    for directory in root.iterdir():
        database = directory / 'conversation.sqlite'
        if directory.is_symlink() or not directory.is_dir() or database.is_symlink() or not database.is_file():
            continue
        if workspace is not None and project_directory(home, directory.name) != str(workspace.resolve()):
            continue
        try:
            records.append(describe(directory, offline=offline))
        except (OSError, sqlite3.Error, ValueError, KeyError, TypeError) as exc:
            records.append(dict(id=directory.name, title='Cannot read this conversation',
                                updated=0, time='', status=f'Cannot read: {exc}'))
    # Sessions still running first (a robot may be under control), then the
    # most recent.
    return sorted(records, key=lambda row: (row['status'] == 'Running', row['updated']), reverse=True)


class ArchivedFiles:
    """Resolve only the workspace recorded for this retained conversation."""

    def __init__(self, root: Path | None):
        self.root = root
        self.reader = None

    def _reader(self):
        if self.root is None:
            raise ValueError('The file location for this conversation was not saved. You can still read its messages.')
        if self.reader is None:
            try:
                self.reader = WorkspaceFiles(self.root)
            except FileNotFoundError as exc:
                raise ValueError(f"The directory containing this conversation's files is missing: {self.root}. You can still read its messages.") from exc
        return self.reader

    def list(self, path: str = '') -> dict:
        return self._reader().list(path)

    def read(self, path: str) -> dict:
        return self._reader().read(path)


class ArchiveClient:
    """Read retained conversation state; never imply that its execution is live."""

    read_only = True

    def __init__(self, database: Path, reason: str, workspace: Path | None = None):
        self.database, self.reason = database, reason
        self.artifacts = ArchivedFiles(workspace)
        self.snapshot()

    def with_workspace(self, consume):
        """Supply a temporary read-only file endpoint for the consumer's lifetime."""
        async def serve():
            async def reject():
                raise RuntimeError('You can view this saved conversation, but you cannot change it.')
            server = LocalServer(None, reject, secrets.token_urlsafe(32),
                                 snapshot=self.snapshot, artifacts=self.artifacts,
                                 read_only=True)
            server.start()
            try:
                return await asyncio.to_thread(consume, {'url': server.url, 'token': server.token})
            finally:
                await server.close()
        return asyncio.run(serve())

    def snapshot(self) -> dict:
        return _read(self.database, 'snapshot')

    def events(self, after: int = 0, limit: int = 1000) -> list[dict]:
        return _read(self.database, 'events', after, limit)

    def command(self, operation: str, **params):
        raise RuntimeError('You can view this conversation, but you cannot send messages here. The agent and robot have not been restarted from this view.')

    def end(self):
        raise RuntimeError('This view shows saved messages. It cannot stop a running session.')


ROBOT_FACTS = ('robot', 'robot_model', 'simulator', 'benchmark', 'suite', 'task_id', 'task',
               'agent', 'agent_title', 'model', 'backend', 'status', 'workspace', 'project', 'interactive')


def robot_facts(home: Path, name: str) -> dict:
    """What the terminal header says about a session's robot, from the retained
    state; empty when nothing was recorded (an older or external session)."""
    try:
        facts = live_state.load(name, home, require_running=False)
    except (NotFound, UnavailableError, UsageError, OSError, ValueError):
        return {}
    saved = {key: facts[key] for key in ROBOT_FACTS if isinstance(facts.get(key), (str, bool, int))}
    for key in ('project', 'workspace'):
        value = saved.pop(key, None)
        if isinstance(value, str) and Path(value).is_absolute():
            try:
                saved[key] = str(Path(value).resolve())
            except (OSError, RuntimeError, ValueError):
                pass
    return saved


def open_session(home: Path, name: str):
    directory = paths.sandbox_dir(name, home)
    endpoint = directory / 'endpoint.json'
    try:
        closed = _read(directory / 'conversation.sqlite', 'snapshot')['state']['closed']
    except (sqlite3.Error, OSError, ValueError, KeyError, TypeError) as exc:
        raise RuntimeError(f'cannot read retained conversation {name!r}: {exc}') from exc
    reason = 'This conversation has stopped. You can read its saved messages and files.' if closed else 'OpenRUA cannot confirm whether this conversation is still running.'
    if endpoint.exists():
        try:
            client = Client.from_file(endpoint)
            if not client.snapshot(timeout=3)['state']['closed']:
                return client, name
        except (OSError, RuntimeError, ValueError, KeyError):
            reason = 'OpenRUA cannot connect to this conversation and cannot confirm whether it is still running. You can still read its saved messages and available files.'
    return archive(home, name, reason)


def archive(home: Path, name: str, reason="Viewing saved messages. No agent or robot connection will start."):
    """Open a local journal without contacting its owner or restarting the robot."""
    directory = paths.sandbox_dir(name, home)
    database = directory / 'conversation.sqlite'
    if directory.is_symlink() or database.is_symlink() or not database.is_file():
        raise RuntimeError(f"No saved shared conversation named {name!r}. Run openrua history to find one.")
    workspace = robot_facts(home, name).get('workspace')
    try:
        return ArchiveClient(database, reason, Path(workspace) if workspace else None), name
    except (sqlite3.Error, OSError, ValueError, KeyError, TypeError) as exc:
        raise RuntimeError(f"Cannot read saved conversation {name!r}. {exc}") from exc
