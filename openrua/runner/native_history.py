"""Private, explicitly selected native history, independent of the sandbox."""

from __future__ import annotations

from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import re
import subprocess
from uuid import uuid4

from openrua.config import paths
from openrua.errors import UsageError, UnavailableError
from openrua.sandbox.project import setup_lock


def directory(home: Path, name: str, adapter) -> Path:
    if not adapter.history_mount:
        raise UsageError(f"OpenRUA cannot keep native history for {adapter.name} across sessions.",
                         hint="Omit --history to use a separate profile for this session.")
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', name):
        raise UsageError("Choose a history name starting with a letter or digit.",
                         hint="Use letters, digits, dots, underscores or hyphens.")
    return home.resolve() / 'native-history' / name


def _scope(project: Path, spec: str) -> dict:
    marker = project / '.openrua' / 'history-id'
    if marker.parent.is_symlink() or marker.is_symlink() or not marker.is_file():
        raise UsageError("This history belongs to another project or agent.",
                         hint="Use the original project directory or choose a new history name.")
    token = marker.read_text()
    if not re.fullmatch('[0-9a-f]{32}', token):
        raise UsageError(f"Invalid project identifier at {marker}.")
    stat = project.stat()
    return dict(project=str(project), id=token, device=stat.st_dev, inode=stat.st_ino,
                agent=paths.agent_key(spec))


def _location(home: Path, name: str, project: Path, adapter) -> Path:
    root = directory(home, name, adapter)
    if home.resolve().is_relative_to(project) or project.is_relative_to(root.parent):
        raise UsageError("Keep native history outside your project.",
                         hint="Choose an OpenRUA home outside the workspace with --home.")
    data = root / 'data'
    identity = root / 'project.json'
    if any(p.is_symlink() for p in (root.parent, root, data, identity)):
        raise UsageError(f"Use a plain history directory. Check {root}.")
    for path in (root.parent, root, data):
        if path.exists() and not path.is_dir():
            raise UsageError(f"Expected a history directory at {path}.")
    if identity.exists() and not identity.is_file():
        raise UsageError(f"Expected a regular file at {identity}.")
    return root


def verify(home: Path, name: str, project: Path, spec: str, adapter, *, allow_new=False) -> None:
    """Check the selection before setup. The owner verifies it again under lock."""
    project = project.resolve()
    root = _location(home, name, project, adapter)
    identity = root / 'project.json'
    try:
        if allow_new and not (root / 'data').exists():
            if not identity.exists() or not identity.stat().st_size:
                return
        saved = json.loads(identity.read_text())
        if saved != _scope(project, spec):
            raise UsageError(f"History {name} belongs to another project or agent.",
                             hint="Choose another history name or omit --history for a fresh session.")
    except (OSError, ValueError) as exc:
        raise UsageError(f"Cannot verify history {name}. {exc}") from exc


def _check_mount(data: Path) -> None:
    # A container can outlive a killed owner and its file lock.
    try:
        result = subprocess.run(['docker', 'ps', '--filter', f'volume={data}', '--format', '{{.Names}}'],
                                capture_output=True, text=True, timeout=10, check=True)
    except (OSError, subprocess.SubprocessError) as exc:
        raise UnavailableError(f"Could not check native history usage. {getattr(exc, 'stderr', '') or exc}",
                               hint="Check docker info before trying again.") from exc
    if result.stdout.strip():
        raise UnavailableError(f"Native history is still mounted by {result.stdout.strip()}.",
                               hint="Check the existing session before starting another one.")


@contextmanager
def use(home: Path, name: str, project: Path, spec: str, adapter):
    """Only the foreground owner holds the lock. Never infer the user's account."""
    project = project.resolve()
    root = _location(home, name, project, adapter)
    data = root / 'data'
    identity = root / 'project.json'
    try:
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        lock = identity.open('a+')
    except OSError as exc:
        raise UsageError(f"Cannot open history {name}. {exc}") from exc
    with lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise UnavailableError(f"History {name} is already in use.",
                                   hint="Return to the running session or choose another history name.") from exc
        try:
            if identity.stat().st_size:
                verify(home, name, project, spec, adapter)
                _check_mount(data)
            else:
                if data.exists():
                    raise UsageError(f"Cannot verify which project owns {data}.",
                                     hint="Choose another history name.")
                with setup_lock(project) as metadata:
                    marker = metadata / 'history-id'
                    if not marker.exists() and not marker.is_symlink():
                        with marker.open('x') as stream:
                            stream.write(uuid4().hex)
                    json.dump(_scope(project, spec), lock)
                    lock.flush()
            data.mkdir(mode=0o700, exist_ok=True)
        except (OSError, ValueError) as exc:
            raise UsageError(f"Cannot prepare history {name}. {exc}") from exc
        yield f'{data}:{adapter.history_mount}'
