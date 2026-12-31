"""``openrua clean [--name <name>] [--all]``: explicitly delete session files.

Sessions retain their workspace, native agent profile and state after
shutdown. This command deletes those materials under ``<home>/sandboxes/``:
by default all stopped sessions, or just ``--name``. ``--all`` can also stop
verified simulation containers before deletion. User-supplied workspace directories
outside the session directory, ``config.yaml`` and ``credentials/`` are
never deleted. Named native histories are stored separately and kept.
"""

from __future__ import annotations

import shutil
import subprocess

from openrua.cli.commands.down import release
from openrua.cli import state
from openrua.config import paths
from openrua.errors import UnavailableError, UsageError


def running(identifiers: set[str]) -> bool:
    """Whether either session container is up; an unreachable daemon is an error."""
    result = subprocess.run(["docker", "ps", "--no-trunc", "--format", "{{.ID}} {{.Names}}"],
                            capture_output=True, text=True)
    if result.returncode:
        raise UnavailableError(result.stderr.strip() or "cannot inspect running containers",
                               hint="check docker info before deleting session files")
    return not identifiers.isdisjoint(result.stdout.split())


def run(args) -> int:
    root = paths.sandboxes_dir(args.home)
    selected = paths.sandbox_dir(args.name, args.home) if args.name else None
    if not root.is_dir():
        print(f"nothing under {root}")
        return 0
    directories = ([selected] if selected else sorted(p for p in root.iterdir() if p.is_dir()))
    for directory in directories:
        if directory.is_symlink():
            raise UsageError(f"refusing to delete a session symlink: {directory}",
                             hint="inspect the link and remove it explicitly if intended")
        if not directory.exists():
            print(f"nothing at {directory}")
            continue
        if any((directory / name).exists() for name in ("endpoint.json", "control.json")):
            raise UnavailableError(
                f"session {directory.name!r} has a resource owner endpoint; files kept",
                hint=f"openrua down --name {directory.name}; if the host crashed, inspect its resources before removing the stale endpoint")
        facts = (state.load(directory.name, args.home, require_running=False)
                 if state.path(directory.name, args.home).is_file() else {})
        if facts.get("backend") == "real" and facts.get("status") != "stopped":
            raise UnavailableError(
                f"real session {directory.name!r} has no confirmed shutdown; files kept",
                hint="inspect and stop its original resource owner and driver before deleting the session")
        identifiers = set(state.container_names(directory.name))
        identifiers.update(facts[key] for key in ("sandbox", "pending_sandbox", "sim_id") if facts.get(key))
        if running(identifiers):
            if not args.all:
                print(f"[clean] {directory.name}: containers running, files kept. Use openrua down first.")
                continue
            release(facts)
            if running(identifiers):
                raise UnavailableError(f"session {directory.name!r} still has running containers",
                                       hint=f"openrua down --name {directory.name}")
        shutil.rmtree(directory)
        print(f"[clean] removed {directory}")
    if not any(root.iterdir()):
        root.rmdir()
    return 0


def add_parser(sub) -> None:
    p = sub.add_parser("clean", help="explicitly delete retained session files",
                       description=__doc__.split("\n\n")[1])
    p.add_argument("--name", default=None,
                   help="delete only this session (default: all stopped sessions)")
    p.add_argument("--all", action="store_true",
                   help="also release verified simulation containers before deleting their files")
    p.set_defaults(fn=run)
