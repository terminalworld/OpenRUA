"""Persistent project files and fresh, separately mounted robot materials."""

from __future__ import annotations

import fcntl
from pathlib import Path
import re

from openrua.sandbox import SandboxError
from openrua.sandbox.workspace import seed

WORKFLOW = """\
Start with the project's instructions and the program for this task. Check
where it runs, what it changes and whether it fits the connected hardware.
A check may start drivers, calibrate a gripper or move the robot. For a
status question use current results or a read-only check.

Keep recurring work in a runnable program. Improve an existing one when
possible. Collect independent readings together and report each result.
Investigate the failed part. After verifying a fix, update the program and
its usage so the next session can reuse it.

Follow the existing layout. Where needed, use scripts/ for programs named
by purpose, notes/ for findings by topic and observations/ for data grouped
by run with capture times. Keep a short entry point in the project README
with the command, dependencies and assumptions. Keep old runs separate
from current instructions and use Git for revisions.
"""

GUIDANCE = """\
## OpenRUA robot project

This directory is a persistent robot coding project, shared by its sessions.
When connected, the robot's documentation, starter tools and machine.yaml are
under /robot. Start with /robot/README.md. These files describe this connection;
files from earlier sessions describe earlier observations and machines.

For an upgrade, run openrua config check from this directory on the host
if OpenRUA is installed there. Show the proposed changes before editing.
A passing check covers configuration files only. Leave hardware settings
and driver startup to a separate review with the operator.

For camera work, review the programs in tools/perception/ if present.
Check the saved topics against the live graph. Check each tool's --help.
Older copies of cam_snap.py read the project's machine.yaml. If supported, pass
--machine /robot/machine.yaml inside a session or --machine .openrua/cameras.yaml
in a ROS shell outside a session. Run python3 tools/perception/check_cameras.py
to check all named streams together. Use cam_snap.py for a fresh frame.

Check the project README and scripts/ for recurring tasks. Keep a working
check in one runnable program, collect independent readings together and
report each failure. Document where it runs, what it changes and when to
stop. For status requests use read-only checks. Confirm who manages a
running driver before starting another one or restarting it.

Follow this project's instructions and read the code and notes relevant to
your task. Keep programs and their usage together so the next conversation
can continue without your chat history. Check current observations before
relying on old state. Choose which generated artifacts to track in Git.

.openrua/runs/ contains OpenRUA's per-run configuration and robot logs;
keep generated run data separate from maintained project code. Credentials
and private conversation state remain in OpenRUA's user directory. Ending
a session stops its runtime resources and retains this project's files.
Declare dependencies needed to rebuild your programs' environment; a package
installed only inside a container disappears when that container stops.
"""

PROMPT = """\
Your task: {task}

You are working in a persistent robot project. Read AGENTS.md and follow the
project entry points relevant to this task. The current robot's documentation and
starter tools are at /robot; start with /robot/README.md. Inspect the current
scene before relying on saved observations. Work until the task is done,
verify the result, and record what a later session needs to continue.
"""


def prepare(cfg: dict, root: Path, materials: Path, *, instructions_hook=None) -> None:
    """Preserve project contents; seed current robot materials outside them."""
    initialize(root, instructions_hook=instructions_hook)
    seed(cfg, materials, scene_defaults=True)
    for document in materials.rglob('*.md'):
        text = document.read_text().replace('python3 tools/', 'python3 /robot/tools/')
        text = re.sub(r'(?<![\w/.-])machine\.yaml\b', '/robot/machine.yaml', text)
        text = text.replace('at the workspace root. Read it first.',
                            'in the read-only robot materials. Read it first.')
        if document == materials / 'README.md' and WORKFLOW not in text:
            guidance = WORKFLOW
            if (root / 'tools/perception').is_dir():
                guidance += (
                    '\nFor camera work, inspect the project programs in tools/perception/ first. '
                    'Use check_cameras.py for named cameras and cam_snap.py for a frame. '
                    'If supported, pass --machine /robot/machine.yaml for this connection. '
                    'Check the live topics for cameras chosen by the scene.\n')
            text = text.replace('## Map', '## Working in this project\n\n' + guidance + '\n## Map', 1)
        document.write_text(text)


def initialize(root: Path, *, instructions_hook=None) -> None:
    """Add project guidance once, retaining existing files and instructions."""
    root.mkdir(parents=True, exist_ok=True)
    metadata = root / ".openrua"
    if metadata.is_symlink() or (metadata.exists() and not metadata.is_dir()):
        raise SandboxError(f"project metadata is not a plain directory: {metadata}")
    metadata.mkdir(exist_ok=True)
    for path in (metadata / "initialize.lock", root / "AGENTS.md"):
        if path.is_symlink() or (path.exists() and not path.is_file()):
            raise SandboxError(f"project instructions must be regular files: {path}")
    with (metadata / "initialize.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        marker = metadata / "project"
        if marker.is_symlink():
            raise SandboxError(f"project marker must not be a symlink: {marker}")
        if not marker.exists():
            instructions = root / "AGENTS.md"
            if instructions_hook is not None:
                instructions_hook(root)
            with instructions.open("a") as stream:
                stream.write(("\n\n" if instructions.stat().st_size else "") + GUIDANCE)
            marker.write_text("OpenRUA robot project\n")
        ignore = root / '.gitignore'
        if ignore.is_symlink():
            raise SandboxError(f'project ignore file must not be a symlink: {ignore}')
        lines = ignore.read_text().splitlines() if ignore.exists() else []
        missing = [pattern for pattern in ('.openrua/runs/', '.openrua/connect/', '.openrua/*.lock')
                   if pattern not in lines]
        if missing:
            ignore.write_text('\n'.join([*lines, *missing]) + '\n')


def run_directory(root: Path, name: str, *, records: Path | None = None) -> Path:
    """Allocate a new run directory without replacing previous run records."""
    if not name or Path(name).name != name or name in {'.', '..'}:
        raise SandboxError(f"run name must be a single directory name: {name!r}")
    runs = records if records is not None else root / ".openrua" / "runs"
    if runs.is_symlink() or (runs.exists() and not runs.is_dir()):
        raise SandboxError(f"project run records must be a plain directory: {runs}")
    runs.mkdir(parents=True, exist_ok=True)
    for number in range(10000):
        directory = runs / (name if number == 0 else f"{name}-{number}")
        try:
            directory.mkdir()
        except FileExistsError:
            continue
        return directory
    raise SandboxError(f"too many runs for {name!r} under {runs}")
