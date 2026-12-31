"""Persistent project files and fresh, separately mounted robot materials."""

from __future__ import annotations

from contextlib import contextmanager
import fcntl
from pathlib import Path
import re

from openrua.sandbox import SandboxError, workspace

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
Start with this project's README, programs and notes. Inside a managed session,
read .openrua/runtime/machine.yaml for the current robot. Use the reference
in .openrua/runtime/README.md as needed. Files saved from earlier sessions
describe earlier observations and machines.

For project tools that support it, pass --machine .openrua/runtime/machine.yaml.
Review the code and confirm motion settings with the operator before moving.
Add optional tools, skills and guides on the host with openrua addons add NAME.
Run openrua addons list for the available names.

For an upgrade, run openrua config check from this directory on the host
if OpenRUA is installed there. Show the proposed changes before editing.
A passing check covers configuration files only. Leave hardware settings
and driver startup to a separate review with the operator.

For camera work, review the programs in tools/perception/ if present.
Check the saved topics against the live graph. Check each tool's --help.
Older copies of cam_snap.py read the project's machine.yaml. If supported, pass
--machine /workspace/.openrua/runtime/machine.yaml inside a session or --machine .openrua/cameras.yaml
in a ROS shell outside a session. If installed, check_cameras.py checks all
named streams together and cam_snap.py saves a fresh frame.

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
project entry points relevant to this task. Check .openrua/runtime/machine.yaml
for the current connection. Prefer the project's own programs. Inspect the current
scene before relying on saved observations. Work until the task is done,
verify the result, and record what a later session needs to continue.
"""


RUNTIME = '/workspace/.openrua/runtime'


def runtime_mounts(root: Path, materials: Path, mounts: tuple) -> tuple:
    """Keep one per-session source. Older projects also reach it through /robot."""
    target = root / '.openrua/runtime'
    if target.is_symlink() or (target.exists() and (not target.is_dir() or any(target.iterdir()))):
        raise SandboxError(f'Move {target} before starting. This directory must be empty for the live connection.')
    target.mkdir(exist_ok=True)
    destinations = (RUNTIME, '/robot')
    kept = (m for m in mounts if m.split(':')[1] not in destinations)
    return (*kept, *(f'{materials}:{dest}:ro' for dest in destinations))


REFERENCE = f"""# Current connection

Read `{RUNTIME}/machine.yaml` and check the live graph with `ros2 topic list`.
See docs/ for machine facts, perception, actions and examples.

Use this project's own programs. Examples under tools/ are optional. Review
the local files and their --help first. Where supported, pass
--machine {RUNTIME}/machine.yaml for this connection. If a motion program
refuses a target, investigate the reason before trying another program.

For older instructions that refer to /robot/tools/, review the corresponding
project file under tools/. On the host, openrua addons list shows optional
programs you can add to the project.

## Working in this project

{WORKFLOW}"""


def reference_files(cfg: dict) -> dict[Path, bytes]:
    """Project connections supply a reference. Programs belong to the project."""
    root = workspace.template_dir(cfg)
    if not root:
        return {}
    files = {Path('README.md'): REFERENCE.encode()}
    for document in (root / 'docs').glob('*.md'):
        text = re.sub(r'(?<![\w/.-])machine\.yaml\b', f'{RUNTIME}/machine.yaml', document.read_text())
        text = text.replace('at the workspace root. Read it first.',
                            'in the read-only robot materials. Read it first.')
        text = text.replace('**Tool**:', '**Optional project tool**:')
        files[document.relative_to(root)] = text.encode()
    return files


def template_hash(cfg: dict) -> str:
    files = reference_files(cfg)
    return workspace.content_hash(files) if files else ''


def prepare(cfg: dict, root: Path, materials: Path, *, instructions_hook=None) -> None:
    """Preserve project contents and prepare the current connection separately."""
    initialize(root, instructions_hook=instructions_hook)
    materials.mkdir(parents=True, exist_ok=True)
    files = reference_files(cfg)
    for name, content in files.items():
        target = materials / name
        target.parent.mkdir(exist_ok=True)
        target.write_bytes(content)
    if files:
        workspace.write_machine_manifest(cfg, materials / 'machine.yaml', scene_defaults=True)


@contextmanager
def setup_lock(root: Path):
    """Serialize project setup and optional file copies independently of a session."""
    root.mkdir(parents=True, exist_ok=True)
    metadata = root / ".openrua"
    if metadata.is_symlink() or (metadata.exists() and not metadata.is_dir()):
        raise SandboxError(f"project metadata is not a plain directory: {metadata}")
    metadata.mkdir(exist_ok=True)
    path = metadata / "initialize.lock"
    if path.is_symlink() or (path.exists() and not path.is_file()):
        raise SandboxError(f"project lock must be a regular file: {path}")
    with path.open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield metadata


def initialize(root: Path, *, instructions_hook=None) -> None:
    """Add project guidance once, retaining existing files and instructions."""
    with setup_lock(root) as metadata:
        instructions = root / "AGENTS.md"
        if instructions.is_symlink() or (instructions.exists() and not instructions.is_file()):
            raise SandboxError(f"project instructions must be regular files: {instructions}")
        marker = metadata / "project"
        if marker.is_symlink():
            raise SandboxError(f"project marker must not be a symlink: {marker}")
        if not marker.exists():
            if instructions_hook is not None:
                instructions_hook(root)
            with instructions.open("a") as stream:
                stream.write(("\n\n" if instructions.stat().st_size else "") + GUIDANCE)
            marker.write_text("OpenRUA robot project\n")
        ignore = root / '.gitignore'
        if ignore.is_symlink():
            raise SandboxError(f'project ignore file must not be a symlink: {ignore}')
        lines = ignore.read_text().splitlines() if ignore.exists() else []
        missing = [pattern for pattern in ('.openrua/runs/', '.openrua/runtime/', '.openrua/connect/', '.openrua/*.lock',
                                             '.openrua/history-id')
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
