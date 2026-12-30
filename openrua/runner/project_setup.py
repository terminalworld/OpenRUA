"""Prepare project files on an explicit setup, independently of session startup."""

import fcntl
from importlib.metadata import distribution
import os
from pathlib import Path
import tempfile

import yaml

from openrua import agents
from openrua.config import compose, projects, startup
from openrua.errors import UsageError
from openrua.runner import check_cameras
from openrua.sandbox import project, workspace


def instruction_files(root: Path) -> None:
    """Let each bundled adapter link its native instructions at first setup."""
    for entry in agents.available():
        if entry.agent is not None:
            entry.agent.initialize_instructions(root)


def initialize(root: Path) -> None:
    project.initialize(root, instructions_hook=instruction_files)


def prepare(cfg: dict, root: Path, materials: Path) -> None:
    project.prepare(cfg, root, materials, instructions_hook=instruction_files)


def camera_sensors(cfg, *, keep_pattern=False):
    cameras = cfg['machine'].get('cameras') or {}
    if not cameras:
        return []
    sensors = workspace.scene_cameras(cameras)
    named = [s for s in sensors if s['kind'] == 'camera']
    if named and not keep_pattern:
        sensors = named
    if len({s.get('name') for s in sensors}) != len(sensors):
        raise UsageError('Give each camera a distinct name in the robot configuration.')
    return sensors


def camera_tools(root: Path) -> None:
    """Offer two editable starters once. Never replace existing programs."""
    folder = root
    for name in ('tools', 'perception'):
        folder = folder / name
        if folder.is_symlink() or (folder.exists() and not folder.is_dir()):
            raise UsageError(f'Cannot put camera programs in {folder}. Use a regular project directory.')
        folder.mkdir(exist_ok=True)
    snap = Path(workspace.__file__).parent / 'workspace/tools/perception/cam_snap.py'
    license_text = distribution('openrua').read_text('licenses/LICENSE')
    files = {folder / source.name: source.read_bytes() for source in (Path(check_cameras.__file__), snap)}
    if license_text:
        files[root / 'OpenRUA-LICENSE'] = license_text.encode()
    for path, data in files.items():
        try:
            with path.open('xb') as stream:
                stream.write(data)
        except FileExistsError:
            if path.is_symlink() or not path.is_file():
                raise UsageError(f'Expected a regular project file at {path}.')


HEADER = '# Generated from the saved project environment. Run openrua init to refresh.\n'


def save(root: Path, values: dict, cfg: dict | None, home: Path) -> None:
    """Save the selection and refresh only the derived camera topic list."""
    initialize(root)
    target = root / '.openrua' / 'cameras.yaml'
    with (target.parent / 'initialize.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if target.is_symlink() or (target.exists() and (
                not target.is_file() or not target.read_text().startswith(HEADER))):
            raise UsageError(f'Cannot replace {target}. Move your file before saving the environment.')
        local = projects.materialize(root, values)
        if any(local[key] != values[key] for key in startup.FIELDS):
            # The project's own copy can already contain user edits.
            cfg = compose(local['robot'], local['sim'] or None, local['bench'], home,
                          agent=local['agent'] or None, model=local['model'] or None).cfg
        sensors = camera_sensors(cfg) if cfg else []
        if not target.exists():
            if not sensors:
                projects.write_selection(root, local)
                return
            camera_tools(root)
        content = HEADER + yaml.safe_dump({'sensors': sensors}, sort_keys=False)
        with tempfile.NamedTemporaryFile('w', dir=target.parent, delete=False) as stream:
            try:
                stream.write(content)
                stream.flush()
                projects.write_selection(root, local)
                os.replace(stream.name, target)
            finally:
                Path(stream.name).unlink(missing_ok=True)
