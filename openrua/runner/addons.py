"""Copy selected starters into a project and compare future releases with them."""

import difflib
import hashlib
from importlib.metadata import distribution
import json
import os
from pathlib import Path
import tempfile

from openrua import skills
from openrua.errors import UsageError
from openrua.runner import check_cameras
from openrua.runner.skills import project_directories
from openrua.sandbox import workspace


DESCRIPTIONS = {
    'camera': 'Check camera streams and capture images',
    'camera-check': 'Camera tools, a project skill and a troubleshooting guide',
    'depth': 'Project a pixel into the world frame',
    'arm': 'Solve IK and send joint trajectories',
    'gripper': 'Send gripper goals and check feedback',
    'base': 'Try a mobile base in simulation',
}


def sources(names):
    if 'camera-check' in names and 'camera' not in names:
        names = (*names, 'camera')
    files = {}
    for name in names:
        if name not in DESCRIPTIONS:
            raise UsageError(f'Unknown addon {name!r}. Choose from {", ".join(DESCRIPTIONS)}.')
        files.update(workspace.addon_files(name))
    if 'camera' in names:
        files[Path('tools/perception/check_cameras.py')] = Path(check_cameras.__file__)
    return files


def _target(root, relative):
    target = root / relative
    path = root
    for part in relative.parts:
        path = path / part
        regular = path.is_file() if path == target else path.is_dir()
        if path.is_symlink() or (path.exists() and not regular):
            raise UsageError(f'Cannot install {relative}. Use regular project files and directories at {path}.')
    return target


def _baseline(root):
    path = _target(root, Path('.openrua/addons.json'))
    if not path.exists():
        return path, {}
    entries = json.loads(path.read_text())
    if not isinstance(entries, dict) or not all(isinstance(v, str) for v in entries.values()):
        raise UsageError(f'Invalid addon record in {path}. Restore the file from Git.')
    return path, entries


def _check_skill(root, method, entries):
    """Keep a method and its references together, including native definitions."""
    target = root / method
    name = method.parent.name
    folders = dict.fromkeys((skills.PROJECT_DIRECTORY, *project_directories()))
    roots = [('project', root / folder) for folder in folders]
    hint = 'Use openrua addons add camera for the tools alone.' if name == 'camera-check' else 'Choose a different addon.'
    for _, folder in roots:
        path = folder / name
        if (path.exists() or path.is_symlink()) and (
                str(method) not in entries or path.resolve() != target.parent.resolve()):
            raise UsageError(f'Kept the existing project skill directory {path}.',
                             hint=hint)
    for skill in skills.catalog(roots, boundary=root):
        if skill.name == name and Path(skill.path).resolve() != target.resolve():
            raise UsageError(f'This project already defines {name} in {skill.path}.',
                             hint=hint)


def copy(root, names, *, portable=False):
    """Only claim files we actually created. The caller holds the setup lock."""
    files = sources(names)
    if not portable:
        record, entries = _baseline(root)
        for rel in files:
            if rel.match(f'{skills.PROJECT_DIRECTORY}/*/SKILL.md'):
                _check_skill(root, rel, entries)
    targets = {_target(root, rel): src for rel, src in files.items()}
    license_text = distribution('openrua').read_text('licenses/LICENSE')
    if license_text:
        license_path = _target(root, Path('OpenRUA-LICENSE'))
    created = {}
    for target, source in targets.items():
        target.parent.mkdir(parents=True, exist_ok=True)
        try:
            data = source.read_bytes()
            with target.open('xb') as stream:
                stream.write(data)
        except FileExistsError:
            continue
        created[str(target.relative_to(root))] = hashlib.sha256(data).hexdigest()
    if created and license_text:
        try:
            with license_path.open('x') as stream:
                stream.write(license_text)
        except FileExistsError:
            pass
    if created and not portable:
        entries.update(created)
        with tempfile.NamedTemporaryFile('w', dir=record.parent, delete=False) as stream:
            try:
                json.dump(entries, stream, indent=2, sort_keys=True)
                stream.write('\n')
                stream.flush()
                os.replace(stream.name, record)
            finally:
                Path(stream.name).unlink(missing_ok=True)
    return list(created)


def updates(root):
    """Only report upstream changes to installed files that are still present."""
    _, entries = _baseline(root)
    if not entries:
        return {}
    changes = {}
    for rel, source in sources(DESCRIPTIONS).items():
        if str(rel) not in entries:
            continue
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        if digest != entries[str(rel)]:
            target = _target(root, rel)
            if target.exists() and hashlib.sha256(target.read_bytes()).hexdigest() != digest:
                changes[rel] = (source, digest)
    return changes


def compare(root):
    changes = updates(root)
    if not changes:
        print('No updates for tracked addon files.')
        return
    print('Your project is unchanged. Review each difference, including your own edits.')
    for rel, (source, _) in changes.items():
        current = (root / rel).read_text().splitlines()
        offered = source.read_text().splitlines()
        print('\n'.join(difflib.unified_diff(current, offered, f'project/{rel}', f'bundled/{rel}', lineterm='')))
