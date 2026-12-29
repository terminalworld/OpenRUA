"""Prepare a self-contained build context for the bundled simulator."""

from pathlib import Path
import shutil

import yaml

from openrua.config import normalize_arms, paths
from openrua.robot.sim import install


def add_simulator(dest: Path, resolved) -> None:
    """Write only the inputs used by the bridge and its isolated camera client."""
    source = Path(__file__).resolve().parents[1] / 'configs' / 'portable'
    cfg = normalize_arms(resolved.cfg)
    scene = {key: cfg[key] for key in ('machine', 'task', 'protocol')}
    recipe, files = install.render(resolved.install, resolved.simulator, paths.code_root(), portable=True)
    folder = install.context(recipe, files, dest / 'simulation')
    (folder / 'scene.yaml').write_text(yaml.safe_dump(scene, sort_keys=False))
    (dest / 'environment').mkdir()
    shutil.copyfile(source / 'Dockerfile', dest / 'environment/Dockerfile')
    shutil.copyfile(source / 'sim.py', dest / 'sim.py')
    compose = yaml.safe_load((source / 'compose.yaml').read_text())
    compose['services']['simulator']['command'] = [
        install.PYTHON, '-m', 'openrua.robot.sim.bridge.main', '--config', '/scene.yaml',
        '--task-suite', resolved.suite, '--task-id', '0', '--ready-file', '/tmp/ready']
    (dest / 'compose.yaml').write_text(yaml.safe_dump(compose, sort_keys=False))
    guide = dest / 'README.md'
    guide.write_text((source / 'simulation.md').read_text() + '\n' + guide.read_text())
