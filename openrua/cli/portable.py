"""Create optional simulation and ROS client files for a camera project."""

from pathlib import Path
import shutil

import yaml

from openrua.config import normalize_arms, paths
from openrua.robot.sim import install


TEMPLATES = Path(__file__).resolve().parents[1] / 'configs' / 'portable'


def add_simulator(dest: Path, resolved) -> None:
    """Write only the inputs used by the bridge and its isolated camera client."""
    cfg = normalize_arms(resolved.cfg)
    scene = {key: cfg[key] for key in ('machine', 'task', 'protocol')}
    recipe, files = install.render(resolved.install, resolved.simulator, paths.code_root(), portable=True)
    folder = install.context(recipe, files, dest / 'simulation')
    (folder / 'scene.yaml').write_text(yaml.safe_dump(scene, sort_keys=False))
    (dest / 'environment').mkdir()
    shutil.copyfile(TEMPLATES / 'Dockerfile', dest / 'environment/Dockerfile')
    shutil.copyfile(TEMPLATES / 'sim.py', dest / 'sim.py')
    compose = yaml.safe_load((TEMPLATES / 'compose.yaml').read_text())
    compose['services']['simulator']['command'] = [
        install.PYTHON, '-m', 'openrua.robot.sim.bridge.main', '--config', '/scene.yaml',
        '--task-suite', resolved.suite, '--task-id', '0', '--ready-file', '/tmp/ready']
    (dest / 'compose.yaml').write_text(yaml.safe_dump(compose, sort_keys=False))


def add_discovery(dest: Path, backend: dict) -> None:
    """Document the current real robot client's DDS settings without starting it."""
    from openrua.runner.bringup import sandbox_reachability

    reach = sandbox_reachability(backend, 'host', '', 'none')
    settings = dict(item.split('=', 1) for item in reach['env'])
    if reach['static_peer']:
        settings['ROS_STATIC_PEERS'] = reach['static_peer']
    if reach['peers_xml']:
        (dest / 'fastdds.xml').write_text(reach['peers_xml'])
        settings['FASTRTPS_DEFAULT_PROFILES_FILE'] = 'fastdds.xml'
    (dest / 'discovery.yaml').write_text(yaml.safe_dump(settings, sort_keys=False))
