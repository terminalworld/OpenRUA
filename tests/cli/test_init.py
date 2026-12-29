"""The portable project contains camera declarations and relocatable programs."""

import shutil
from pathlib import Path

import yaml

from openrua.cli import main
from openrua.runner import check_cameras
from tests.cli.test_exec import REAL


def test_camera_workspace_moves_without_a_session_or_host_paths(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    robot = tmp_path / 'arm.yaml'
    robot.write_text(REAL.replace('list: []', 'list: [{name: palm, type: ./camera.yaml}]')
                     .replace('kind: real', 'kind: real\n    launch: echo do-not-copy'))
    (tmp_path / 'camera.yaml').write_text(
        'model: stereo\ntopics: {color: "/{name}/rgb", info: "/{name}/info"}\n')
    args = ['--home', str(tmp_path / 'private'), 'init', 'example', '--robot', str(robot)]
    assert main(args) == 0
    assert not (tmp_path / 'private').exists()
    assert main(args) == 2
    copy = tmp_path / 'another directory'
    shutil.move('example', copy)
    data = yaml.safe_load((copy / 'machine.yaml').read_text())
    assert data['sensors'][0]['color'] == '/palm/rgb'
    assert (copy / 'tools/perception/cam_snap.py').exists()
    assert (copy / 'tools/perception/check_cameras.py').read_bytes() == Path(check_cameras.__file__).read_bytes()
    for path in copy.rglob('*'):
        if path.is_file():
            text = path.read_text()
            assert str(tmp_path) not in text and 'do-not-copy' not in text
            assert 'import openrua' not in text and 'from openrua' not in text
    Path('example').symlink_to(copy, target_is_directory=True)
    (copy / 'README.md').write_text('user edits')
    assert main(args) == 2
    assert (copy / 'README.md').read_text() == 'user edits'


def test_no_camera_or_bad_source_leaves_no_empty_project(tmp_path):
    file = tmp_path / 'robot.yaml'
    file.write_text(REAL)
    dest = tmp_path / 'example'
    args = ['--home', str(tmp_path / 'private'), 'init', str(dest), '--robot', str(file)]
    assert main(args) == 2
    assert not dest.exists()
    assert main([*args[:-1], 'panda', '--sim', 'robosuite']) == 0
    assert 'camera_set' in (dest / 'machine.yaml').read_text()


def test_bundled_scene_builds_from_local_files_without_personal_settings(tmp_path):
    folder = tmp_path / 'scene'
    args = ['--home', str(tmp_path / 'blank'), 'init', str(folder), '--include-simulator']
    assert main([*args, '--robot', 'robot.yaml']) == 2
    assert not folder.exists()
    assert main([*args, '--robot', 'panda', '--sim', 'robosuite']) == 0
    scene = yaml.safe_load((folder / 'simulation/scene.yaml').read_text())
    assert set(scene) == {'machine', 'task', 'protocol'}
    assert scene['machine']['arms'][0]['joints'][0] == 'panda_joint1'
    assert 'agent' not in scene
    compose = yaml.safe_load((folder / 'compose.yaml').read_text())['services']
    assert compose['simulator']['network_mode'] == 'none'
    assert compose['camera']['network_mode'] == 'service:simulator'
    assert 'Lift' in compose['simulator']['command']
    assert (folder / 'simulation/bridge/main.py').is_file()
    dockerfile = (folder / 'simulation/Dockerfile').read_text()
    assert 'FROM ros:humble' in dockerfile and 'COPY bridge' in dockerfile
    assert 'openrua==' not in dockerfile
    assert (folder / 'environment/Dockerfile').is_file()
    assert str(tmp_path) not in (folder / 'simulation/scene.yaml').read_text()
    assert (folder / 'sim.py').is_file()
    assert compose['camera']['user'] == compose['simulator']['user']
    assert '--ready-file' in compose['simulator']['command']
    assert compose['simulator']['tmpfs'] == ['/tmp']
    cameras = yaml.safe_load((folder / 'machine.yaml').read_text())['sensors']
    assert [item['name'] for item in cameras] == scene['machine']['cameras']['record']
