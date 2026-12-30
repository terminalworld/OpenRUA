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


def test_project_recovers_by_directory_and_rejects_unrelated_containers(tmp_path, monkeypatch):
    import json
    import subprocess
    import sys
    from openrua.configs.portable import sim

    calls = []
    containers = []

    def docker(argv, **kwargs):
        calls.append(argv)
        return subprocess.CompletedProcess(argv, 0, '\n'.join(map(json.dumps, containers)))

    monkeypatch.setattr(subprocess, 'run', docker)
    monkeypatch.setenv('COMPOSE_PROJECT_NAME', 'unrelated')

    def invoke(folder, *args):
        monkeypatch.setattr(sim, '__file__', str(folder / 'sim.py'))
        monkeypatch.setattr(sys, 'argv', ['sim.py', *args])
        calls.clear()
        return sim.main()

    first = tmp_path / 'a' / 'scene'
    second = tmp_path / 'b' / 'scene'
    assert invoke(first, 'run', 'ros2', 'topic', 'list') == 1
    assert len(calls) == 1 and calls[0][1] == 'ps'
    assert invoke(first, 'up') == 0
    project = calls[1][calls[1].index('-p') + 1]
    assert project != 'unrelated'
    assert invoke(second, 'up') == 0
    assert project not in calls[1]
    containers.append([str(first), 'simulator', 'running'])
    assert invoke(first, 'run', 'ros2', 'topic', 'list') == 0
    assert '--no-deps' in calls[1] and project in calls[1]
    containers.append([str(second), 'simulator', 'exited'])
    assert invoke(first, 'down') == 1 and len(calls) == 1
    containers.pop()
    containers[0][-1] = 'exited'
    assert invoke(first, 'down') == 0
    assert project in calls[1] and calls[1][-1] == 'down'


def test_private_discovery_settings_are_opt_in_and_exclude_launch(tmp_path):
    robot = tmp_path / 'robot.yaml'
    robot.write_text(REAL.replace('list: []', 'list: [{name: palm, type: ./camera.yaml}]')
                     .replace('kind: real', 'kind: real\n    launch: echo do-not-copy')
                     .replace('network: host', 'discovery_server: "192.0.2.10:11811"'))
    (tmp_path / 'camera.yaml').write_text(
        'model: stereo\ntopics: {color: "/{name}/rgb", info: "/{name}/info"}\n')
    args = ['--home', str(tmp_path / 'blank'), 'init']
    public, private = tmp_path / 'public', tmp_path / 'private'
    assert main([*args, str(public), '--robot', str(robot)]) == 0
    assert all('192.0.2.10' not in f.read_text() for f in public.rglob('*') if f.is_file())
    assert main([*args, str(private), '--robot', 'panda', '--sim', 'robosuite', '--include-discovery']) == 2
    assert not private.exists()
    assert main([*args, str(private), '--robot', str(robot), '--include-discovery']) == 0
    settings = yaml.safe_load((private / 'discovery.yaml').read_text())
    assert settings['ROS_DISCOVERY_SERVER'] == '192.0.2.10:11811'
    assert settings['ROS_SUPER_CLIENT'] == 'TRUE'
    assert 'ROS_DOMAIN_ID' not in settings
    assert 'do-not-copy' not in (private / 'discovery.yaml').read_text()
    robot.write_text(robot.read_text().replace('jazzy', 'humble')
                     .replace('discovery_server: "192.0.2.10:11811"', 'static_peers: ["192.0.2.9"]'))
    peers = tmp_path / 'peers'
    assert main([*args, str(peers), '--robot', str(robot), '--include-discovery']) == 0
    settings = yaml.safe_load((peers / 'discovery.yaml').read_text())
    assert settings['ROS_STATIC_PEERS'] == '192.0.2.9'
    assert '192.0.2.9' in (peers / settings['FASTRTPS_DEFAULT_PROFILES_FILE']).read_text()


def test_init_here_respects_trust_and_existing_instructions(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    home = tmp_path / 'personal'
    args = ['--home', str(home), 'init']
    Path('AGENTS.md').write_text('Ask before moving.\n')
    Path('README.md').write_text('My arm')
    assert main(args) == 2
    assert not Path('.openrua').exists()
    assert main([*args, '--trust-workspace']) == 0
    assert main(args) == 0
    instructions = Path('AGENTS.md').read_text()
    assert instructions.startswith('Ask before moving.')
    assert instructions.count('## OpenRUA robot project') == 1
    assert Path('README.md').read_text() == 'My arm'
    assert not Path('tools').exists()
    assert not Path('.openrua/settings.json').exists()


def test_interactive_init_can_cancel_and_save_without_an_agent(tmp_path, monkeypatch):
    from openrua.config import projects
    from openrua.terminal import launcher
    import sys
    root = tmp_path / 'panda'
    home = tmp_path / 'personal'
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: True)
    monkeypatch.setattr(sys.stdout, 'isatty', lambda: True)
    args = ['--home', str(home), 'init', str(root)]
    monkeypatch.setattr(launcher, 'run_screen', lambda spec: {'action': 'quit'})
    assert main(args) == 0
    assert not root.exists()
    def choose(spec):
        assert spec['init_only'] and spec['project'] == str(root)
        return {'action': 'init', 'values': next(e['selection'] for e in spec['environments']
                                                  if not e['selection']['bench'])}
    monkeypatch.setattr(launcher, 'run_screen', choose)
    assert main(args) == 0
    saved = projects.selection(root)
    assert not saved['agent'] and not saved['model']
    assert Path(saved['robot']).is_relative_to(root)
    assert (root / 'tools/perception/check_cameras.py').exists()
    assert not (root / '.openrua/runs').exists()
    assert not home.exists()


def test_init_refresh_and_session_manifests_are_independent(tmp_path, monkeypatch):
    from openrua.config import compose, projects
    from openrua.sandbox import project
    root = tmp_path / 'project'
    root.mkdir()
    monkeypatch.chdir(root)
    Path('machine.yaml').write_text('old machine')
    robot = Path('robot.yaml')
    robot.write_text(REAL.replace('list: []', 'list: [{name: palm, type: ./camera.yaml}]'))
    camera = Path('camera.yaml')
    camera.write_text('model: stereo\ntopics: {color: "/{name}/rgb", info: "/{name}/info"}\n')
    home = tmp_path / 'personal'
    args = ['--home', str(home)]
    assert main([*args, 'config', 'set', '--trust-workspace', '--robot', './robot.yaml',
                 '--agent', 'codex', '--model', 'mine']) == 0
    tool = Path('tools/perception/check_cameras.py')
    tool.write_text('raise AssertionError("user program must never run on setup")\n')
    snap = tool.with_name('cam_snap.py')
    snap.unlink()
    manifest = Path('.openrua/cameras.yaml')
    assert '/palm/rgb' in manifest.read_text()
    camera.write_text(camera.read_text().replace('rgb', 'new'))
    assert main([*args, 'init']) == 0
    assert '/palm/new' in manifest.read_text()
    assert projects.selection(root)['model'] == 'mine'
    template = robot.read_text()
    for name in ('one', 'two'):
        robot.write_text(template.replace('palm', name))
        cfg = compose('./robot.yaml', home=home).cfg
        project.prepare(cfg, root, tmp_path / name)
    for name in ('one', 'two'):
        assert f'/{name}/new' in (tmp_path / name / 'machine.yaml').read_text()
        assert '--machine /workspace/.openrua/runtime/machine.yaml' in (tmp_path / name / 'README.md').read_text()
    assert '/palm/new' in manifest.read_text()
    assert Path('machine.yaml').read_text() == 'old machine'
    assert tool.read_text().startswith('raise AssertionError')
    assert not snap.exists()
    robot.write_text(REAL)
    assert main([*args, 'init']) == 0
    assert yaml.safe_load(manifest.read_text())['sensors'] == []


def test_init_does_not_follow_project_links_or_replace_foreign_manifest(tmp_path):
    root = tmp_path / 'project'
    root.mkdir()
    outside = tmp_path / 'other'
    outside.mkdir()
    (root / 'tools').symlink_to(outside)
    args = ['--home', str(tmp_path / 'personal'), 'init', str(root), '--trust-workspace',
            '--robot', 'panda', '--sim', 'robosuite']
    assert main(args) == 2
    assert not list(outside.iterdir())
    (root / 'tools').unlink()
    target = root / '.openrua/cameras.yaml'
    target.write_text('mine')
    assert main(args) == 2
    assert target.read_text() == 'mine'
    assert not (root / '.openrua/settings.json').exists()


def test_benchmark_supplies_its_own_environment(tmp_path):
    from openrua.config import projects
    root = tmp_path / 'project'
    args = ['--home', str(tmp_path / 'personal'), 'init', str(root)]
    assert main([*args, '--bench', 'libero_pro']) == 0
    saved = projects.selection(root)
    assert [Path(saved[key]).stem for key in ('robot', 'sim', 'bench')] == ['panda', 'robosuite', 'libero_pro']
    assert main([*args, '--trust-workspace']) == 0
    assert projects.selection(root) == saved


def test_reselecting_a_bundled_scene_uses_local_camera_edits(tmp_path):
    from openrua.config import projects
    root = tmp_path / 'project'
    args = ['--home', str(tmp_path / 'home'), 'init', str(root), '--trust-workspace',
            '--robot', 'panda', '--sim', 'robosuite']
    assert main(args) == 0
    simulator = Path(projects.selection(root)['sim'])
    simulator.write_text(simulator.read_text().replace('record: [agentview, robot0_eye_in_hand]',
                                                       'record: [myview]'))
    assert main(args) == 0
    cameras = yaml.safe_load((root / '.openrua/cameras.yaml').read_text())
    assert [s['name'] for s in cameras['sensors']] == ['myview']


def test_native_handoff_keeps_project_edits_and_live_scene_cameras(tmp_path):
    import subprocess
    import sys
    from openrua.config import compose
    from openrua.sandbox import project
    home, root = tmp_path / 'home', tmp_path / 'project'
    args = ['--home', str(home), 'init', str(root), '--robot', 'panda', '--sim', 'robosuite']
    assert main(args) == 0
    assert (root / 'CLAUDE.md').read_text().strip() == '@AGENTS.md'
    guide = (root / 'README.md').read_text()
    assert 'check_cameras.py --timeout 10' in guide and 'cam_snap.py agentview' in guide
    camera = root / 'tools/perception/cam_snap.py'
    subprocess.run([sys.executable, '-S', str(camera), '--help'], check=True)
    camera.write_text('# project camera program')
    (root / 'CLAUDE.md').write_text('Project rules')
    project.prepare(compose('panda', 'robosuite', home=home).cfg, root, tmp_path / 'live')
    sensors = yaml.safe_load((tmp_path / 'live/machine.yaml').read_text())['sensors']
    assert [s['name'] for s in sensors if s['kind'] == 'camera'] == ['agentview', 'robot0_eye_in_hand']
    assert any(s['kind'] == 'camera_set' for s in sensors)
    assert sensors == yaml.safe_load((root / 'machine.yaml').read_text())['sensors']
    assert (root / 'CLAUDE.md').read_text() == 'Project rules'
    assert camera.read_text() == '# project camera program'
    existing = tmp_path / 'existing'
    (existing / '.claude').mkdir(parents=True)
    (existing / '.claude/CLAUDE.md').write_text('Original instructions')
    assert main(['--home', str(home), 'init', str(existing), '--trust-workspace']) == 0
    assert not (existing / 'CLAUDE.md').exists()
