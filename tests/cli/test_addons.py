"""Project sources remain editable and independent of the active connection."""

import json

import pytest

from openrua.cli import main, updates
from openrua.runner import addons
from openrua.sandbox import project, SandboxError, workspace


def test_add_only_selected_sources_and_keep_environment(tmp_path, capsys):
    root = tmp_path / 'my project'
    args = ['--home', str(tmp_path / 'home'), 'init', str(root), '--trust-workspace']
    assert main([*args, '--addons', 'none', '--robot', 'panda', '--sim', 'robosuite']) == 0
    assert not (root / 'tools').exists()
    assert not (root / 'README.md').exists()
    assert main(args) == 0
    assert not (root / 'tools').exists()
    settings = root / '.openrua/settings.json'
    settings.write_text('saved by a different version')
    camera = root / '.openrua/cameras.yaml'
    camera.write_text('private snapshot')
    local = root / 'tools/action/fjt_send.py'
    local.parent.mkdir(parents=True)
    local.write_text('mine')
    assert main([*args, '--addons', 'arm,depth']) == 0
    assert 'Kept your existing files: tools/action/fjt_send.py' in capsys.readouterr().out
    assert {p.name for p in root.glob('tools/*/*.py')} == {'fjt_send.py', 'ik_move.py', 'px2world.py'}
    assert local.read_text() == 'mine'
    assert settings.read_text() == 'saved by a different version'
    assert camera.read_text() == 'private snapshot'
    assert set(json.loads((root / '.openrua/addons.json').read_text())) == {
        'tools/action/ik_move.py', 'tools/perception/px2world.py'}


def test_update_notice_and_review_preserve_edits_and_deletions(tmp_path, monkeypatch, capsys):
    root, home = tmp_path / 'project', tmp_path / 'home'
    args = ['--home', str(home), 'init', str(root), '--trust-workspace']
    assert main([*args, '--addons', 'arm']) == 0
    path = root / 'tools/action/ik_move.py'
    path.write_text('local changes\n')
    assert not updates.addon_notice(root, home)
    offered = tmp_path / 'new.py'
    offered.write_text('updated example\n')
    monkeypatch.setattr(addons, 'sources', lambda names: {path.relative_to(root): offered})
    assert 'addons check' in updates.addon_notice(root, home)
    assert not updates.addon_notice(root, home)
    before = {p: p.read_bytes() for p in root.rglob('*') if p.is_file()}
    assert main([*args, '--check-addons']) == 0
    out = capsys.readouterr().out
    assert '-local changes' in out and '+updated example' in out
    assert main(['--home', str(home), 'addons', 'check', '-C', str(root), '--trust-workspace']) == 0
    assert '-local changes' in capsys.readouterr().out
    assert {p: p.read_bytes() for p in root.rglob('*') if p.is_file()} == before
    path.write_bytes(offered.read_bytes())
    assert not addons.updates(root)
    path.unlink()
    offered.write_text('another version')
    assert not updates.addon_notice(root, home)
    assert not path.exists()


def test_addons_reject_unknown_names_and_links(tmp_path):
    root = tmp_path / 'robot'
    args = ['--home', str(tmp_path / 'home'), 'init', str(root), '--trust-workspace', '--addons']
    assert main([*args, 'arm,../']) == 2
    assert not root.exists()
    root.mkdir()
    (root / 'tools').symlink_to(tmp_path)
    assert main([*args, 'camera']) == 2
    assert not (tmp_path / 'perception').exists()


def test_runtime_mounts_replace_only_the_previous_connection(tmp_path):
    root = tmp_path / 'robot'
    project.initialize(root)
    first, second = tmp_path / 'first', tmp_path / 'second'
    mounts = project.runtime_mounts(root, first, ('/data:/data:ro',))
    fresh = project.runtime_mounts(root, second, mounts)
    assert set(fresh) == {'/data:/data:ro', f'{second}:/robot:ro', f'{second}:{project.RUNTIME}:ro'}
    target = root / '.openrua/runtime'
    assert not list(target.iterdir())
    existing = target / 'machine.yaml'
    existing.write_text('mine')
    with pytest.raises(SandboxError, match='Move'):
        project.runtime_mounts(root, first, ())
    assert existing.read_text() == 'mine'
    target.rename(root / 'saved')
    target.symlink_to(root / 'saved')
    with pytest.raises(SandboxError, match='Move'):
        project.runtime_mounts(root, first, ())


def test_only_the_selected_project_gets_the_camera_method(tmp_path, capsys):
    root = tmp_path / 'project'
    args = ['--home', str(tmp_path / 'home')]
    init = [*args, 'init', str(root), '--trust-workspace']
    assert main([*init, '--robot', 'panda', '--sim', 'robosuite']) == 0
    skill = root / '.agents/skills/camera-check/SKILL.md'
    assert not skill.exists()
    snap = root / 'tools/perception/cam_snap.py'
    snap.write_text('# local changes')
    config = root / '.openrua/settings.json'
    before = config.read_bytes()
    assert main([*init, '--addons', 'camera-check,depth']) == 0
    assert snap.read_text() == '# local changes'
    assert config.read_bytes() == before
    assert (root / 'tools/perception/px2world.py').exists()
    assert (skill.parent / 'references/cameras.md').exists()
    assert not (root / '.claude/skills').exists()
    assert 'openrua skills show camera-check' in capsys.readouterr().out
    cli = [*args, 'skills', '-C', str(root)]
    assert main([*cli, 'list', '--json']) == 0
    entry, = json.loads(capsys.readouterr().out)
    assert entry['name'] == 'camera-check' and entry['scope'] == 'project' and not entry['error']
    assert main([*cli, 'show', 'camera-check']) == 0
    assert 'check_cameras.py' in capsys.readouterr().out
    skill.write_text('User instructions')
    assert main([*init, '--addons', 'camera-check']) == 0
    assert skill.read_text() == 'User instructions'
    assert not addons.updates(root)
    assert not (tmp_path / 'home/sandboxes').exists()


@pytest.mark.parametrize('location', ['.agents/skills/camera-check', '.claude/skills/camera-check',
                                      '.agents/skills/another-folder'])
def test_keep_existing_skill_and_references_together(tmp_path, capsys, location):
    root = tmp_path / 'project'
    existing = root / location
    existing.mkdir(parents=True)
    method = existing / 'SKILL.md'
    method.write_text('---\nname: camera-check\ndescription: Our own method\n---\n')
    args = ['--home', str(tmp_path / 'home'), 'init', str(root), '--trust-workspace', '--addons']
    assert main([*args, 'camera-check']) == 2
    assert 'addons add camera' in capsys.readouterr().err
    assert list(existing.iterdir()) == [method]
    assert not (root / '.openrua/addons.json').exists()
    assert not (root / 'tools').exists()
    assert main([*args, 'camera']) == 0
    assert list(existing.iterdir()) == [method]


def test_addon_does_not_link_unrelated_native_skills(tmp_path):
    root = tmp_path / 'project'
    other = root / '.claude/skills/private'
    other.mkdir(parents=True)
    (other / 'SKILL.md').write_text('Keep this method here.')
    args = ['--home', str(tmp_path / 'home'), 'init', str(root), '--trust-workspace']
    assert main([*args, '--addons', 'camera-check']) == 0
    assert not (root / '.agents/skills/private').exists()
    assert list(other.parent.iterdir()) == [other]


def test_camera_check_works_on_its_own(tmp_path):
    root = tmp_path / 'panda'
    assert main(['--home', str(tmp_path / 'home'), 'init', str(root), '--robot', 'panda',
                 '--sim', 'robosuite', '--addons', 'camera-check']) == 0
    sources = addons.sources(['camera-check'])
    assert sources == addons.sources(['camera', 'camera-check'])
    assert len(sources) == 4
    for rel, source in sources.items():
        assert (root / rel).read_bytes() == source.read_bytes()
    assert (root / 'machine.yaml').exists()
    assert set(json.loads((root / '.openrua/addons.json').read_text())) == {str(p) for p in sources}


def test_trials_use_only_the_original_six_tools():
    files = workspace.template_files(workspace.ADDONS.parent / 'workspace')
    sources = addons.sources(addons.DESCRIPTIONS)
    copied = {p for p in files if p in sources}
    assert len(copied) == len(workspace.TRIAL_TOOLS) == 6
    assert all(p.parts[0] == 'tools' and files[p] == sources[p] for p in copied)
    assert not any('.agents' in p.parts for p in files)


def test_standalone_addons_only_supply_selected_files(tmp_path, capsys):
    home = tmp_path / 'home'
    root = tmp_path / 'existing project'
    root.mkdir()
    (root / '.gitignore').write_text('my files')
    args = ['--home', str(home), 'addons']
    target = ['-C', str(root), '--trust-workspace']
    assert main([*args, 'check', *target]) == 2
    assert main([*args, 'check', '-C', str(root / 'missing'), '--trust-workspace']) == 2
    assert main([*args, 'list']) == 0
    assert 'camera-check' in capsys.readouterr().out
    assert main([*args, 'add', 'camera', 'unknown', *target]) == 2
    assert list(root.iterdir()) == [root / '.gitignore']
    assert main([*args, 'add', 'camera-check', 'depth', *target]) == 0
    assert (root / '.agents/skills/camera-check/SKILL.md').is_file()
    assert (root / '.gitignore').read_text() == 'my files'
    for path in ('AGENTS.md', 'CLAUDE.md', 'robot.yaml', '.openrua/settings.json', '.openrua/cameras.yaml'):
        assert not (root / path).exists()
    local = root / 'tools/perception/px2world.py'
    local.write_text('custom')
    before = {p: p.read_bytes() for p in root.rglob('*') if p.is_file()}
    assert main([*args, 'add', 'depth', '-C', str(root)]) == 0
    assert 'Kept your existing files: tools/perception/px2world.py' in capsys.readouterr().out
    assert main([*args, 'check', '-C', str(root)]) == 0
    assert before == {p: p.read_bytes() for p in root.rglob('*') if p.is_file()}


def test_session_addons_only_write_bundled_files_in_trusted_project(tmp_path):
    import asyncio
    from openrua.cli.commands import addons as addon_cli
    from openrua.config import projects
    from openrua.sessions.client import Client
    from tests.sessions.test_http import running_server, stop

    root, home = tmp_path / 'project', tmp_path / 'home'
    root.mkdir()

    async def run():
        store, session, native, execution, server = await running_server(
            tmp_path / 'http-owner', actions={'addons': addon_cli.session_action(home, lambda: root)})
        try:
            client = Client(server.url, server.token)

            async def request(**body):
                result = await asyncio.to_thread(client.request, '/api/actions/addons', body)
                return result['result']

            items = await request(operation='list')
            camera = next(item for item in items if item['name'] == 'camera')
            with pytest.raises(RuntimeError, match='trusted project'):
                await request(operation='add', name='camera')
            projects.trust(root, home)
            for params in ({'name': '../'}, {'name': 'camera', 'path': str(tmp_path)}):
                with pytest.raises(RuntimeError, match='Choose an addon'):
                    await request(operation='add', **params)
            assert not list(root.iterdir())
            result = await request(operation='add', name='camera')
            assert result['added'] == camera['files']
            assert all((root / path).is_file() for path in result['added'])
            assert await request(operation='add', name='camera') == {'added': [], 'kept': camera['files']}
            other = tmp_path / 'other'
            other.mkdir()
            projects.trust(other, home)
            root.rename(tmp_path / 'moved')
            root.symlink_to(other)
            with pytest.raises(RuntimeError, match='trusted project'):
                await request(operation='add', name='camera')
            assert not list(other.iterdir())
            assert store.snapshot()['state']['messages'] == []
            assert not any('submit' in frame for frame in native.writes)
        finally:
            await stop(store, execution, server)

    asyncio.run(run())
