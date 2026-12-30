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
    assert '--check-addons' in updates.addon_notice(root, home)
    assert not updates.addon_notice(root, home)
    before = {p: p.read_bytes() for p in root.rglob('*') if p.is_file()}
    assert main([*args, '--check-addons']) == 0
    out = capsys.readouterr().out
    assert '-local changes' in out and '+updated example' in out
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


def test_trial_sources_are_disjoint_and_come_from_the_same_addons():
    files = workspace.template_files(workspace.ADDONS.parent / 'workspace')
    paths = []
    for name in workspace.ADDON_NAMES:
        group = workspace.addon_files(name)
        assert group and all(files[path] == source for path, source in group.items())
        paths.extend(group)
    assert len(paths) == len(set(paths)) == 6
