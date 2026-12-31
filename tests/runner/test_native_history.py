"""A named history belongs to one project and agent. One owner at a time."""

from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
import shutil

import pytest

from openrua import agents
from openrua.cli import build_parser
from openrua.cli.commands import agent, clean, up
from openrua.errors import UsageError, UnavailableError
from openrua.runner import live, live_state, native_history


@pytest.fixture
def project(tmp_path, monkeypatch):
    monkeypatch.setattr(native_history, '_check_mount', lambda path: None)
    root = tmp_path / 'project'
    root.mkdir()
    return root


@pytest.mark.parametrize('spec, destination', [('codex', '/codex-home/sessions'),
                                               ('claude-code', '/claude-config/projects')])
def test_history_survives_session_cleanup_and_is_exclusive(tmp_path, project, spec, destination, monkeypatch):
    home = tmp_path / 'home'
    adapter = agents.get(spec)
    with native_history.use(home, 'desk', project, spec, adapter) as mount:
        source, target = mount.split(':')
        assert target == destination
        assert Path(source).stat().st_mode & 0o777 == 0o700
        message = Path(source) / 'test.jsonl'
        message.write_text('test message')
        with pytest.raises(UnavailableError, match='already in use'):
            with native_history.use(home, 'desk', project, spec, adapter):
                pytest.fail('concurrent writer')
    live_state.save('old', home, status='stopped', native_history='desk', mounts=[mount])
    monkeypatch.setattr(clean, 'running', lambda identifiers: False)
    args = build_parser().parse_args(['--home', str(home), 'clean', '--name', 'old'])
    assert clean.run(args) == 0
    assert not live_state.path('old', home).exists()
    with native_history.use(home, 'desk', project, spec + '@1.0', adapter) as reopened:
        assert reopened == mount
        assert message.read_text() == 'test message'
    with native_history.use(home, 'other', project, spec, adapter) as fresh:
        assert not any(Path(fresh.split(':')[0]).iterdir())


def test_history_never_follows_another_agent_or_a_reused_project_path(tmp_path, project):
    home = tmp_path / 'home'
    adapter = agents.get('codex')
    with native_history.use(home, 'desk', project, 'codex', adapter):
        pass
    with pytest.raises(UsageError, match='another project or agent'):
        with native_history.use(home, 'desk', project, 'claude-code', agents.get('claude-code')):
            pytest.fail()
    project.rename(tmp_path / 'moved')
    project.mkdir()
    for other in (project, tmp_path / 'moved'):
        with pytest.raises(UsageError, match='another project or agent'):
            with native_history.use(home, 'desk', other, 'codex', adapter):
                pytest.fail()


@pytest.mark.parametrize('name', ['../other', '.', '', 'a:b', '/data'])
def test_no_paths_as_history_names(tmp_path, name):
    with pytest.raises(UsageError, match='history name'):
        native_history.directory(tmp_path, name, agents.get('codex'))


def test_private_storage_cannot_be_rerouted(tmp_path, project):
    adapter = agents.get('codex')
    home = tmp_path / 'home'
    home.mkdir()
    (home / 'native-history').symlink_to(project)
    for bad_home in (home, project / '.openrua'):
        with pytest.raises(UsageError):
            with native_history.use(bad_home, 'desk', project, 'codex', adapter):
                pytest.fail()
    assert not any(project.iterdir())


def test_history_is_selected_after_suite_overrides(tmp_path, project, monkeypatch):
    from openrua import config
    home = tmp_path / 'home'
    args = build_parser().parse_args(['--home', str(home), 'up', 'panda', '--sim', 'robosuite',
                                     '--workspace', str(project), '--agent', 'codex', '--task-suite', 'test',
                                     '--history', 'desk'])
    resolved = config.compose('panda', 'robosuite', '', home, agent='codex')
    resolved.cfg['suite_overrides'] = {'test': {'agent': {'name': 'claude-code'}}}
    monkeypatch.setattr(live, 'compose', lambda *a, **k: resolved)
    monkeypatch.setattr(up, 'notice_update', lambda args: None)
    def before_start(*args):
        raise RuntimeError("test startup failure")
    monkeypatch.setattr(live, 'ensure_networks', before_start)
    adapter = agents.get('claude-code')
    with ExitStack() as owner:
        with pytest.raises(RuntimeError, match='startup failure'):
            up.open_session(args, owner=owner)
        with pytest.raises(UnavailableError, match='already in use'):
            with native_history.use(home, 'desk', project, 'claude-code', adapter):
                pytest.fail()
    with native_history.use(home, 'desk', project, 'claude-code', adapter) as mount:
        assert mount.endswith(':/claude-config/projects')


def test_replacing_project_with_same_path_cannot_inherit_history(tmp_path, project):
    home = tmp_path / 'home'
    adapter = agents.get('codex')
    with native_history.use(home, 'desk', project, 'codex', adapter):
        pass
    shutil.rmtree(project)
    project.mkdir()
    with pytest.raises(UsageError, match='another project'):
        with native_history.use(home, 'desk', project, 'codex', adapter):
            pytest.fail()


def test_orphaned_container_keeps_exclusive_access(tmp_path, monkeypatch):
    def mounted(argv, **kwargs):
        assert f'volume={tmp_path}' in argv
        return SimpleNamespace(stdout='old-sandbox')
    monkeypatch.setattr(native_history.subprocess, 'run', mounted)
    with pytest.raises(UnavailableError, match="old-sandbox"):
        native_history._check_mount(tmp_path)


def test_named_history_cannot_be_switched_on_a_running_session(tmp_path, monkeypatch):
    monkeypatch.setattr(agent, "inspect_session", live_state.load)
    live_state.save('desk', tmp_path, agent='codex', native_history='work', sandbox='box', model='m', proxy='')
    monkeypatch.setattr(agent.os, 'execvp', lambda *a: pytest.fail('unexpected launch'))
    for flags in (['--history', 'other'], ['--agent', 'claude-code'], ['--workspace', 'other', '--history', 'work']):
        args = build_parser().parse_args(['--home', str(tmp_path), 'agent', '--name', 'desk', *flags])
        with pytest.raises(UsageError):
            agent.run(args)


def test_other_entry_points_do_not_select_native_history(tmp_path):
    parser = build_parser()
    for command in (['exec', '--history', 'desk', 'probe'], ['serve', '--history', 'desk'],
                    ['bench', '--history', 'desk'], ['--history', 'desk']):
        with pytest.raises(SystemExit) as exc:
            parser.parse_args(command)
        assert exc.value.code == 2


def test_automatic_attachment_rechecks_project_identity(tmp_path, project, monkeypatch):
    home = tmp_path / 'home'
    adapter = agents.get('codex')
    with native_history.use(home, 'desk', project, 'codex', adapter):
        live_state.save('room', home, agent='codex', project=str(project), native_history='desk',
                        sandbox='old', model='m', proxy='')
        monkeypatch.setattr(agent, 'native_sessions', lambda *a: ['room'])
        monkeypatch.setattr(agent, 'inspect_session', live_state.load)
        calls = []
        monkeypatch.setattr(agent.os, 'execvp', lambda *a: calls.append(a))
        args = build_parser().parse_args(['--home', str(home), 'agent', '--workspace', str(project)])
        agent.run(args)
        assert len(calls) == 1
        project.rename(tmp_path / 'old-project')
        project.mkdir()
        with pytest.raises(UsageError, match='another project'):
            agent.run(args)
        assert len(calls) == 1
        assert not any(project.iterdir())


def test_history_stays_separate_after_copy_back_to_original_path(tmp_path, project):
    home = tmp_path / 'home'
    adapter = agents.get('codex')
    with native_history.use(home, 'desk', project, 'codex', adapter):
        pass
    original = project.rename(tmp_path / 'original')
    shutil.copytree(original, project)
    with pytest.raises(UsageError, match='another project'):
        native_history.verify(home, 'desk', project, 'codex', adapter)


@pytest.mark.parametrize("collision", ["desk", "desk/data", "desk/project.json"])
def test_new_history_checks_storage_without_creating_it(tmp_path, project, collision):
    home = tmp_path / "home"
    adapter = agents.get("codex")
    native_history.verify(home, "desk", project, "codex", adapter, allow_new=True)
    assert not home.exists()
    path = home / "native-history" / collision
    path.parent.mkdir(parents=True)
    if collision.endswith("project.json"):
        path.mkdir()
    else:
        path.write_text("keep me")
    with pytest.raises(UsageError, match="Expected"):
        native_history.verify(home, "desk", project, "codex", adapter, allow_new=True)
    assert not any(project.iterdir())
