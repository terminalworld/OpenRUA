"""The host editor keeps the conversation. OpenRUA owns the named environment."""

import json
from types import SimpleNamespace

import pytest

from openrua.cli import build_parser, main
from openrua.cli.commands import run, up
from openrua.config import paths
from openrua.runner import control, live_state, service


@pytest.fixture
def project(tmp_path, monkeypatch):
    root = tmp_path / "work space"
    root.mkdir()
    monkeypatch.chdir(root)
    return root


def test_detach_preserves_arguments_and_does_not_reconnect(tmp_path, project, monkeypatch):
    seen = []
    def start(argv, endpoint, log, lock, **options):
        assert options['fresh'] and endpoint == tmp_path / 'sandboxes/desk/control.json'
        seen.append(build_parser().parse_args(argv[3:]))
    monkeypatch.setattr(up.service, 'start', start)
    assert main(['--home', str(tmp_path), '--name', 'desk', '-C', str(project), 'up', 'panda',
                 '--sim', 'robosuite', '--detach', '--no-agent', '--trust-workspace',
                 '--init-state', '7', '--task', '-x; echo hi', '--ros-domain', '8']) == 0
    child, = seen
    assert child.name == 'desk' and child.workspace == str(project)
    assert child.no_agent and not child.detach
    assert (child.init_state, child.ros_domain, child.task) == (7, 8, '-x; echo hi')
    assert child.sim == 'robosuite' and child.robot == 'panda'


def test_detach_refuses_existing_handle_and_invalid_combinations(tmp_path, project):
    root = paths.sandbox_dir('used', tmp_path)
    root.mkdir(parents=True)
    args = ['--home', str(tmp_path), 'up', '--name', 'used', '--trust-workspace', '--detach', '--no-agent']
    assert main(args) == 69
    assert main([*args, '--agent', 'custom']) == 2
    assert main([*args, '--internet', 'model-only']) == 2
    assert not list(root.iterdir())


def test_interrupted_detach_reports_uncertainty(tmp_path, project, monkeypatch, capsys):
    def interrupt(*a, **kw):
        raise KeyboardInterrupt()
    monkeypatch.setattr(service, 'start', interrupt)
    assert main(['--home', str(tmp_path), 'up', '-d', '--name', 'mine', '--trust-workspace']) == 130
    assert 'ps --name mine' in capsys.readouterr().err


def test_only_execute_in_the_verified_project_and_program_sandbox(tmp_path, project, monkeypatch, capsys):
    def save(**kw):
        live_state.save('mine', tmp_path, status='running', project=str(project), backend='sim',
                        sandbox='a' * 64, sim_id='b' * 64, **kw)
    monkeypatch.setattr(service, 'connect', lambda endpoint: None)
    def inspect(argv, **kwargs):
        assert argv[-2:] == ['a'*64, 'b'*64]
        return SimpleNamespace(returncode=0, stdout='true\ntrue\n')
    monkeypatch.setattr(control.subprocess, 'run', inspect)
    seen = []
    monkeypatch.setattr(run.os, 'execvp', lambda cmd, argv: seen.append(argv))
    args = ['--home', str(tmp_path), '--name', 'mine']
    words = ['--', 'python3', 'program name.py', '--name', 'x', '$HOME; echo literal']
    save()
    assert main([*args, 'run', *words]) == 2
    save(interactive=True)
    assert main([*args, 'run', *words]) == 2
    save(programs_only=True)
    assert main([*args, 'run', '-C', str(tmp_path), *words]) == 2
    assert main([*args, 'run', '--']) == 2
    assert not seen
    assert main([*args, 'run', *words]) == 0
    argv, = seen
    assert argv[-len(words)+1:] == words[1:]
    assert argv[:8] == ['docker', 'exec', '-i', '-u', 'robot', '-w', '/workspace', 'a'*64]
    assert main([*args, 'ps', '--json']) == 0
    row = json.loads(capsys.readouterr().out)
    assert row['name'] == 'mine' and row['programs_only'] and row['status'] == 'running'
    assert main([*args, 'down', '--run', 'wrong']) == 2
    live_state.stopped('mine', tmp_path)
    assert main([*args, 'run', *words]) == 2
    assert main([*args, 'ps', '--json']) == 0
    assert json.loads(capsys.readouterr().out)['status'] == 'stopped'
    assert len(seen) == 1


def test_unconfirmed_owner_or_failed_simulator_refuses_command(tmp_path, project, monkeypatch):
    live_state.save('mine', tmp_path, status='running', programs_only=True,
                    project=str(project), backend='sim', sandbox='a' * 64, sim_id='b' * 64)
    args = ['--home', str(tmp_path), 'run', '--name', 'mine', '--', 'true']
    assert main(args) == 69
    monkeypatch.setattr(service, 'connect', lambda path: None)
    monkeypatch.setattr(control.subprocess, 'run', lambda *a, **kw:
                        SimpleNamespace(returncode=0, stdout='true\nfalse', stderr=''))
    assert main(args) == 69
