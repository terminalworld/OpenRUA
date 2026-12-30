"""A name is never evidence that a failed launch created a container."""

import subprocess

import pytest

from openrua.robot.real.up import up as driver
from openrua.robot.sim.up import up as simulator
from openrua.sandbox import SandboxError
from openrua.sandbox.up import up as sandbox


def test_create_conflict_preserves_the_existing_container(monkeypatch, tmp_path):
    calls = []
    def run(argv, **kwargs):
        calls.append(argv[1])
        if argv[1] == 'image':
            return subprocess.CompletedProcess(argv, 0)
        return subprocess.CompletedProcess(argv, 1, '', 'container name is already in use')
    monkeypatch.setattr(subprocess, 'run', run)
    with pytest.raises(SandboxError, match='already in use'):
        sandbox({}, tmp_path, name='example', image='image', seed_workspace=False)
    with pytest.raises(RuntimeError, match='already in use'):
        simulator('example', 'image', str(tmp_path / 'config.yaml'), 'suite', 0)
    with pytest.raises(RuntimeError, match='already in use'):
        driver('example', 'run', image='image')
    assert calls == ['image', 'create', 'create', 'create']


def test_failed_start_reclaims_only_the_created_id(monkeypatch, tmp_path):
    calls = []
    def run(argv, **kwargs):
        calls.append(argv)
        if argv[1] == 'start':
            return subprocess.CompletedProcess(argv, 1, '', 'network unavailable')
        return subprocess.CompletedProcess(argv, 0, 'a' * 64, '')
    monkeypatch.setattr(subprocess, 'run', run)
    with pytest.raises(SandboxError, match='network unavailable'):
        sandbox({}, tmp_path, name='example', image='image', seed_workspace=False)
    assert calls[-1] == ['docker', 'rm', '-f', 'a' * 64]


def test_sandbox_rejects_replacing_existing_containers(monkeypatch, tmp_path):
    monkeypatch.setattr(subprocess, 'run', lambda argv, **kw:
                        subprocess.CompletedProcess(argv, 0) if argv[1] == 'image' else pytest.fail(argv))
    with pytest.raises(SandboxError, match='--replace'):
        sandbox({}, tmp_path, name='example', image='image', seed_workspace=False,
                run_args=('--replace=true',))
