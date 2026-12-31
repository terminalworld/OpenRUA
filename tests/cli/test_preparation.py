"""Preparation builds the selected dependencies and never starts a failed setup."""
import hashlib
import io
import json
from types import SimpleNamespace

import pytest

from openrua.config import compose
from openrua.cli import preparation
from openrua.errors import UnavailableError


def values():
    return dict(robot='panda-omron', sim='robosuite', bench='robocasa365',
                agent='codex', model='', name='test')


def test_build_plan_uses_benchmark_image_and_its_ros_distro(tmp_path):
    cfg = compose(None, None, 'robocasa365', tmp_path, agent='codex')
    plan = preparation.image_commands(cfg)
    assert plan[0] == ('openrua-sim-robocasa365', ['build', '--bench', cfg.source])
    assert plan[1][0] == 'openrua-sandbox-humble'
    assert plan[1][1][-2:] == ['--agent', 'codex']
    assert 'humble' in plan[1][1]


def test_the_proxy_image_is_prepared_only_for_a_session_kept_to_its_model_service(tmp_path):
    cfg = compose(None, None, 'robocasa365', tmp_path, agent='codex')
    assert 'openrua-proxy' not in [image for image, _ in preparation.image_commands(cfg)]
    assert 'openrua-proxy' not in [image for image, _ in preparation.image_commands(
        cfg, limits={'internet': 'open'})]
    plan = preparation.image_commands(cfg, limits={'internet': 'model-only'})
    assert plan[-1] == ('openrua-proxy', ['build', 'proxy'])


def test_prepare_builds_missing_only_and_retry_reuses_completed_images(tmp_path, monkeypatch):
    monkeypatch.setattr(preparation.subprocess, 'run', lambda *a, **k: SimpleNamespace(returncode=0, stderr=''))
    have, calls, fail = set(), [], [True]
    monkeypatch.setattr(preparation, 'image_exists', lambda image: image in have)
    def build(argv, **kwargs):
        calls.append(argv)
        if '--bench' in argv:
            image = 'openrua-sim-robocasa365'
        elif 'sandbox' in argv:
            image = 'openrua-sandbox-humble'
        else:
            image = 'openrua-proxy'
        code = 1 if image.endswith('sandbox-humble') and fail[0] else 0
        if not code: have.add(image)
        return SimpleNamespace(stdout=io.StringIO('Docker build output\n'), wait=lambda: code)
    monkeypatch.setattr(preparation.subprocess, 'Popen', build)
    progress = []
    with pytest.raises(UnavailableError, match='Log:'):
        preparation.prepare(tmp_path, values(), progress.append)
    assert len(calls) == 2 and have == {'openrua-sim-robocasa365'}
    assert any('Docker build output' in p.read_text() for p in (tmp_path / 'preparation').glob('*.log'))
    fail[0] = False
    preparation.prepare(tmp_path, values(), progress.append)
    # a free session needs no proxy, so none is built
    assert len(calls) == 3 and have == {'openrua-sim-robocasa365', 'openrua-sandbox-humble'}
    preparation.prepare(tmp_path, values(), progress.append)
    assert len(calls) == 3
    # a session kept to its model service needs the proxy image too
    preparation.prepare(tmp_path, values(), progress.append, limits={'internet': 'model-only'})
    assert calls[-1][-2:] == ['build', 'proxy']
    assert len(calls) == 4 and 'openrua-proxy' in have


def test_no_build_when_docker_cannot_be_reached(tmp_path, monkeypatch):
    seen = []
    def docker(*args, **kwargs):
        assert seen == ['[prepare] Checking Docker']
        return SimpleNamespace(returncode=1, stderr='permission denied')
    monkeypatch.setattr(preparation.subprocess, 'run', docker)
    monkeypatch.setattr(preparation.subprocess, 'Popen', lambda *a, **k: pytest.fail('must not build'))
    with pytest.raises(UnavailableError, match='permission denied'):
        preparation.prepare(tmp_path, values(), seen.append)


@pytest.mark.parametrize('change', ['none', 'permissions', 'base', 'bridge', 'tag', 'unlabelled', 'benchmark', 'linked', 'unchanged-link'])
def test_project_simulator_reuse_requires_matching_inputs(tmp_path, monkeypatch, change):
    from openrua.config import projects
    from openrua.robot.sim import build as sim_build
    from openrua.config.inputs import project_image_key
    from openrua.config.schema import sim_image

    root = tmp_path / 'project'
    benchmark = change in ('benchmark', 'linked', 'unchanged-link')
    choice = dict(robot='', sim='', bench='libero_pro') if benchmark else dict(robot='panda', sim='robosuite', bench='')
    projects.save_selection(root, dict(**choice, agent='codex', model=''))
    selection = projects.selection(root)
    cfg = compose(selection['robot'], selection['sim'], selection['bench'], home=tmp_path)
    if change in ('linked', 'unchanged-link'):
        from pathlib import Path
        assets = tmp_path / "assets"
        assets.mkdir()
        (assets / "scene").write_text("original")
        (Path(cfg.install['here']) / 'assets').symlink_to(assets, target_is_directory=True)
    name = 'libero_pro' if benchmark else 'robosuite'
    old = sim_image(project_image_key(name, cfg.install, version='0.39.0'))
    if change == 'linked':
        (assets / "scene").write_text("new scene")
    if change == 'permissions':
        requirements = root / '.openrua/configs/simulators/robosuite/requirements.txt'
        requirements.chmod(requirements.stat().st_mode ^ 0o100)
    cfg = compose(selection['robot'], selection['sim'], selection['bench'], home=tmp_path)
    target = cfg.cfg['machine']['backend']['image']
    have = {cfg.cfg['machine']['backend']['sandbox_image']}
    lookups, builds, tags = [], [], []

    def docker(argv, **kwargs):
        output = ''
        if argv[:3] == ['docker', 'image', 'ls']:
            lookups.append(argv)
            output = 'sha256:abcd\n'
        elif argv[:3] == ['docker', 'image', 'inspect']:
            assert argv[3:] == ['sha256:abcd']
            recipe = lookups[0][-1].split('=')[-1]
            distro = cfg.install['ros_distro']
            base = hashlib.sha256((sim_build._HERE / f'Dockerfile.{distro}').read_bytes()).hexdigest()
            if change == 'base':
                base = 'different'
            if change == 'bridge':
                recipe = 'different'
            tag = 'custom' if change == 'tag' else old
            labels = {sim_build.LABEL_VERSION: '0.39.0', sim_build.LABEL_FINGERPRINT: recipe,
                      sim_build.LABEL_BASE: base}
            output = json.dumps([dict(Id='sha256:abcd', RepoTags=[tag + ':latest'],
                                      Config=dict(Labels=None if change == 'unlabelled' else labels))])
        elif argv[:3] == ['docker', 'image', 'tag']:
            tags.append(argv[3:])
            have.add(argv[-1])
        else:
            assert argv[:2] == ['docker', 'info']
        return SimpleNamespace(returncode=0, stdout=output, stderr='')

    def build(argv, **kwargs):
        builds.append(argv)
        have.add(target)
        return SimpleNamespace(stdout=io.StringIO(), wait=lambda: 0)

    monkeypatch.setattr(preparation.subprocess, 'run', docker)
    monkeypatch.setattr(preparation.subprocess, 'Popen', build)
    monkeypatch.setattr(preparation, 'image_exists', have.__contains__)
    monkeypatch.setattr(preparation, 'cli_ready', lambda *a: True)
    for only in (True, False, False):
        preparation.prepare_resolved(tmp_path, cfg, SimpleNamespace(sandbox_cli_check=lambda: ('', 'true')),
                                     selection['bench'], lambda msg: None, environment_only=only)
        assert len(lookups) == int(not only)
    matches = change in ('none', 'benchmark', 'unchanged-link')
    assert tags == ([['sha256:abcd', target]] if matches else [])
    assert len(builds) == int(not matches)
