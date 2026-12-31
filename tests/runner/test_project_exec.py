"""Project exec reuses files across fresh runs; benchmarks retain isolated inputs."""

import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest

from openrua import agents
from openrua.cli import build_parser
from openrua.cli.commands import execute
from openrua.config import projects
from openrua.runner import main, session, trial
from openrua.sandbox import project
from tests.cli.test_exec import REAL
from tests.runner.test_trial_real import _harness


def apparatus(monkeypatch, tmp_path):
    handle, _, token = _harness(monkeypatch, tmp_path)
    calls, checks, contexts, prompts = [], [], [], []
    original_rpc = handle.rpc
    def rpc(command, **kwargs):
        original_rpc(command, **kwargs)
        return {'ok': True, 'success': False, 'language': 'inspect'}
    handle.rpc = rpc
    def bring_up(cfg, dest, sim, sandbox, suite, task_id, network, internet, mounts, *a, **kw):
        calls.append((dest, mounts, kw))
        return dest / 'config.yaml', handle, 0, sandbox
    def preflight(cfg, sandbox, agent, **kw):
        checks.append(kw)
        return {'ok': True, 'checks': [], 'failed': []}
    def provenance(*args, **kw):
        prompts.append(kw['prompt'])
        return {'prompt_sha256': hashlib.sha256(kw['prompt'].encode()).hexdigest(),
                'workspace_template_sha256': kw['template_hash']}
    monkeypatch.setattr(trial.recovery, '_engine', lambda: 'test-engine')
    monkeypatch.setattr(trial, 'bring_up', bring_up)
    monkeypatch.setattr(trial, 'run_preflight', preflight)
    monkeypatch.setattr(main, 'not_ready', lambda backend: [])
    monkeypatch.setattr(main.record, 'provenance', provenance)
    return handle, token, calls, checks, contexts, prompts


@pytest.mark.parametrize('backend', ['sim', 'real'])
@pytest.mark.parametrize('external_records', [False, True])
def test_two_exec_tasks_share_project_and_keep_separate_records(
        tmp_path, monkeypatch, proxy_address, backend, external_records, capsys):
    handle, token, calls, checks, contexts, prompts = apparatus(monkeypatch, tmp_path)
    root, home = tmp_path / 'project', tmp_path / 'home'
    root.mkdir(mode=0o750)
    monkeypatch.chdir(root)
    projects.trust(root, home)
    historical = {'machine.yaml': 'Previous observation\n', 'tools/custom.py': 'user tool\n',
                  'README.md': 'Project entry point\n', 'AGENTS.md': 'User instructions\n'}
    for name, content in historical.items():
        path = root / name
        path.parent.mkdir(exist_ok=True)
        path.write_text(content)
    (root / 'program.py').write_text(
        'from pathlib import Path\np = Path("count.txt")\n'
        'p.write_text(str(int(p.read_text()) + 1) if p.exists() else "1")\n')
    def operator(ctx):
        contexts.append(ctx)
        assert ctx['prompt_file'].read_text() == project.PROMPT
        subprocess.run([sys.executable, 'program.py'], cwd=root, check=True)
        return {'operator': 'fixture'}
    monkeypatch.setitem(main.OPERATORS, 'agent', operator)
    def run_set(cfg, source, args, user_home, label):
        args.token_file = str(token)
        args.credentials_dir = str(tmp_path / 'credentials')
        return main.run_set(cfg, source, args, user_home, label)
    monkeypatch.setattr(execute, 'run_set', run_set)
    profile = root / 'arm.yaml'
    profile.write_text(REAL)
    robot = str(profile) if backend == 'real' else 'panda'
    scene = [] if backend == 'real' else ['--sim', 'robosuite']
    projects.save_selection(root, dict(robot=robot, sim='' if backend == 'real' else 'robosuite', bench='', agent='codex', model=''))
    records = ['--runs-root', str(tmp_path / 'records')] if external_records else []
    for words in ([robot, 'inspect', *scene], ['continue', '--no-personal-skills']):
        # Two runs with the same requested name must not replace either record.
        args = build_parser().parse_args(['--home', str(home), 'exec', *words,
                                         '--run-id', 'trial @ one', '--no-record', *records])
        assert execute.run(args) == 0
    assert (root / 'count.txt').read_text() == '2'
    assert len(contexts) == 2 and contexts[0]['profile_dir'] != contexts[1]['profile_dir']
    assert capsys.readouterr().out.count('Your custom task is unscored.') == (1 if backend == 'sim' else 0)
    assert [ctx['task_language'] for ctx in contexts] == ['inspect', 'continue']
    assert [dest.parents[2].name for dest, _, _ in calls] == ['trial @ one', 'trial @ one-1']
    assert all(kw['recovery'] is not None for _, _, kw in calls)
    for personal, (dest, mounts, kw) in zip([True, False], calls, strict=True):
        assert any(m.startswith(f"{home}/skills:") for m in mounts) is personal
        assert kw['workspace'] == root and kw['seed_workspace'] is False
        old, = [m for m in mounts if m.endswith(':/robot:ro')]
        assert old.replace(':/robot:ro', ':/workspace/.openrua/runtime:ro') in mounts
        rec = json.loads((dest / 'result.json').read_text())
        prov = json.loads((dest / 'provenance.json').read_text())
        assert rec['project'] == prov['project'] == str(root)
        assert prov['personal_skills_enabled'] is personal
        assert rec['service_owner'] == prov['service_owner'] == ('external' if backend == 'real' else 'openrua')
        assert rec['containers']['sandbox_id'] == prov['containers']['sandbox_id']
        assert 'workspace_template_sha256' not in rec and 'workspace_template_sha256' not in prov
        assert rec['robot_materials_template_sha256'] == prov['robot_materials_template_sha256']
        assert not (Path(old.split(':')[0]) / 'tools').exists()
        assert prov['prompt_sha256'] == hashlib.sha256(project.PROMPT.encode()).hexdigest()
        assert rec['anomaly'] is None
    assert checks == [{'check_template_tools': False, 'check_credentials': True}] * 2
    assert prompts == [project.PROMPT] * 2
    assert (root.stat().st_mode & 0o777) == 0o750
    for name, content in historical.items():
        actual = (root / name).read_text()
        assert actual.startswith(content) if name == 'AGENTS.md' else actual == content
    assert (root / 'AGENTS.md').read_text().count('## OpenRUA robot project') == 1
    assert ('reset' in handle.calls) == (backend == 'sim')
    base = tmp_path / 'records' if external_records else root / '.openrua/runs'
    assert len(list(base.rglob('result.json'))) == 2


def test_bench_keeps_original_prompt_and_does_not_read_the_current_project(
        tmp_path, monkeypatch, proxy_address):
    _, token, calls, checks, _, prompts = apparatus(monkeypatch, tmp_path)
    root = tmp_path / 'project'
    root.mkdir()
    (root / 'AGENTS.md').write_text('Private project context\n')
    monkeypatch.chdir(root)
    seen = []
    monkeypatch.setitem(main.OPERATORS, 'agent', lambda ctx: seen.append(ctx) or {'operator': 'fixture'})
    args = build_parser().parse_args(['--home', str(tmp_path / 'home'), 'bench', '--config', 'libero_pro',
                                     '--run-id', 'fresh', '--task-suite', 'libero_goal_task',
                                     '--operator', 'agent'])
    args.token_file, args.credentials_dir = str(token), str(tmp_path / 'credentials')
    assert main.run(args) == 0
    assert prompts == [agents.PROMPT] and checks == [{'check_template_tools': True, 'check_credentials': True}]
    assert 'prompt_file' not in seen[0]
    assert not any(m.startswith(f"{tmp_path}/home/skills:") for m in calls[0][1])
    assert 'personal_skills_enabled' not in json.loads((calls[0][0] / 'provenance.json').read_text())
    assert 'workspace' not in calls[0][2] and 'seed_workspace' not in calls[0][2]
    assert not (root / '.openrua').exists()
    assert (root / 'AGENTS.md').read_text() == 'Private project context\n'
    record = json.loads((calls[0][0] / 'result.json').read_text())
    assert 'project' not in record and record['workspace_template_sha256']


def test_launcher_receives_the_recorded_project_prompt_file(tmp_path):
    from types import SimpleNamespace
    path = tmp_path / 'prompt.txt'
    path.write_text(project.PROMPT)
    ctx = dict(sandbox='sandbox', task_language='inspect', proxy='', limits={}, prompt_file=path)
    argv = session.launcher_command(ctx, SimpleNamespace(name='fixture'), 'model', {}, 'native', tmp_path / 'transcript')
    assert argv[argv.index('--prompt-file') + 1] == str(path)


def test_project_startup_failure_returns_nonzero_and_keeps_the_record(tmp_path, monkeypatch, proxy_address):
    _, token, _, _, _, _ = apparatus(monkeypatch, tmp_path)
    root = tmp_path / 'project'
    root.mkdir()
    (root / 'program.py').write_text('print("maintained")\n')
    def failed(*args, **kwargs):
        raise RuntimeError('robot unavailable')
    monkeypatch.setattr(trial, 'bring_up', failed)
    args = build_parser().parse_args(['--home', str(tmp_path / 'home'), 'bench', '--config', 'libero_pro',
                                     '--run-id', 'failed', '--task-suite', 'libero_goal_task'])
    args.project, args.token_file = root, str(token)
    args.credentials_dir = str(tmp_path / 'credentials')
    assert main.run(args) == 1
    record = json.loads(next((root / '.openrua/runs').rglob('result.json')).read_text())
    assert record['termination'] == 'anomaly' and 'robot unavailable' in record['anomaly']
    assert (root / 'program.py').read_text() == 'print("maintained")\n'


def test_cleanup_failure_returns_nonzero_without_erasing_task_success(tmp_path, monkeypatch, proxy_address, capsys):
    handle, token, _, _, _, _ = apparatus(monkeypatch, tmp_path)
    root = tmp_path / 'project'
    root.mkdir()
    monkeypatch.setitem(main.OPERATORS, 'agent', lambda _: {'termination': 'self_finished'})

    def rpc(command, **kwargs):
        return {'ok': True, 'success': True, 'language': 'inspect'}

    def shutdown():
        raise RuntimeError('driver did not stop')

    handle.rpc, handle.shutdown = rpc, shutdown
    args = build_parser().parse_args(['--home', str(tmp_path / 'home'), 'bench', '--config', 'libero_pro',
                                     '--run-id', 'cleanup', '--task-suite', 'libero_goal_task',
                                     '--operator', 'agent'])
    args.project, args.token_file = root, str(token)
    args.credentials_dir = str(tmp_path / 'credentials')
    assert main.run(args) == 1
    rec = json.loads(next((root / '.openrua/runs').rglob('result.json')).read_text())
    assert rec['success'] is True and rec['termination'] == 'self_finished'
    assert rec['cleanup']['status'] == 'failed' and rec['anomaly'] is None
    output = capsys.readouterr().out
    assert 'driver did not stop' in output and 'before starting another trial' in output


@pytest.mark.parametrize('termination,code,reason', [
    ('launcher_failed', 2, 'exited with status 2'),
    ('launcher_failed', 1, 'Choose an available model'),
    ('launcher_failed', 0, 'produced no output'),
    ('quota_limit', 0, 'reached its account quota'),
    ('sandbox_lost', 1, 'could not confirm the containers'),
])
def test_exec_reports_agent_failure(tmp_path, monkeypatch, proxy_address, capsys, termination, code, reason):
    _, token, _, _, _, _ = apparatus(monkeypatch, tmp_path)
    root = tmp_path / 'project'
    root.mkdir()
    monkeypatch.setitem(main.OPERATORS, 'agent', lambda _: {
        'termination': termination, 'launcher_returncode': code,
        'failure_hint': 'Choose an available model' if code == 1 else None})
    args = build_parser().parse_args(['--home', str(tmp_path / 'home'), 'bench', '--config', 'libero_pro',
                                     '--run-id', 'failed', '--task-suite', 'libero_goal_task',
                                     '--operator', 'agent'])
    args.project, args.token_file = root, str(token)
    args.credentials_dir = str(tmp_path / 'credentials')
    assert main.run(args) == 1
    record = next((root / '.openrua/runs').rglob('result.json'))
    assert json.loads(record.read_text())['termination'] == termination
    output = capsys.readouterr().out
    assert reason in output and str(record.parent) in output


@pytest.mark.parametrize('key', ['image', 'sandbox_image'])
def test_missing_image_suggests_the_project_recipe(tmp_path, monkeypatch, proxy_address, capsys, key):
    import shlex

    _, token, _, _, _, _ = apparatus(monkeypatch, tmp_path)
    root = tmp_path / 'my robot'
    root.mkdir()
    home = tmp_path / 'home'
    projects.trust(root, home)
    projects.save_selection(root, dict(robot='panda', sim='robosuite', bench='', agent='codex', model=''))
    def missing(cfg, *a, **kw):
        raise RuntimeError('No such image: ' + cfg['machine']['backend'][key] + ':latest')

    def run_set(cfg, source, args, user_home, label):
        args.token_file = str(token)
        args.credentials_dir = str(tmp_path / 'credentials')
        return main.run_set(cfg, source, args, user_home, label)

    monkeypatch.setattr(trial, 'bring_up', missing)
    monkeypatch.setattr(execute, 'run_set', run_set)
    args = build_parser().parse_args(['--home', str(home), 'exec', '-C', str(root), 'inspect'])
    assert execute.run(args) == 1
    lines = capsys.readouterr().out.splitlines()
    command, = [line for line in lines if line.startswith('openrua ')]
    prefix = ['openrua', '--home', str(home), 'build', '-C', str(root)]
    if key == 'image':
        assert shlex.split(command) == [*prefix, '--sim', projects.selection(root)['sim']]
    else:
        assert shlex.split(command) == [*prefix, 'sandbox', '--distro', 'humble',
                                        '--tag', 'openrua-sandbox-humble', '--agent', 'codex']
    monkeypatch.setattr(trial.recovery, '_containers', lambda label: {})
    run, = (root / '.openrua/runs').iterdir()
    assert trial.recovery.inspect_run(home, run)['state'] == 'released'


@pytest.mark.parametrize('operator', ['none', 'script'])
def test_bench_without_agent_skips_login_and_profile(monkeypatch, tmp_path, proxy_address, operator):
    from openrua.runner import operators
    _, _, calls, checks, _, _ = apparatus(monkeypatch, tmp_path)
    monkeypatch.chdir(tmp_path)
    def unexpected(*args, **kwargs):
        pytest.fail("Script and startup checks must not access login files")
    for name in ('api_key_file', 'resolve_profile'):
        monkeypatch.setattr(agents, name, unexpected)
    monkeypatch.setattr(trial.record, 'secret_strings_from_env_file', unexpected)
    script = tmp_path / 'commands.sh'
    script.write_text('echo ready\n')
    class Shell:
        def __init__(self, sandbox):
            pass
        def run(self, command, *args, **kwargs):
            return 'ready', True
        def close(self):
            pass
    monkeypatch.setattr(operators, 'Shell', Shell)
    args = build_parser().parse_args(['--home', str(tmp_path / 'home'), 'bench', '--config', 'libero_pro',
                                     '--run-id', 'fresh', '--task-suite', 'libero_goal_task',
                                     '--agent', 'vibe', '--operator', operator, '--script', str(script)])
    args.token_file = 'unused.env'
    args.account_alias = 'unused'
    assert main.run(args) == 0
    assert args.token_file == 'unused.env'
    dest, mounts, _ = calls[0]
    assert not mounts
    assert checks == [{'check_template_tools': True, 'check_credentials': False}]
    rec = json.loads((dest / 'result.json').read_text())
    assert rec['auth_mode'] == 'none' and not rec['anomaly']
    assert 'account_alias' not in rec
    assert rec['operator_meta']['operator'] == operator
