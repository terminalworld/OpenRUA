"""Exercise the host script directly and from a project skill without credentials."""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from openrua import skills


SOURCE = Path(__file__).resolve().parents[2] / "examples/isolated-trials"


@pytest.fixture
def run(tmp_path):
    executable = tmp_path / 'openrua'
    executable.write_text("""#!/usr/bin/env python3
import json, sys
from pathlib import Path
args = sys.argv[1:]
assert args[:2] == ['exec', 'panda']
workspace = Path(args[args.index('-C') + 1])
assert workspace.is_dir() and not list(workspace.iterdir())
(workspace / 'first.py').write_text('first')
records = Path(args[args.index('--runs-root') + 1])
assert not records.is_relative_to(workspace)
task = args[2]
if task == 'no record':
    sys.exit(0)
result = records / 'panda/trial/trials/task-0/seed0/result.json'
result.parent.mkdir(parents=True)
result.write_text(json.dumps(dict(termination='stopped' if task == 'interrupt' else 'self_finished',
                                  scene_task_language='Lift', success=False, cleanup=dict(status='failed' if task == 'cleanup' else 'completed'))))
sys.exit(130 if task == 'interrupt' else 0)
""")
    executable.chmod(0o755)
    installed = skills.install(SOURCE, tmp_path / '.agents/skills')
    def invoke(folder, task, source=installed, *flags):
        return subprocess.run([sys.executable, str(source / 'scripts/trial.py'), str(folder),
                               'panda', task, '--sim', 'robosuite', '--agent', 'codex', *flags],
                              text=True, capture_output=True,
                              env=dict(os.environ, PATH=str(tmp_path) + os.pathsep + os.environ['PATH']))
    return invoke


def test_direct_then_installed_skill_keep_both_trials(tmp_path, run):
    first = tmp_path / 'one'
    second = tmp_path / 'two'
    task = 'Check "this" $(exit 1)'
    result = run(first, task, SOURCE, "--no-personal-skills")
    assert result.returncode == 0 and "scene success False" in result.stdout
    args = json.loads((first / 'command.json').read_text())
    assert task in args and '--trust-workspace' not in args
    assert "--no-personal-skills" in args
    assert run(second, 'interrupt').returncode == 130
    assert "--no-personal-skills" not in json.loads((second / 'command.json').read_text())
    assert run(first, 'retry').returncode == 2
    assert (first / 'project/first.py').read_text() == 'first'
    assert (second / 'project/first.py').is_file()
    assert task in json.loads((first / 'command.json').read_text())


@pytest.mark.parametrize('task', ['no record', 'cleanup'])
def test_clean_process_exit_alone_cannot_confirm_completion(tmp_path, run, task):
    assert run(tmp_path / task, task).returncode == 1
