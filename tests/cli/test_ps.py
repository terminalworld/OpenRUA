"""openrua ps: the claims under a runs root, as a table or JSON."""
import json
import subprocess
import sys

from openrua.runner import lock


def _ps(*argv):
    return subprocess.run([sys.executable, "-m", "openrua", "ps", *argv],
                          capture_output=True, text=True)


def test_ps_prints_claims_and_their_state(tmp_path):
    trial = tmp_path / "bench" / "run" / "trials" / "suite-0" / "seed3"
    trial.mkdir(parents=True)
    held = lock.acquire(trial, "rc-run-0-3-abc123")
    r = _ps("--runs-root", str(tmp_path), "--json")
    assert r.returncode == 0, r.stderr
    rows = json.loads(r.stdout)
    assert rows[0]["trial"] == "bench/run/trials/suite-0/seed3"
    assert rows[0]["live"] is True and rows[0]["stem"] == "rc-run-0-3-abc123"
    r = _ps("--runs-root", str(tmp_path))
    assert "bench/run/trials/suite-0/seed3" in r.stdout and "live" in r.stdout
    held.release()
    r = _ps("--runs-root", str(tmp_path))
    assert r.returncode == 0 and "no live attempts under" in r.stdout


def test_ps_hides_stale_claims_unless_asked(tmp_path):
    import json as _json, os
    trial = tmp_path / "bench" / "run" / "trials" / "suite-0" / "seed0"
    trial.mkdir(parents=True)
    (trial / lock.LOCK_NAME).write_text(_json.dumps(
        {"pid": 2 ** 22 + 7, "host": os.uname().nodename, "stem": "rc-gone-000000", "since": 0}))
    assert json.loads(_ps("--runs-root", str(tmp_path), "--json").stdout) == []
    rows = json.loads(_ps("--runs-root", str(tmp_path), "--json", "--all").stdout)
    assert len(rows) == 1 and rows[0]["live"] is False


def test_named_session_checks_owner_and_both_containers(tmp_path, monkeypatch, capsys):
    from openrua.cli import main
    from openrua.runner import control, live_state

    ids = ['a' * 64, 'b' * 64]
    live_state.save('mine', tmp_path, backend='sim', status='running', project=str(tmp_path),
                    sandbox=ids[0], sim_id=ids[1], private='omit', agent='example', agent_version='2.0',
                    limits={'internet': 'model-only', 'web_search': False, 'extra': 'omit'})
    connections = []
    monkeypatch.setattr(control.service, 'connect', connections.append)
    result = subprocess.CompletedProcess([], 0, 'true\ntrue\n', '')

    def inspect(command, **kwargs):
        assert command[-2:] == ids
        return result

    monkeypatch.setattr(control.subprocess, 'run', inspect)
    args = ['--home', str(tmp_path), 'ps', '--name', 'mine', '--json']
    assert main(args) == 0
    row = json.loads(capsys.readouterr().out)
    assert row['status'] == 'running' and 'private' not in row
    assert connections == [tmp_path / 'sandboxes/mine/control.json']
    assert row['limits'] == {'internet': 'model-only', 'web_search': False}
    assert main(args[:-1]) == 0
    assert (row['agent'], row['agent_version']) == ('example', '2.0')
    output = capsys.readouterr().out
    assert '--internet=model-only --no-web-search' in output
    assert 'Agent: example 2.0' in output
    result.stdout = 'true\nfalse\n'
    assert main(args) == 69
    assert 'no longer running' in capsys.readouterr().err
    live_state.stopped('mine', tmp_path)
    assert main(args) == 0
    assert json.loads(capsys.readouterr().out)['status'] == 'stopped'


def test_global_session_arguments_do_not_override_explicit_run(tmp_path):
    from openrua.cli import build_parser, main

    args = build_parser().parse_args(['-C', str(tmp_path), '--name', 'mine', 'up', 'panda'])
    assert args.name == 'mine' and args.workspace == str(tmp_path)
    assert main(['--home', str(tmp_path), '--name', 'mine', 'down', '--run', 'other']) == 2


def test_find_native_session_after_losing_the_terminal(tmp_path, monkeypatch, capsys):
    from openrua.cli import main
    from openrua.runner import live_state

    project = tmp_path / "project"
    project.mkdir()
    for name, folder, shared in (("mine", project, False), ("chat", project, True),
                                 ("other", tmp_path, False), ("old", project, False)):
        live_state.save(name, tmp_path, project=str(folder), interactive=shared, backend="sim",
                        status="stopped" if name == "old" else "running", private="hidden")
    args = ["--home", str(tmp_path), "-C", str(project), "ps", "--sessions"]
    def unexpected(*args, **kwargs):
        raise AssertionError("listing records should not contact Docker or a service")
    monkeypatch.setattr(subprocess, "run", unexpected)
    assert main(args) == 0
    text = capsys.readouterr().out
    assert f"openrua --home {tmp_path} ps --name mine" in text and "hidden" not in text
    assert main([*args, "--json"]) == 0
    assert json.loads(capsys.readouterr().out) == ["mine"]
    broken = tmp_path / "sandboxes" / "broken"
    broken.mkdir()
    (broken / "control.json").write_text("{}")
    assert main([*args, "--json"]) == 1
    captured = capsys.readouterr()
    assert json.loads(captured.out) == ["mine"]
    assert "broken" in captured.err
    (broken / "control.json").unlink()
    live_state.stopped("mine", tmp_path)
    assert main([*args, "--json"]) == 0
    assert json.loads(capsys.readouterr().out) == []
