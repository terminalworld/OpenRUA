"""Native terminal entry points retain the plugin selected at robot startup."""

from types import SimpleNamespace
import signal

import pytest

from openrua.cli import build_parser
from openrua.cli.commands import agent
from openrua.runner import live_state


@pytest.fixture(autouse=True)
def local_startup(monkeypatch):
    from openrua.terminal.application import Application

    monkeypatch.setattr(Application, "perform", lambda self, title, operation: operation())
    monkeypatch.setattr(Application, "screen", lambda self, spec: agent.init.launcher.run_screen(spec))
    monkeypatch.setattr(agent.updates, "offers", lambda *a: [])
    monkeypatch.setattr(agent.updates, "required_update", lambda *a: None)


@pytest.fixture
def verified(monkeypatch):
    monkeypatch.setattr(agent, "inspect_session", live_state.load)


def plugin(tmp_path, filename="custom", version="1.0"):
    manifest = tmp_path / f"{filename}.yaml"
    manifest.write_text(f"name: {filename}-display\ndefault_model: model\nversion: '{version}'\nentry_point: ./terminal.py\n")
    (tmp_path / "terminal.py").write_text(
        "from openrua.agents import Agent\n"
        "class Terminal(Agent):\n"
        "    def interactive_argv(self, sandbox, model, proxy, options=None, prompt=None, **_):\n"
        "        return [self.name, self.version, sandbox, model, prompt or '', (options or {}).get('effort', '')]\n"
        "HOOKS = Terminal\n")
    return manifest


def save(tmp_path, manifest):
    live_state.save("robot", tmp_path, agent="custom-display", agent_spec=str(manifest),
                    agent_version="2.0", sandbox="sandbox", model="selected-model",
                    proxy="http://proxy", options={"effort": "high"})


@pytest.mark.usefixtures("verified")
def test_agent_reopens_the_recorded_manifest_and_version(tmp_path, monkeypatch):
    save(tmp_path, plugin(tmp_path))
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot", "Inspect"])
    assert agent.run(args) == 0
    assert launched == [["custom-display", "2.0", "sandbox", "selected-model", "Inspect", "high"]]


@pytest.mark.usefixtures("verified")
@pytest.mark.parametrize("pin", ["", "@2.0"])
def test_repeating_the_agent_keeps_the_running_version(tmp_path, monkeypatch, pin):
    manifest = plugin(tmp_path)
    save(tmp_path, str(manifest) + "@1.0")
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", str(manifest) + pin, "--name", "robot"])
    assert agent.run(args) == 0
    assert launched[0][:2] == ["custom-display", "2.0"]


@pytest.mark.usefixtures("verified")
@pytest.mark.parametrize("spec, version", [("codex@1.0", "2.0"), ("codex@1.0", None), ("claude-code@2.0", "2.0")])
def test_join_cannot_silently_ignore_an_unverified_version(tmp_path, monkeypatch, spec, version):
    from openrua.errors import UsageError

    live_state.save("robot", tmp_path, agent="codex", agent_version=version)
    monkeypatch.setattr(agent.os, "execvp", lambda *a: pytest.fail("unexpected launch"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", spec, "--name", "robot"])
    with pytest.raises(UsageError, match="uses codex") as error:
        agent.run(args)
    assert spec in str(error.value)


@pytest.mark.usefixtures("verified")
def test_plugin_no_longer_supports_the_sessions_version(tmp_path, monkeypatch):
    from openrua.errors import UsageError

    live_state.save("robot", tmp_path, agent="kimi", agent_version="1.0")
    monkeypatch.setattr(agent.os, "execvp", lambda *a: pytest.fail("unexpected launch"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot"])
    with pytest.raises(UsageError, match="session robot.*Kimi Code"):
        agent.run(args)


@pytest.mark.usefixtures("verified")
def test_explicit_agent_override_does_not_inherit_another_plugins_version(tmp_path, monkeypatch):
    save(tmp_path, plugin(tmp_path))
    alternative = plugin(tmp_path, "alternative", "3.0")
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot", "--agent", str(alternative), "--model", "another-model"])
    agent.run(args)
    assert launched[0] == ["alternative-display", "3.0", "sandbox", "another-model", "", ""]
    args.model = None
    agent.run(args)
    assert launched[1][3] == "model"


@pytest.mark.usefixtures("verified")
def test_legacy_state_without_plugin_spec_still_opens(tmp_path, monkeypatch):
    live_state.save("robot", tmp_path, agent="codex", sandbox="sandbox", model="model", proxy="http://proxy")
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    agent.run(build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot"]))
    assert launched[0][0] == "docker" and "codex" in launched[0]


@pytest.mark.usefixtures("verified")
def test_agent_passes_the_sessions_limits(tmp_path, monkeypatch):
    manifest = plugin(tmp_path)
    (tmp_path / "terminal.py").write_text(
        "from openrua.agents import Agent\n"
        "class Terminal(Agent):\n"
        "    def interactive_argv(self, sandbox, model, proxy, options=None, prompt=None, limits=None, **_):\n"
        "        return [str(limits)]\n"
        "HOOKS = Terminal\n")
    live_state.save("robot", tmp_path, agent="custom-display", agent_spec=str(manifest),
                    agent_version="2.0", sandbox="sandbox", model="m", proxy="",
                    options={}, limits={"internet": "open", "web_search": False})
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot"])
    agent.run(args)
    assert launched == [[str({"internet": "open", "web_search": False})]]


@pytest.mark.parametrize("name", ["gemini", "gemini@0.74.1"])
def test_retired_agent_is_never_sent_as_an_opening_message(name):
    with pytest.raises(agent.UsageError, match="no longer includes") as error:
        agent._split([name])
    assert "openrua agents" in error.value.hint
    assert agent._split(["gemini is a model"]) == (None, "gemini is a model")


def test_the_first_word_names_an_agent_when_it_is_one(tmp_path):
    manifest = plugin(tmp_path)
    assert agent._split([]) == (None, None)
    assert agent._split(['codex@1.0.0']) == ('codex@1.0.0', None)
    assert agent._split(['codex@abc is a handle']) == (None, 'codex@abc is a handle')
    assert agent._split([f'{manifest}@1.0']) == (f'{manifest}@1.0', None)
    assert agent._split(["claude-code"]) == ("claude-code", None)
    assert agent._split(["claude-code", "open the drawer"]) == ("claude-code", "open the drawer")
    assert agent._split([str(manifest), "hi"]) == (str(manifest), "hi")
    assert agent._split(["open the drawer"]) == (None, "open the drawer")
    with pytest.raises(Exception, match="one opening message"):
        agent._split(["open", "the", "drawer"])


@pytest.mark.usefixtures("verified")
def test_without_a_name_the_newest_robot_up_is_opened(tmp_path, monkeypatch):
    import os
    import time
    manifest = plugin(tmp_path)
    for name, age in (("older", 100), ("newer", 0)):
        live_state.save(name, tmp_path, agent="custom-display", agent_spec=str(manifest),
                        agent_version="2.0", sandbox=f"{name}-sandbox", model="m", proxy="", project=os.getcwd())
        control = tmp_path / "sandboxes" / name / "control.json"
        control.write_text("{}")
        os.utime(live_state.path(name, tmp_path), (time.time() - age, time.time() - age))
    live_state.save("stopped", tmp_path, status="stopped", agent="x", sandbox="stopped-sandbox",
                    model="m", proxy="")
    assert agent.native_sessions(tmp_path) == ["newer", "older"]
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    agent.run(build_parser().parse_args(["--home", str(tmp_path), "agent", "hello"]))
    assert launched[0][2] == "newer-sandbox" and launched[0][4] == "hello"


@pytest.mark.parametrize("code, expected", [(0, 0), (17, 17), (-2, 130)])
@pytest.mark.usefixtures("verified")
def test_with_none_up_it_starts_one_and_asks_to_turn_it_off(tmp_path, monkeypatch, code, expected):
    manifest = plugin(tmp_path)
    started, ended, called = [], [], []

    def start_robot(args, name, prompt):
        assert prompt == "go"
        started.append(name)
        live_state.save("fresh", tmp_path, agent="custom-display", agent_spec=str(manifest),
                        agent_version="2.0", sandbox="fresh-sandbox", model="m", proxy="",
                        backend="real")
        return "fresh", SimpleNamespace(wait=lambda timeout: 0, poll=lambda: None, send_signal=ended.append)
    monkeypatch.setattr(agent, "native_sessions", lambda home, project=None: [])
    monkeypatch.setattr(agent, "_start_robot", start_robot)
    monkeypatch.setattr(agent.sys, "stdin", SimpleNamespace(isatty=lambda: True))
    monkeypatch.setattr(agent.sys, "stdout", SimpleNamespace(isatty=lambda: True, write=lambda s: None, flush=lambda: None))
    monkeypatch.setattr(agent.subprocess, "call", lambda argv: called.append(argv) or code)
    monkeypatch.setattr("builtins.input", lambda prompt: "")
    monkeypatch.setattr(agent.os, "execvp", lambda *a: pytest.fail("a robot it started is not exec'd into"))
    assert agent.run(build_parser().parse_args(["--home", str(tmp_path), "agent", str(manifest), "go"])) == expected
    assert started == [str(manifest)] and called[0][2] == "fresh-sandbox" and called[0][4] == "go"
    assert ended == [signal.SIGINT]


def test_no_answer_to_the_turn_off_question_leaves_the_robot_running(tmp_path, monkeypatch, capsys):
    def interrupted(prompt):
        raise KeyboardInterrupt
    monkeypatch.setattr("builtins.input", interrupted)
    args = build_parser().parse_args(["--home", str(tmp_path), "agent"])
    agent._turn_off(args, "fresh", SimpleNamespace(poll=lambda: None))
    assert "openrua down --name fresh" in capsys.readouterr().out


@pytest.mark.usefixtures("verified")
def test_native_only_plugin_passes_validation_and_opens_without_chat(tmp_path, monkeypatch):
    from openrua.testing import check_manifest

    manifest = plugin(tmp_path)
    (tmp_path / "terminal.py").write_text(
        "from openrua.agents import Agent\n"
        "class Terminal(Agent):\n"
        "    def interactive_argv(self, sandbox, model, proxy, **kwargs):\n"
        "        return [*self.exec_argv(sandbox, interactive=True), 'my-cli']\n"
        "HOOKS = Terminal\n")
    assert check_manifest(manifest).capabilities == {"interactive_argv"}
    save(tmp_path, manifest)
    launched = []
    monkeypatch.setattr(agent.os, "execvp", lambda binary, argv: launched.append(argv))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot"])
    assert agent.run(args) == 0
    assert launched == [["docker", "exec", "-it", "-u", "robot", "-w", "/workspace", "sandbox", "my-cli"]]


@pytest.mark.parametrize("command", [
    ["exec", "--robot", "panda", "--sim", "robosuite", "--trust-workspace", "Observe"],
    ["bench", "--config", "libero_pro", "--task-suite", "libero_spatial",
     "--operator", "agent", "--run-id", "check"],
    ["--trust-workspace", "skills", "review"],
])
def test_terminal_only_plugin_cannot_start_batch_work(tmp_path, monkeypatch, command):
    from openrua.cli import updates
    from openrua.errors import UsageError
    from openrua.runner import main

    root = tmp_path / "project"
    root.mkdir()
    monkeypatch.chdir(root)
    monkeypatch.setattr(updates, "notice", lambda *a: None)
    monkeypatch.setattr(main, "run_trial", lambda *a, **kw: pytest.fail("no trial should start"))
    args = build_parser().parse_args(["--home", str(tmp_path / "home"), *command, "--agent", str(plugin(tmp_path))])
    with pytest.raises(UsageError, match="cannot run unattended tasks"):
        args.fn(args)
    assert not (root / ".openrua/runs").exists()
    assert not (root / "runs").exists()


@pytest.mark.parametrize("name", ["kimi", "zcode"])
def test_unsupported_opening_message_rejected_before_setup(tmp_path, monkeypatch, name):
    from openrua.errors import UsageError

    monkeypatch.setattr(agent.docker_setup, "ensure", lambda **kw: pytest.fail("no Docker setup"))
    args = build_parser().parse_args(["--home", str(tmp_path / "home"), "agent", "--trust-workspace",
                                      "--workspace", str(tmp_path), "--robot", "panda", "--sim", "robosuite"])
    with pytest.raises(UsageError, match="start without a prompt"):
        agent._start_robot(args, name, "observe")


@pytest.mark.parametrize("attached", [False, True])
@pytest.mark.usefixtures("verified")
def test_failure_to_spawn_releases_only_a_new_session(tmp_path, monkeypatch, attached):
    from openrua.errors import UnavailableError

    manifest = plugin(tmp_path)
    if attached:
        save(tmp_path, manifest)
    def start_robot(*args):
        save(tmp_path, manifest)
        return "robot", SimpleNamespace(wait=lambda timeout: 0, send_signal=stopped.append)
    def fail(*args):
        raise FileNotFoundError("missing executable")
    stopped = []
    monkeypatch.setattr(agent, "_start_robot", start_robot)
    monkeypatch.setattr(agent.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(agent.sys.stdout, "isatty", lambda: True)
    monkeypatch.setattr(agent.subprocess, "call", fail)
    monkeypatch.setattr(agent.os, "execvp", fail)
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "robot"])
    with pytest.raises(UnavailableError, match="missing executable"):
        agent.run(args)
    assert stopped == ([] if attached else [signal.SIGINT])


def test_competing_owner_cannot_be_mistaken_for_our_child(tmp_path, monkeypatch):
    from openrua.errors import UnavailableError

    manifest = plugin(tmp_path)
    project = tmp_path / "project"
    project.mkdir()
    stopped = []
    def launch(*args, **kwargs):
        live_state.save("racing", tmp_path, agent="other", owner_pid=222)
        directory = tmp_path / "sandboxes" / "racing"
        (directory / "control.json").write_text("{}")
        return SimpleNamespace(pid=111, poll=lambda: None, send_signal=stopped.append)
    monkeypatch.setattr(agent.docker_setup, "ensure", lambda **kw: None)
    monkeypatch.setattr(agent.preparation, "prepare_resolved", lambda *a: None)
    monkeypatch.setattr(agent.subprocess, "Popen", launch)
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--trust-workspace",
                                      "--workspace", str(project), "--robot", "panda", "--sim", "robosuite",
                                      "--name", "racing"])
    with pytest.raises(UnavailableError, match="who started"):
        agent._start_robot(args, str(manifest), None)
    assert stopped == [signal.SIGINT]
    assert live_state.load("racing", tmp_path)["owner_pid"] == 222


@pytest.mark.parametrize("command", [["connect"], ["serve", "panda", "--sim", "robosuite"]])
def test_native_only_plugin_refuses_shared_chat_before_setup(tmp_path, monkeypatch, command):
    from openrua.errors import UsageError
    from openrua.runner import live

    monkeypatch.setattr(agent.docker_setup, "ensure", lambda **kw: pytest.fail("no Docker setup"))
    monkeypatch.setattr(live, "ensure_networks", lambda *args: pytest.fail("no robot network"))
    args = build_parser().parse_args(["--home", str(tmp_path / "home"), *command, "--agent", str(plugin(tmp_path)),
                                      "--workspace", str(tmp_path), "--trust-workspace"])
    with pytest.raises(UsageError, match="does not support shared chat") as exc:
        args.fn(args)
    assert "openrua agent" in exc.value.hint
    assert not (tmp_path / "CONNECT.md").exists()


def test_agent_modes_are_readable_and_plugins_can_still_inspect_hooks(capsys):
    import json

    for flags in ([], ["--json"]):
        args = build_parser().parse_args(["agents", *flags])
        args.fn(args)
        output = capsys.readouterr().out
        if flags:
            modes = {entry["name"]: set(entry["capabilities"]) for entry in json.loads(output)}
            assert {"interactive_argv", "conversation", "launch_argv"} <= modes["claude-code"]
            assert "interactive_argv" in modes["agy"] and "launch_argv" not in modes["agy"]
        else:
            assert "Native terminal, Batch tasks, Shared chat" in output
            assert "Native resume" in output
            assert "launch_argv" not in output


@pytest.mark.parametrize('spec, picker', [('codex', 'resume'), ('claude-code', '--resume')])
def test_resume_uses_living_native_session_and_opens_picker(tmp_path, monkeypatch, spec, picker):
    from openrua import agents

    facts = dict(agent=spec, sandbox='running-box', model='saved', proxy='http://proxy',
                 limits={'web_search': False, 'account_connectors': False},
                 agent_version='2.2.2', project=str(tmp_path))
    live_state.save('desk', tmp_path, **facts)
    checked, launched = [], []
    monkeypatch.setattr(agent, 'inspect_session', lambda name, home: checked.append(name) or facts)
    monkeypatch.setattr(agent.os, 'execvp', lambda binary, argv: launched.append(argv))
    monkeypatch.setattr(agent, 'native_sessions', lambda home, project: ['desk'])
    monkeypatch.setattr(agent, '_start_robot', lambda *a: pytest.fail('no startup'))
    parser = build_parser()
    for words in (['--resume'], [spec, '--name', 'desk', '--resume']):
        args = parser.parse_args(['--home', str(tmp_path), 'agent', *words])
        assert agent.run(args) == 0
    base = agents.get(spec).interactive_argv('running-box', 'saved', 'http://proxy', limits=facts['limits'])
    assert checked == ['desk', 'desk']
    assert launched == [[*base, picker]] * 2


@pytest.mark.parametrize('names, reason', [([], 'No running'), (['one', 'two'], 'one, two')])
def test_resume_never_guesses_or_starts_a_robot(tmp_path, monkeypatch, names, reason):
    from openrua.errors import UsageError

    monkeypatch.setattr(agent, 'native_sessions', lambda home, project: names)
    monkeypatch.setattr(agent, '_start_robot', lambda *a: pytest.fail('no startup'))
    args = build_parser().parse_args(['--home', str(tmp_path), 'agent', '--resume'])
    with pytest.raises(UsageError, match=reason):
        agent.run(args)


@pytest.mark.parametrize('words, reason', [
    (['Write a program'], 'before sending'),
    (['--robot', 'panda'], 'running robot'),
    (['claude-code'], 'uses codex'),
    (['codex@1.0'], 'uses codex'),
    (['--workspace', 'other'], 'another project'),
])
def test_resume_rejects_ambiguous_changes(tmp_path, monkeypatch, words, reason):
    from openrua.errors import UsageError

    facts = dict(agent='codex', agent_version='2.0', project=str(tmp_path))
    live_state.save('desk', tmp_path, **facts)
    monkeypatch.setattr(agent, 'inspect_session', lambda *a: facts)
    args = build_parser().parse_args(['--home', str(tmp_path), 'agent', '--name', 'desk', '--resume', *words])
    with pytest.raises(UsageError, match=reason):
        agent.run(args)


def test_resume_never_opens_a_new_chat_instead(tmp_path, monkeypatch):
    from openrua.errors import UsageError

    save(tmp_path, plugin(tmp_path))
    args = build_parser().parse_args(['--home', str(tmp_path), 'agent', '--name', 'robot', '--resume'])
    monkeypatch.setattr(agent, 'inspect_session', lambda *a: live_state.load('robot', tmp_path, require_running=False))
    with pytest.raises(UsageError, match='picker'):
        agent.run(args)
    live_state.stopped('robot', tmp_path)
    with pytest.raises(UsageError, match='stopped'):
        agent.run(args)


def test_native_picker_keeps_session_options_before_the_subcommand(tmp_path):
    parser = build_parser()
    flags = ["--name", "desk", "--agent", "codex", "--model", "m", "--workspace", str(tmp_path),
             "--robot", "panda", "--sim", "robosuite", "--trust-workspace", "--ros-domain", "7"]
    assert parser.parse_args([*flags, "agent", "--resume"]) == parser.parse_args(["agent", "--resume", *flags])


def test_conflicting_agent_selection_is_rejected():
    from openrua.errors import UsageError
    with pytest.raises(UsageError, match="Choose one agent"):
        agent.run(build_parser().parse_args(["agent", "codex", "--agent", "kimi", "--resume"]))


def test_failed_docker_check_does_not_trigger_a_second_start(tmp_path, monkeypatch):
    from openrua.errors import UnavailableError
    monkeypatch.setattr("openrua.runner.service.connect", lambda p: None)
    live_state.save("desk", tmp_path, agent="codex", sandbox="a" * 64, project=str(tmp_path))
    (tmp_path / "sandboxes/desk/control.json").touch()
    monkeypatch.setattr(agent.subprocess, "run", lambda *a, **kw: SimpleNamespace(
        returncode=1, stderr="Cannot connect to daemon", stdout=""))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--workspace", str(tmp_path)])
    with pytest.raises(UnavailableError, match="Cannot connect"):
        agent.run(args)


@pytest.mark.parametrize("named", [True, False])
@pytest.mark.parametrize("failure", ["owner", "simulator", "sandbox", None])
def test_open_checks_one_owner_and_both_containers(tmp_path, monkeypatch, named, failure):
    from openrua.errors import UnavailableError

    ids = ["a" * 64, "b" * 64]
    live_state.save("desk", tmp_path, agent="codex", project=str(tmp_path), interactive=False,
                    sandbox=ids[0], sim_id=ids[1], model="m", proxy="", backend="sim")
    checks, launches = [], []

    def connect(path):
        checks.append(path)
        if failure == "owner":
            raise FileNotFoundError("missing owner")

    def inspect(argv, **kwargs):
        assert argv[-2:] == ids and kwargs["timeout"] == 10
        checks.append(argv)
        output = ["false" if failure == role else "true" for role in ("sandbox", "simulator")]
        return SimpleNamespace(returncode=0, stdout="\n".join(output))

    monkeypatch.setattr("openrua.runner.service.connect", connect)
    monkeypatch.setattr(agent.subprocess, "run", inspect)
    monkeypatch.setattr(agent.os, "execvp", lambda *args: launches.append(args))
    monkeypatch.setattr(agent, "_start_robot", lambda *args: pytest.fail("no second robot"))
    flags = ["--name", "desk"] if named else []
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--workspace", str(tmp_path), *flags])
    if failure:
        with pytest.raises(UnavailableError, match=failure):
            agent.run(args)
    else:
        assert agent.run(args) == 0
    assert len(launches) == int(failure is None)
    assert len(checks) == (1 if failure == "owner" else 2)


@pytest.mark.parametrize("record", [None, "invalid: [", "[]", "", "status: running"])
@pytest.mark.parametrize("named", [True, False])
def test_unreadable_active_record_prevents_start(tmp_path, monkeypatch, record, named):
    from openrua.errors import UnavailableError

    directory = tmp_path / "sandboxes/desk"
    directory.mkdir(parents=True)
    (directory / "control.json").touch()
    if record is not None:
        (directory / "state.yaml").write_text(record)
    monkeypatch.setattr(agent, "_start_robot", lambda *args: pytest.fail("no second robot"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", *(["--name", "desk"] if named else [])])
    with pytest.raises(UnavailableError, match="desk"):
        agent.run(args)


def test_workspace_selection_expands_home_and_skips_shared_records(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    for name, flags in [("desk", {"interactive": False}), ("shared", {"interactive": True}),
                        ("setup", {"backend": "connect"}), ("old", {"status": "stopped"})]:
        live_state.save(name, tmp_path, project=str(tmp_path / "project"), **flags)
    assert agent.native_sessions(tmp_path, "~/project") == ["desk"]


def test_automatic_start_rechecks_selected_project_and_excludes_concurrent_start(tmp_path, monkeypatch):
    from openrua.errors import UnavailableError

    project = tmp_path / "project"
    project.mkdir()
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--trust-workspace",
                                      "--workspace", str(project)])
    calls = []

    def launch(args, selected, name, values, cfg, limits, pass_fds):
        import subprocess
        import sys

        assert not calls
        calls.append(name)
        owner = subprocess.Popen([sys.executable, "-c", "input()"],
                                 stdin=subprocess.PIPE, pass_fds=pass_fds)
        return name, owner

    monkeypatch.setattr(agent, "_prepare", lambda *a: ({}, {}, {}))
    monkeypatch.setattr(agent, "_spawn", launch)
    name, owner = agent._start_robot(args, "codex", None)
    try:
        # Even if the caller drops its handle, the detached owner is still starting.
        with pytest.raises(UnavailableError, match="Another terminal"):
            agent._start_robot(args, "codex", None)
        live_state.save(name, tmp_path, project=str(project), interactive=False)
    finally:
        owner.communicate(b"done\n", timeout=5)
    with pytest.raises(UnavailableError, match="already has a session"):
        agent._start_robot(args, "codex", None)
    assert calls == [name]


@pytest.mark.parametrize("before", [False, True])
def test_new_native_session_carries_access_and_scene_options_to_its_owner(tmp_path, monkeypatch, before):
    manifest = plugin(tmp_path)
    project = tmp_path / "project"
    project.mkdir()
    prepared = []
    commands = []
    suites = []
    monkeypatch.setattr(agent.config, "apply_suite_overrides", lambda cfg, suite: suites.append(suite))
    monkeypatch.setattr(agent.docker_setup, "ensure", lambda **kw: None)
    monkeypatch.setattr(agent.preparation, "prepare_resolved", lambda *args: prepared.append(args[-1]))

    def start(argv, **kwargs):
        commands.append(argv)
        live_state.save("desk", tmp_path, agent="custom", owner_pid=111)
        (tmp_path / "sandboxes" / "desk" / "control.json").write_text("{}")
        return SimpleNamespace(pid=111, poll=lambda: None)

    monkeypatch.setattr(agent.subprocess, "Popen", start)
    flags = ["--internet", "model-only", "--no-account-connectors", "--no-web-search",
             "--task-suite", "suite", "--task-id", "0", "--init-state", "3"]
    args = build_parser().parse_args(["--home", str(tmp_path), *(flags if before else []),
                                      "agent", "--name", "desk", "--trust-workspace",
                                      "--workspace", str(project), "--robot", "panda",
                                      "--sim", "robosuite", *([] if before else flags)])
    agent._start_robot(args, str(manifest), None)
    command, = commands
    owner = build_parser().parse_args(command[3:])
    request = agent.up_command.robot_request(owner)
    assert owner.verb == "up"
    assert request.limits == {"internet": "model-only", "account_connectors": False, "web_search": False}
    assert prepared == [request.limits]
    assert suites == [request.task_suite]
    assert (request.task_suite, request.task_id, request.init_state) == ("suite", 0, 3)


@pytest.mark.parametrize("flags", [["--internet", "model-only"], ["--no-web-search"],
                                   ["--no-account-connectors"], ["--task-id", "0"],
                                   ["--ros-domain", "0"]])
def test_cannot_silently_ignore_startup_options_on_attach(tmp_path, monkeypatch, flags):
    from openrua.errors import UsageError

    monkeypatch.setattr(agent, "native_sessions", lambda *args: ["desk"])
    monkeypatch.setattr(agent, "_open_terminal", lambda *args: pytest.fail("unexpected attach"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", *flags])
    with pytest.raises(UsageError, match="require a new session"):
        agent.run(args)


@pytest.mark.parametrize("command", [
    ["agent"], ["up"], ["connect"], ["exec", "Inspect"],
    ["bench", "--config", "libero_pro", "--run-id", "run", "--task-suite", "suite"],
])
def test_shared_permission_mode_is_rejected_outside_shared_chat(command, capsys):
    from openrua.cli import main

    assert main(["--permissions", "auto", *command]) == 2
    assert "shared chat setting" in capsys.readouterr().err


def test_serve_preserves_explicit_shared_permission_mode():
    args = build_parser().parse_args(["--permissions", "untrusted", "serve"])
    assert agent.up_command.robot_request(args).permissions == "untrusted"


@pytest.mark.parametrize("name", ["kimi", "zcode"])
@pytest.mark.parametrize("key", ["web_search", "account_connectors"])
def test_native_terminal_refuses_unsupported_access_controls(name, key):
    from openrua import agents
    from openrua.errors import UsageError

    adapter = agents.get(name)
    with pytest.raises(UsageError, match="cannot disable"):
        agent._terminal_command(adapter, "box", adapter.default_model, "", {}, {key: False}, None)


@pytest.fixture
def first_launch(tmp_path, monkeypatch):
    project = tmp_path / "project"
    project.mkdir()
    home = tmp_path / "personal"
    home.mkdir()
    monkeypatch.setattr(agent.docker_setup, "ensure", lambda **kw: pytest.fail("unexpected startup"))
    return project, build_parser().parse_args(["--home", str(home), "agent", "--trust-workspace",
                                               "--workspace", str(project)])


def test_directory_replaced_during_setup_cannot_launch(first_launch, monkeypatch):
    root, args = first_launch

    def prepare(*args):
        root.rename(root.with_name("original"))
        root.mkdir()
        return {}, {}, {}

    monkeypatch.setattr(agent, "_prepare", prepare)
    monkeypatch.setattr(agent, "_spawn", lambda *a: pytest.fail("started a detached owner"))
    with pytest.raises(agent.UsageError, match="changed during setup"):
        agent._start_robot(args, None, None)


def test_closing_setup_must_succeed_before_launching_an_owner(first_launch, monkeypatch):
    from openrua.terminal.application import Application

    root, args = first_launch
    monkeypatch.setattr(agent, "_prepare", lambda *a: ({}, {}, {}))
    monkeypatch.setattr(agent, "_spawn", lambda *a: pytest.fail("started a detached owner"))

    def interrupt(*args):
        raise KeyboardInterrupt

    monkeypatch.setattr(Application, "__exit__", interrupt)
    with pytest.raises(KeyboardInterrupt):
        agent._start_robot(args, None, None)
    with agent.project_start(args.home, root):
        assert not agent.native_sessions(args.home, root)


def test_incomplete_saved_simulation_opens_repair_without_starting(first_launch, monkeypatch):
    root, args = first_launch
    settings = agent.projects.settings_path(root)
    settings.parent.mkdir(exist_ok=True)
    settings.write_text('{"robot":"panda"}')
    seen = []
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: seen.append(spec) or {"action": "quit"})
    from openrua.errors import ConfigError
    with pytest.raises(ConfigError, match="name the simulator"):
        agent._start_robot(args, None, None)
    assert [spec["mode"] for spec in seen] == ["repair"]
    assert settings.read_text() == '{"robot":"panda"}'


def test_native_setup_checks_local_minimum_and_allows_exit(first_launch, monkeypatch):
    root, args = first_launch
    calls = []
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: dict(
        action="start", environment="simulation", values=dict(robot="panda", sim="robosuite", agent="claude-code")))
    monkeypatch.setattr(agent.docker_setup, "ensure", lambda **kw: calls.append("docker"))
    monkeypatch.setattr(agent.updates, "offers", lambda *a: pytest.fail("unexpected online check"))
    monkeypatch.setattr(agent.updates, "required_update", lambda cfg, image, home: (cfg["name"], image))
    monkeypatch.setattr(agent.updates, "present", lambda offer, *a: calls.append(offer) or False)
    monkeypatch.setattr(agent.preparation, "prepare_resolved", lambda *a: pytest.fail("ignored exit"))
    assert agent._start_robot(args, None, None) is None
    assert calls == ["docker", ("claude-code", "openrua-sandbox-humble")]


def test_native_setup_cancel_keeps_project_empty(first_launch, monkeypatch):
    root, args = first_launch
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: {"action": "quit"})
    assert agent._start_robot(args, "codex", None) is None
    assert not list(root.iterdir())


def test_native_first_start_uses_only_the_terminal_plugin(first_launch, monkeypatch):
    root, args = first_launch
    manifest = plugin(root)
    prompts = []
    def choose(spec):
        prompts.append(spec["native_agent"])
        return {"action": "start", "environment": "simulation", "values": {"robot": "panda", "sim": "robosuite"}}
    class ReachedPreparation(Exception):
        pass
    def prepare(**kw):
        raise ReachedPreparation
    monkeypatch.setattr(agent.init.launcher, "run_screen", choose)
    monkeypatch.setattr(agent.docker_setup, "ensure", prepare)
    for _ in range(2):
        with pytest.raises(ReachedPreparation):
            agent._start_robot(args, str(manifest), None)
    assert prompts == ["custom-display"]
    saved = agent.projects.selection(root)
    assert not saved["agent"]
    assert saved["sim"].startswith(str(root))
    assert (root / "tools/perception/check_cameras.py").is_file()


def test_native_simulation_choice_rejects_a_real_benchmark_before_saving(first_launch, monkeypatch):
    from openrua.errors import UsageError

    root, args = first_launch
    (root / "robot.yaml").write_text(
        "type: panda\nmachine:\n  backend: {kind: real, discovery: {network: host}}\n"
        "  cameras: {list: []}\n  gripper: {holds_partway: true, effort_honoured: true}\n")
    (root / "custom.yaml").write_text(
        "entry_point: capbench\ntask: {benchmark: custom, suites: [example]}\nrobot: ./robot.yaml\n")
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: {
        "action": "start", "environment": "simulation", "values": {"bench": "./custom.yaml"}})
    with pytest.raises(UsageError, match="does not match"):
        agent._start_robot(args, "codex", None)
    assert not agent.projects.settings_path(root).exists()


def test_native_setup_does_not_save_when_terminal_cannot_start(first_launch, monkeypatch):
    from openrua.errors import UsageError

    root, args = first_launch
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: {
        "action": "start", "environment": "simulation", "values": {"robot": "panda", "sim": "robosuite"}})
    args.history = ".."
    with pytest.raises(UsageError, match="history name"):
        agent._start_robot(args, "codex", None)
    assert not agent.projects.settings_path(root).exists()


def test_native_review_does_not_allow_a_suite_to_switch_agents(first_launch, monkeypatch):
    from openrua.errors import UsageError

    root, args = first_launch
    (root / "custom.yaml").write_text(
        "entry_point: capbench\ntask: {benchmark: custom, suites: [first]}\n"
        "robot: panda\nsimulator: robosuite\n"
        "suite_overrides: {first: {agent: {name: claude-code}}}\n")
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: {
        "action": "start", "environment": "simulation", "values": {"bench": "./custom.yaml"}})
    with pytest.raises(UsageError, match="changes the requested agent"):
        agent._start_robot(args, "codex", None)
    assert not agent.projects.settings_path(root).exists()


def test_native_simulation_cannot_save_a_real_default_suite(first_launch, monkeypatch):
    from openrua.errors import UsageError

    root, args = first_launch
    args.task_suite = "other"
    (root / "custom.yaml").write_text(
        "entry_point: capbench\ntask: {benchmark: custom, suites: [first, other]}\n"
        "robot: panda\nsimulator: robosuite\nsuite_overrides:\n  first:\n    machine:\n"
        "      backend: {kind: real, discovery: {network: host}, simulator: null, image: null, gpus: null}\n")
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: {
        "action": "start", "environment": "simulation", "values": {"bench": "./custom.yaml"}})
    with pytest.raises(UsageError, match="does not match"):
        agent._start_robot(args, "codex", None)
    assert not agent.projects.settings_path(root).exists()


@pytest.mark.parametrize("words", [[], ["codex", "--resume"], ["codex", "--sim", "robosuite"],
                                   ["codex", "--no-web-search"], ["codex", "--name", "missing"]])
def test_switch_never_starts_a_robot(tmp_path, monkeypatch, words):
    from openrua.errors import UsageError

    monkeypatch.setattr(agent, "_start_robot", lambda *a: pytest.fail("started a robot"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--switch", *words])
    with pytest.raises(UsageError, match="switch"):
        agent.run(args)


@pytest.mark.usefixtures("verified")
def test_switch_requires_consent_and_rechecks_target(tmp_path, monkeypatch):
    from openrua.errors import UsageError, UnavailableError
    from openrua.sessions.client import Client

    project = tmp_path / "robot"
    project.mkdir()
    monkeypatch.chdir(project)
    monkeypatch.setattr(agent.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(agent.sys.stdout, "isatty", lambda: True)
    live_state.save("desk", tmp_path, sandbox="original", agent="codex", agent_spec="codex",
                    project=str(project), backend="sim", limits={}, switch_image="tools", ros_distro="jazzy")
    calls = []
    monkeypatch.setenv("CLAUDE_CONFIG_DIR", str(tmp_path / "account"))
    monkeypatch.setattr(agent.preparation, "image_exists", lambda image: image == "tools")
    monkeypatch.setattr(agent.preparation, "prepare_terminal", lambda *a: calls.append(a[1:4]))
    monkeypatch.setattr(agent.login, "ensure", lambda *a, **kw: calls.append(kw["image"]))

    def switch(path, data):
        assert path == "/api/actions/switch-agent" and data["sandbox"] == "original"
        assert data["source"] == str(tmp_path / "account") and data["history"] == "other"
        return {"result": "replacement"}

    monkeypatch.setattr(Client, "from_file", lambda path: SimpleNamespace(request=switch))
    cmd = ["--home", str(tmp_path), "agent", "claude-code", "--name", "desk"]
    with pytest.raises(UsageError, match="uses codex") as error:
        agent.run(build_parser().parse_args(cmd))
    assert "--switch claude-code" in error.value.hint
    with agent.native_history.use(tmp_path, "original", project, "codex", agent.agents.get("codex")):
        pass
    with pytest.raises(UsageError, match="another project or agent"):
        agent.run(build_parser().parse_args([*cmd, "--switch", "--history", "original"]))
    args = build_parser().parse_args([*cmd, "--switch", "--history", "other"])
    monkeypatch.setattr("builtins.input", lambda question: "")
    assert agent.run(args) == 0 and not calls
    monkeypatch.setattr("builtins.input", lambda question: "y")
    with pytest.raises(UnavailableError, match="changed again"):
        agent.run(args)
    assert calls == [("claude-code", "jazzy", "tools"), "tools"]


def test_native_first_launch_saves_the_terminal_selected_in_setup(first_launch, monkeypatch):
    project, args = first_launch
    seen = []

    def choose(spec):
        seen.append(spec['native_choices'])
        assert 'codex' in [entry['value'] for entry in seen[-1]]
        return dict(action='start', environment='simulation',
                    values=dict(robot='panda', sim='robosuite', agent='codex'))

    class Prepared(Exception):
        pass

    def prepared(**kw):
        raise Prepared

    monkeypatch.setattr(agent.init.launcher, 'run_screen', choose)
    monkeypatch.setattr(agent.docker_setup, 'ensure', prepared)
    for _ in range(2):
        with pytest.raises(Prepared):
            agent._start_robot(args, None, None)
    assert len(seen) == 1
    assert agent.projects.selection(project)['agent'] == 'codex'


def test_native_setup_rejects_unlisted_agent_before_loading_it(first_launch, monkeypatch):
    from openrua.errors import UsageError
    root, args = first_launch
    monkeypatch.setattr(agent.init.launcher, 'run_screen', lambda spec: {
        'action': 'start', 'environment': 'simulation',
        'values': {'robot': 'panda', 'sim': 'robosuite', 'agent': './other.yaml'}})
    with pytest.raises(UsageError, match='native terminal'):
        agent._start_robot(args, None, None)
    assert not list(root.iterdir())


def test_native_picker_respects_personal_version_and_history_support(first_launch, monkeypatch):
    root, args = first_launch
    args.history = "work"
    (args.home / "config.yaml").write_text("agent: codex@0.163.0\n")
    shown = []

    def choose(spec):
        shown.extend(row['value'] for row in spec['native_choices'])
        return {'action': 'quit'}

    monkeypatch.setattr(agent.init.launcher, 'run_screen', choose)
    assert agent._start_robot(args, None, None) is None
    assert shown[0] == "codex@0.163.0"
    assert "claude-code" in shown and "kimi" not in shown and "zcode" not in shown
    assert not list(root.iterdir())


def test_personal_plugin_wins_over_benchmark_without_saving_its_path(first_launch, monkeypatch):
    root, args = first_launch
    manifest = plugin(args.home)
    (args.home / "config.yaml").write_text(f"agent: {manifest}\n")
    selected = []

    def choose(spec):
        row = spec["native_choices"][0]
        assert row["value"] == str(manifest) and row["temporary"]
        return dict(action="start", environment="simulation",
                    values=dict(bench="libero_pro", agent=row["value"]))

    class Prepared(Exception):
        pass

    def prepared(**kw):
        raise Prepared

    monkeypatch.setattr(agent.init.launcher, "run_screen", choose)
    monkeypatch.setattr(agent, "_terminal_command", lambda adapter, *a: selected.append(adapter.name))
    monkeypatch.setattr(agent.docker_setup, "ensure", prepared)
    with pytest.raises(Prepared):
        agent._start_robot(args, None, None)
    assert selected == ["custom-display"]
    assert not agent.projects.selection(root)["agent"]


@pytest.mark.parametrize("endpoint,backend,status", [(True, "sim", "running"), (False, "real", "running"),
                                                      (True, "connect", "running"), (True, "connect", "stopped")])
def test_shared_session_prevents_automatic_native_start(first_launch, monkeypatch, endpoint, backend, status):
    from openrua.errors import UnavailableError

    root, args = first_launch
    live_state.save("shared", args.home, project=str(root), backend=backend, interactive=True, status=status)
    if endpoint:
        (live_state.path("shared", args.home).parent / "endpoint.json").touch()
    monkeypatch.setattr(agent, "_prepare", lambda *a, **k: pytest.fail("started another robot"))
    assert agent.native_sessions(args.home, root) == []
    with pytest.raises(UnavailableError, match="Shared session shared") as error:
        agent._start_robot(args, "codex", None)
    assert f"-C {root} --resume shared" in error.value.hint
    assert "session --name shared status" in error.value.hint and "session --name shared end" in error.value.hint
    assert not list(root.iterdir())


def test_released_and_unrelated_shared_sessions_do_not_block_a_new_project(first_launch, monkeypatch):
    root, args = first_launch
    live_state.save("released", args.home, project=str(root), interactive=True, status="stopped")
    live_state.save("elsewhere", args.home, project=str(root.parent), interactive=True, status="running")
    monkeypatch.setattr(agent, "_prepare", lambda *a: ({}, {}, {}))
    monkeypatch.setattr(agent, "_spawn", lambda *a: "requested")
    assert agent._start_robot(args, "codex", None) == "requested"


@pytest.mark.parametrize("explicit", [True, False])
def test_history_from_another_project_fails_before_saving_or_installing(first_launch, monkeypatch, explicit):
    root, args = first_launch
    original = root.parent / "original"
    original.mkdir()
    args.history = "desk"
    with agent.native_history.use(args.home, args.history, original, "codex", agent.agents.get("codex")):
        pass
    monkeypatch.setattr(agent.init.launcher, "run_screen", lambda spec: {
        "action": "start", "environment": "simulation",
        "values": {"robot": "panda", "sim": "robosuite", **({} if explicit else {"agent": "codex"})}})
    with pytest.raises(agent.UsageError, match="another project"):
        agent._start_robot(args, "codex" if explicit else None, None)
    assert not agent.projects.settings_path(root).exists()
    assert not (root / ".openrua/history-id").exists()
    assert not (root / ".openrua/configs").exists()


def test_sandbox_sign_in_never_sets_up_a_host_login(tmp_path, monkeypatch):
    from openrua.cli.commands import login
    from openrua.errors import UsageError

    monkeypatch.setattr(login.sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(login.sys.stdout, "isatty", lambda: True)
    monkeypatch.setattr(login.docker_setup, "ensure", lambda: pytest.fail("started Docker setup"))
    parser = build_parser()
    args = parser.parse_args(["--home", str(tmp_path), "login", "qwen"])
    with pytest.raises(UsageError) as error:
        args.fn(args)
    assert "openrua agent qwen" in error.value.hint
    args = parser.parse_args(["--home", str(tmp_path), "config", "set", "--user", "--agent",
                              "qwen", "--credentials-dir", "host"])
    with pytest.raises(UsageError, match="Omit --credentials-dir"):
        args.fn(args)
    assert not list(tmp_path.iterdir())
