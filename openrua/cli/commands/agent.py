"""``openrua agent``: your coding agent's own terminal, on a robot.

    openrua agent                           the configured agent
    openrua agent --switch <name>           replace an idle agent sandbox and keep the robot
    openrua agent --resume                  choose a chat in the running agent's terminal
    openrua agent <name>                    a named one (openrua agents), or a manifest's path
    openrua agent <name> "open the drawer"  with an opening message

In a new project, choose an environment and a native agent, then confirm.
Naming an agent on the command line skips the agent picker for this launch.
Use ``openrua agents`` to find agents with a native terminal. Normally the
newest running session in this project opens. With --resume, choose --name
if several are running. Resuming never starts a robot or sends a message.
To start a new session, choose an unused name. OpenRUA checks the agent's
terminal command before preparing the environment. When the terminal
exits, you can stop the resources this command started or keep them running.
Opening an existing session leaves its resources with their original owner.
Interrupting the agent may leave an earlier robot action in progress.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack, nullcontext
from copy import deepcopy
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from openrua import agents, config
from openrua.cli import agent_settings, docker_setup, preparation, state, updates, workspace
from openrua.cli.commands import init, login, up as up_command
from openrua.config import paths, projects
from openrua.errors import ConfigError, NotFound, OpenRUAError, UnavailableError, UsageError
from openrua.runner import history, live_state, native_history, project_setup
from openrua.runner.control import inspect_session, native_sessions, project_start, terminal_lock
from openrua.runner.limits import add_limit_options, limit_flags, limit_overrides

STARTUP_S = 900    # a first start may build images and boot a simulator


def _is_agent(word: str) -> bool:
    word, pin = paths.split_pin(word)
    if pin and not paths.valid_agent_version(pin):
        return False
    if paths.is_path(word):
        return Path(word).expanduser().is_file()
    if word in {e.name for e in paths.available("agents")}:
        return True
    # Never send a former agent name to the default agent as a prompt.
    if word in (paths.bundled("agents") / "retired.txt").read_text().splitlines():
        raise UsageError(f"OpenRUA no longer includes the {word!r} agent.",
                         hint="Run openrua agents and choose another agent.")
    return False


def _split(words: list[str]) -> tuple[str | None, str | None]:
    """(agent, opening message) from the positionals: the first names an
    agent when it is one, the rest is the message."""
    if words and _is_agent(words[0]):
        agent, words = words[0], words[1:]
    else:
        agent = None
    if len(words) > 1:
        raise UsageError("one opening message, quoted",
                         hint='openrua agent [agent] "the opening message"')
    return agent, (words[0] if words else None)


def _argv(args, name: str, agent: str | None, prompt: str | None) -> tuple[list[str], dict]:
    st = inspect_session(name, args.home)
    if args.switch and st["sandbox"] != args.expected_sandbox:
        raise UnavailableError("The agent changed again. Check the session before reconnecting.")
    if st.get("status") == "stopped":
        raise UsageError(f"Session {name} has stopped. Your project files are still available.",
                         hint="Choose a running session with openrua agent --name NAME.")
    live_state.check_project(st, name=name, home=args.home)
    if args.workspace and st.get("project") != str(projects.resolve(args.workspace)):
        raise UsageError(f"Session {name} belongs to another project.",
                         hint="Choose a session in this workspace or check openrua ps --name " + name)
    if args.history is not None and st.get("native_history") != args.history:
        raise UsageError(f"Session {name} is using a different history.",
                         hint=f"Check the current history with openrua ps --name {name}")
    if not st.get('agent'):
        raise UsageError(f"Session {name} has no agent profile. Release it with openrua down --name {name}.")
    spec = st.get("agent_spec") or st["agent"]
    same = not agent or paths.agent_key(agent) == paths.agent_key(spec)
    pin = paths.split_pin(agent)[1] if agent else None
    version = st.get("agent_version")
    override = agent and paths.is_path(paths.split_pin(agent)[0]) and not st.get("switch_image")
    if (pin and pin != version) or (not same and (not override or pin or args.native_resume or st.get("native_history"))):
        installed = f"{st['agent']} {version}" if version else f"{st['agent']} with no recorded version"
        raise UsageError(f"Session {name} uses {installed}. You requested {agent}.",
                         hint=(f"Close its terminals, then use openrua agent --switch {agent} --name {name}."
                               if not same and st.get("switch_image") and not paths.is_path(paths.split_pin(agent)[0])
                               else "To use the session's agent, repeat the command without specifying an agent."))
    try:
        if same:
            manifest, original_pin = paths.split_pin(spec)
            adapter = agents.get(manifest, args.home, version=version or original_pin)
        else:
            adapter = agents.get(agent, args.home)
    except ValueError as exc:
        raise UsageError(f"Cannot open the requested agent in session {name}. {exc}",
                         hint="Use an agent plugin compatible with the session's CLI version.") from exc
    if st.get("native_history"):
        native_history.verify(args.home, st["native_history"], Path(st["project"]), spec, adapter)
    model = st["model"] if same else adapter.default_model
    options = st.get("options") if same else adapter.default_options
    argv = _terminal_command(adapter, st["sandbox"], args.model or model, st["proxy"],
                             options, st.get("limits"), prompt, resume=args.native_resume)
    return argv, st


def _terminal_command(adapter, sandbox, model, proxy, options, limits, prompt, *, resume=False):
    try:
        if resume:
            argv = adapter.resume_argv(sandbox, model, proxy, options=options, limits=limits)
            if not argv:
                hint = ("Open the agent without --resume and use its own history controls."
                        if "interactive_argv" in adapter.capabilities else "Run openrua agents to see supported modes.")
                raise UsageError(f"OpenRUA cannot open the conversation picker for {adapter.name}.", hint=hint)
        else:
            argv = adapter.interactive_argv(sandbox, model, proxy, options=options,
                                            limits=limits, prompt=prompt)
    except ValueError as exc:
        raise UsageError(f"{adapter.name}: {exc}") from exc
    if not argv:
        raise UnavailableError(f"{adapter.name} has no interactive terminal.",
                               hint="Run openrua agents and choose an agent that supports a native terminal.")
    return argv


def _start_robot(args, agent: str | None, prompt: str | None) -> tuple[str, subprocess.Popen] | None:
    """Start a robot for the agent's terminal in the background, as
    ``openrua up`` would, and wait until it is up."""
    from openrua.terminal.application import Application
    from openrua.terminal.launcher import runtime, entrypoint

    # Keep the project lock across setup and launch, but close the setup UI
    # before starting an owner that could outlive the terminal.
    with ExitStack() as locks:
        try:
            with Application(runtime, entrypoint) as app:
                selected = workspace.choose(args.workspace or Path.cwd(), args.home,
                                            accept=args.trust_workspace, screen=app.screen)
                if selected is None:
                    return None
                args.workspace = str(selected)
                original = live_state.project_identity(selected) if selected.exists() else None
                pass_fds = ()
                if not args.name:
                    lock = locks.enter_context(project_start(args.home, selected))
                    if existing := native_sessions(args.home, selected, before_start=True):
                        raise UnavailableError("This project already has a session.",
                                               hint=f"Check it with openrua ps --name {existing[0]}.")
                    pass_fds = (lock.fileno(),)
                name = args.name or history.new_id()
                launch = _prepare(args, selected, name, agent, prompt, app)
        except OpenRUAError:
            raise
        except (OSError, ValueError, RuntimeError) as exc:
            raise UnavailableError(str(exc)) from exc
        if launch is None:
            return None
        if original and live_state.project_identity(selected) != original:
            raise UsageError(f"The project directory at {selected} changed during setup. Nothing started.")
        values, cfg, limits = launch
        return _spawn(args, selected, name, values, cfg, limits, pass_fds)


def _first_environment(root, home, values, *, history=None, screen=None):
    """Review and resolve the actual project files before saving a launch choice."""
    choices = []
    if values["agent"]:
        adapter, _ = agent_settings.resolve(home, values["agent"])
        if "interactive_argv" not in adapter.capabilities:
            raise UsageError(f"{adapter.name} has no interactive terminal.",
                             hint="Run openrua agents and choose an agent with a native terminal.")
        label = adapter.title or adapter.name
    else:
        entries = [entry for entry in agents.available()
                   if entry.agent and "interactive_argv" in entry.agent.capabilities
                   and (history is None or entry.agent.history_mount)]
        preferred = config.load_user_config(paths.config_path(home)).agent
        default = preferred or config.load_user_config(paths.package_config_path()).agent
        key = paths.agent_key(default or "")
        entries.sort(key=lambda entry: entry.name != key)
        choices = [{"value": default if entry.name == key else entry.name,
                    "label": entry.agent.title or entry.name} for entry in entries]
        if paths.is_path(key):
            adapter, _ = agent_settings.resolve(home, default)
            if "interactive_argv" in adapter.capabilities and (history is None or adapter.history_mount):
                choices.insert(0, {"value": paths.agent_spec(default), "label": adapter.title or adapter.name,
                                   "temporary": True})
        if not choices:
            raise UsageError("No native terminals are available. Check openrua agents.")
        label = choices[0]["label"]
    choice = init.choose_environment(root, native_agent=label, native_choices=choices, screen=screen)
    if choice is None:
        return None
    expected, chosen = choice
    if not chosen["robot"] and not chosen["bench"]:
        raise UsageError("Choose a project robot or simulation before starting.")
    saved = projects.options(root, chosen, relative_to=root)
    init.check_paths(root, saved)
    selected = chosen.get("agent") or values["agent"]
    if history is not None and selected:
        adapter, _ = agent_settings.resolve(home, selected)
        native_history.verify(home, history, root, selected, adapter, allow_new=True)
    local = projects.materialize(root, {key: value or "" for key, value in saved.items()})
    # A personal plugin may live outside the project. Never publish its path as a team default.
    if chosen.get("agent") and paths.is_path(paths.split_pin(selected)[0]):
        local["agent"] = ""
    return expected, local, selected


def _configure(args, selected, agent, screen):
    values = projects.options(selected, dict(robot=args.robot, sim=args.sim, bench=args.bench,
                                             agent=agent, model=args.model), relative_to=Path.cwd())
    first = None
    if not values["robot"] and not values["bench"]:
        if args.sim or args.robot is not None or args.bench is not None:
            raise UsageError("Choose a robot for this project.", hint="Specify --robot or --bench.")
        try:
            first = _first_environment(selected, args.home, values, history=args.history, screen=screen)
        except OpenRUAError:
            raise
        except (OSError, ValueError, RuntimeError) as exc:
            raise UsageError(f"Could not set up this project. {exc}") from exc
        if first is None:
            return None
        _, local, selected_agent = first
        values = {**local, "agent": selected_agent, "model": values["model"]}
    try:
        composed = config.compose(values["robot"], values["sim"], values["bench"], args.home,
                                  agent=values["agent"], model=values["model"])
    except UsageError as exc:
        if first or agent or any(getattr(args, key, None) is not None for key in projects.FIELDS):
            raise
        raise ConfigError(exc.message, hint=exc.hint) from exc
    return values, composed, first


def _prepare(args, selected, name, agent, prompt, app):
    from openrua.cli.commands import start

    if paths.sandbox_dir(name, args.home).exists():
        raise UsageError(f"Session {name} already has local files.", hint="Choose a different --name.")
    try:
        setup = _configure(args, selected, agent, app.screen)
    except (ConfigError, NotFound) as exc:
        if agent or any(getattr(args, key, None) is not None for key in start.SELECTION):
            raise
        start.repair_settings(app, selected, args.home, exc)
        return None
    if setup is None:
        return None
    values, composed, first = setup
    if first:
        expected, local, _ = first
    suite = args.task_suite or composed.suite
    if first and suite != composed.suite:
        # A one-time suite must not change the environment saved for the next launch.
        default_cfg = deepcopy(composed.cfg)
        if composed.suite is not None:
            config.apply_suite_overrides(default_cfg, composed.suite)
    else:
        default_cfg = composed.cfg
    if suite is not None:
        config.apply_suite_overrides(composed.cfg, suite)
    if first and any(cfg["machine"]["backend"]["kind"] != expected for cfg in (default_cfg, composed.cfg)):
        raise UsageError("The configuration does not match the selected environment. Nothing started.",
                         hint="Check the robot and simulator files in this project before trying again.")
    cfg = composed.cfg["agent"]
    if values["agent"] and paths.agent_spec(cfg["name"]) != paths.agent_spec(values["agent"]):
        raise UsageError("The selected task suite changes the requested agent.",
                         hint="Check agent.name in the benchmark's suite_overrides before starting.")
    adapter = agents.get(cfg["name"], args.home, version=cfg.get("version"))
    if args.history is not None and not (first and values["agent"]):
        native_history.verify(args.home, args.history, selected, cfg["name"], adapter, allow_new=True)
    limits = limit_overrides(args)
    # Validate the opening message before preparing images or starting drivers.
    _terminal_command(adapter, "sandbox", values["model"] or cfg.get("model") or adapter.default_model,
                      "", {**adapter.default_options, **cfg.get("options", {})}, limits, prompt)
    live_state.check_profile_location(paths.sandbox_dir(name, args.home), selected)
    try:
        agents.api_key_file(adapter, cfg.get("auth"), credentials_dir=cfg.get("credentials_dir"))
    except ValueError as exc:
        raise UsageError(str(exc)) from exc
    if first:
        try:
            project_setup.save(selected, local, default_cfg, args.home)
        except OpenRUAError:
            raise
        except (OSError, ValueError, RuntimeError) as exc:
            raise UsageError(f"Could not save the project environment. {exc}") from exc

    if not first:
        for offer in app.perform("Checking updates", lambda: updates.offers(composed, args.home)):
            if not updates.present(offer, args.home, app):
                return None
    app.perform("Docker setup", lambda: docker_setup.ensure(
        interact=lambda operation: app.perform("Docker setup", operation, native=True)))
    if first:
        image = composed.cfg["machine"]["backend"]["sandbox_image"]
        required = updates.required_update(cfg, image, args.home)
        if required and not updates.present(required, args.home, app):
            return None
    app.perform("Preparing environment", lambda: preparation.prepare_resolved(
        args.home, composed, adapter, values["bench"], app.progress, limits))
    app.perform("Agent sign-in", lambda: login.ensure(
        args.home, cfg["name"], (cfg.get("auth") or {}).get("mode", "native"),
        interact=lambda operation: app.perform("Agent sign-in", operation, native=True)))
    return values, cfg, limits


def _spawn(args, selected, name, values, cfg, limits, pass_fds):
    argv = [sys.executable, "-m", "openrua", "--home", str(args.home), "up"]
    if values["robot"]:
        argv.append(values["robot"])
    argv += ["--name", name, "--workspace", str(selected)]
    for flag, value in (("--history", args.history), ("--agent", cfg["name"]), ("--model", values["model"]),
                        ("--sim", values["sim"] or ""), ("--bench", values["bench"] or ""),
                        ("--ros-domain", args.ros_domain), ("--task", args.task),
                        ("--task-suite", args.task_suite), ("--task-id", args.task_id),
                        ("--init-state", args.init_state)):
        if value is not None:
            argv += [flag, str(value)]
    argv.extend(limit_flags(limits))
    log = paths.launch_dir(name, args.home) / "up.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    print("Starting the robot. This can take a minute.", flush=True)
    with log.open("ab") as out:
        owner = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
                                 start_new_session=True, pass_fds=pass_fds)
    control = paths.sandbox_dir(name, args.home) / "control.json"
    shown, deadline = 0, time.monotonic() + STARTUP_S
    try:
        while not control.exists():
            lines = log.read_text(errors="replace").splitlines()
            for line in lines[shown:]:
                if line.startswith("["):
                    print(line, flush=True)
            shown = len(lines)
            if owner.poll() is not None:
                detail = next((line for line in reversed(lines) if line.startswith("error: ")), None)
                raise UnavailableError(detail[7:] if detail else f"The robot did not start (exit {owner.returncode}).",
                                       hint=f"Check {log} for startup details.")
            if time.monotonic() > deadline:
                raise UnavailableError("the robot is still starting", hint=f"its output is in {log}")
            time.sleep(0.5)
        started = state.load(name, args.home)
        if owner.poll() is not None or started.get("owner_pid") != owner.pid:
            raise UnavailableError(f"Could not confirm who started session {name}.",
                                   hint=f"Check {log} before starting another session.")
    except BaseException:
        if owner.poll() is None:
            owner.send_signal(signal.SIGINT)    # Request cleanup through the owner.
        raise
    args.started_sandbox = started.get("sandbox")
    return name, owner


def _turn_off(args, name: str, owner: subprocess.Popen) -> None:
    """Offer to release the session created for this terminal."""
    if owner.poll() is not None:
        _check_exit(args, name, owner.returncode)
        return
    try:
        answer = input("\nStop this sandbox and any drivers or simulator OpenRUA started? "
                       "Project files are saved. External drivers keep running. "
                       "Any login or chats saved only in this sandbox will be lost. [Y/n] ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        answer = "n"    # no answer leaves the robot as it is
    if answer not in ("", "y", "yes"):
        if owner.poll() is not None:
            _check_exit(args, name, owner.returncode)
            return
        print(f"Session kept. Reconnect with openrua agent --name {name} "
              f"or release it with openrua down --name {name}.")
        return
    _release(args, name, owner)


def _release(args, name: str, owner: subprocess.Popen) -> None:
    # Only the process we launched can release these resources on our behalf.
    owner.send_signal(signal.SIGINT)
    try:
        code = owner.wait(timeout=180)
    except subprocess.TimeoutExpired:
        raise UnavailableError("Session cleanup is still in progress.",
                               hint=f"openrua down --name {name}") from None
    _check_exit(args, name, code)


def _check_exit(args, name, code):
    if code:
        raise UnavailableError(f"Session cleanup could not be confirmed. The owner exited with code {code}.",
                               hint=f"Check the session logs in {paths.sandbox_dir(name, args.home)}.")
    print("Session ended. Your project files are saved. External drivers are unchanged.")


def _switch(args, name, agent, prompt):
    from openrua.runner.handoff import selection
    from openrua.sessions.client import Client

    facts = inspect_session(name, args.home)
    if facts.get("status") == "stopped" or not facts.get("switch_image"):
        raise UsageError(f"Session {name} cannot switch agents.",
                         hint="Use a running native session started with a version that supports --switch.")
    live_state.check_project(facts, name=name, home=args.home)
    if facts["project"] != str(projects.resolve(args.workspace or Path.cwd())):
        raise UsageError(f"Session {name} belongs to another project. Run this command in {facts['project']}.")
    if paths.agent_key(agent) == paths.agent_key(facts["agent_spec"]):
        raise UsageError(f"Session {name} already uses {facts['agent']}.",
                         hint="Omit --switch to open the running agent.")
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        raise UsageError("Switch agents from an interactive terminal.")
    # Reject active terminals before asking the user to install or sign in.
    with terminal_lock(paths.sandbox_dir(name, args.home), switch=True):
        pass
    try:
        adapter, settings, key, source = selection(args.home, agent, args.model)
    except ValueError as exc:
        raise UsageError(str(exc)) from exc
    if args.history is not None:
        native_history.verify(args.home, args.history, Path(facts["project"]), settings["name"], adapter,
                              allow_new=True)
    model = settings["model"]
    _terminal_command(adapter, "sandbox", model, "", settings["options"], facts["limits"], prompt)
    mode = "api" if key else "native"
    sign_in = (f"Using {'API key' if key else 'native login'} at {source}." if source
               else "Sign in when the new terminal opens.")
    print(f"Session {name} in {facts['project']}\n"
          f"Switching from {facts['agent']} to {adapter.title or adapter.name}. "
          f"{sign_in}\n"
          f"History: {args.history or 'new session profile'}. The robot stays connected. "
          "Your project files stay in place. Any login or chats saved only in this sandbox will be lost.", flush=True)
    if facts["backend"] == "real":
        print("Confirm that the robot has stopped moving before switching.", flush=True)
    try:
        if input("Replace the agent sandbox? [y/N] ").strip().lower() not in ("y", "yes"):
            return None
    except (KeyboardInterrupt, EOFError):
        return None
    image = facts["switch_image"]
    if not preparation.image_exists(image):
        raise UnavailableError(f"The original sandbox image {image} is missing. Restore it before switching.")
    preparation.prepare_terminal(args.home, agent, facts["ros_distro"], image,
                                 lambda message: print(message, flush=True) if message.startswith("[prepare]") else None)
    login.ensure(args.home, agent, mode, image=image)
    request = dict(sandbox=facts["sandbox"], agent=agent, model=model, history=args.history, source=source)
    try:
        client = Client.from_file(paths.sandbox_dir(name, args.home) / "control.json")
        return client.request("/api/actions/switch-agent", request)["result"]
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        raise UnavailableError(str(exc), hint=f"Check the current agent with openrua ps --name {name}.") from exc


def run(args) -> int:
    agent, prompt = _split(args.words)
    if agent and args.agent and agent != args.agent:
        raise UsageError("Choose one agent, either by name or with --agent.")
    agent = agent or args.agent
    if args.resume is not None:
        raise UsageError("Place --resume after agent to open its own history.",
                         hint="Use openrua agent --resume for the native conversation picker.")
    startup = bool(limit_overrides(args)) or any(getattr(args, key) is not None for key in (
        'robot', 'sim', 'bench', 'task', 'ros_domain', 'task_id', 'task_suite', 'init_state'))
    if args.switch and (not agent or paths.is_path(paths.split_pin(agent)[0]) or startup or args.native_resume):
        raise UsageError("Choose a bundled agent and an existing session to switch.",
                         hint="Use openrua agent --switch AGENT without --resume or robot startup options.")
    if args.native_resume and startup:
        raise UsageError("Choosing a conversation cannot change the running robot.",
                         hint="Omit robot startup options when using openrua agent --resume.")
    if args.native_resume and prompt is not None:
        raise UsageError("Choose a conversation before sending a message.",
                         hint="Run openrua agent --resume without an opening message.")
    if args.name and (paths.sandbox_dir(args.name, args.home) / "endpoint.json").exists():
        raise UnavailableError(
            "this robot has a managed conversation; direct terminal input would bypass its queue",
            hint=f"openrua --name {args.name}; use a separate up session for a native terminal")
    if args.name and (state.path(args.name, args.home).is_file() or
                      (paths.sandbox_dir(args.name, args.home) / "control.json").exists()):
        name, owner = args.name, None
    elif args.name is None and (up := native_sessions(args.home, Path(getattr(args, 'workspace', None) or Path.cwd()))):
        name, owner = up[0], None
        if len(up) > 1:
            if args.switch:
                raise UsageError(f"Several session records were found. Pick one with --name from {', '.join(up)}.")
            if args.native_resume:
                raise UsageError(f"Choose a session to check in this project: {', '.join(up)}.",
                                 hint="Run openrua agent --name NAME --resume.")
            print(f"Checking the newest session, {name}. Use openrua agent --name NAME to choose another: {', '.join(up[1:])}.", flush=True)
    else:
        if args.switch:
            raise UsageError("No running session was found to switch. Run openrua ps --sessions in your project.")
        if args.native_resume:
            raise UsageError("No running native session was found.",
                             hint="Use openrua agent --name NAME --resume for a running session. "
                                  "Use openrua --resume for shared chats.")
        if not (sys.stdin.isatty() and sys.stdout.isatty()):
            raise UsageError("the agent's terminal needs an interactive terminal")
        started = _start_robot(args, agent, prompt)
        if started is None:
            return 0
        name, owner = started
        agent = None  # Use the exact manifest and version the new owner recorded.
    if owner is None and startup:
        raise UsageError("Robot and access settings require a new session.",
                         hint=f"Check openrua ps --name {name}. To join a running session, omit startup options.")
    if args.switch:
        args.expected_sandbox = _switch(args, name, agent, prompt)
        if not args.expected_sandbox:
            return 0
    directory = paths.sandbox_dir(name, args.home)
    guard = terminal_lock(directory) if (directory / "control.json").exists() else nullcontext()
    with guard:
        if owner is not None and getattr(args, "started_sandbox", None):
            if state.load(name, args.home)["sandbox"] != args.started_sandbox:
                raise UnavailableError(f"Session {name} changed during startup. It was left running.",
                                       hint=f"Check it with openrua ps --name {name}.")
        try:
            code = _open_terminal(args, name, agent, prompt, owner)
        except BaseException:
            if owner is not None:
                _release(args, name, owner)
            raise
        if owner is not None:
            _turn_off(args, name, owner)
        return code


def _open_terminal(args, name, agent, prompt, owner) -> int:
    argv, st = _argv(args, name, agent, prompt)
    if st.get("backend") == "real":
        print("Use the agent's own controls to interrupt it. The robot may keep moving "
              "after a command is sent. Keep the emergency stop at hand.", flush=True)
    try:
        if owner is None and not st.get("switch_image"):
            os.execvp(argv[0], argv)
            return 0
        # A caught signal resets to its default on exec. SIG_IGN would also silence the child.
        previous = signal.signal(signal.SIGINT, lambda *_: None)
        try:
            code = subprocess.call(argv)
            return code if code >= 0 else 128 - code
        finally:
            signal.signal(signal.SIGINT, previous)
    except OSError as exc:
        raise UnavailableError(f"Could not open the agent terminal. {exc}") from exc


def add_parser(sub) -> None:
    p = sub.add_parser("agent", help="your coding agent's own terminal, on a robot",
                       description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("words", nargs="*", metavar="[agent] [message]",
                   help="the agent to open (openrua agents lists them; default: the configured "
                   "one), then an opening message")
    p.add_argument("--name", default=argparse.SUPPRESS,
                   help="session to open or create (default: the newest native session in this project, else a new one)")
    p.add_argument("--switch", action="store_true",
                   help="replace an idle agent sandbox in a running session, keeping the robot connected")
    up_command.add_history_option(p)
    add_limit_options(p, "new sessions only")
    p.add_argument("--task-suite", default=argparse.SUPPRESS, help="scene suite for a new session")
    p.add_argument("--task-id", type=int, default=argparse.SUPPRESS, help="scene index for a new session")
    p.add_argument("--init-state", type=int, default=argparse.SUPPRESS, help="initial scene state for a new session")
    p.add_argument("--agent", default=argparse.SUPPRESS, help="agent, as the first word does")
    p.add_argument("--resume", dest="native_resume", action="store_true",
                   help="open the running agent's conversation picker (default: start a new chat)")
    p.add_argument("--model", default=argparse.SUPPRESS, help="model (default: the one the robot recorded)")
    p.add_argument("--robot", default=argparse.SUPPRESS,
                   help="robot to start when none is up (default: the saved one)")
    p.add_argument("--sim", default=argparse.SUPPRESS, help="its simulator (default: the saved one)")
    p.add_argument("--bench", default=argparse.SUPPRESS, help="its benchmark (default: the saved one)")
    p.add_argument("--ros-domain", type=int, default=argparse.SUPPRESS, help="its ROS_DOMAIN_ID")
    p.add_argument("--task", default=argparse.SUPPRESS, help="a real robot's task sentence, for its workspace")
    p.add_argument('--workspace', default=argparse.SUPPRESS, help='persistent project directory (default: the current directory)')
    p.add_argument('--trust-workspace', default=argparse.SUPPRESS, action='store_true', help='explicitly trust this directory without a question')
    p.set_defaults(fn=run)
