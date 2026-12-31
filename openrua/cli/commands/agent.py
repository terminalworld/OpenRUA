"""``openrua agent``: your coding agent's own terminal, on a robot.

    openrua agent                           the configured agent
    openrua agent <name>                    a named one (openrua agents), or a manifest's path
    openrua agent <name> "open the drawer"  with an opening message

Use ``openrua agents`` to find agents with a native terminal. With no
``--name``, this opens the newest available native session in the project.
To start a new session, choose an unused name. OpenRUA checks the agent's
terminal command before preparing the environment. When the terminal
exits, you can stop the resources this command started or keep them running.
Opening an existing session leaves its resources with their original owner.
Interrupting the agent may leave an earlier robot action in progress.
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from openrua import agents, config
from openrua.cli import docker_setup, preparation, state, workspace
from openrua.cli.commands import login
from openrua.config import paths, projects
from openrua.errors import UnavailableError, UsageError
from openrua.runner import history

STARTUP_S = 900    # a first start may build images and boot a simulator


def _is_agent(word: str) -> bool:
    if paths.is_path(word):
        return Path(word).expanduser().is_file()
    return word in {e.name for e in paths.available("agents")}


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


def _running(home: Path, project: Path | None = None) -> list[str]:
    """Robots up for the agent's own terminal, newest first: their owner
    still holds the control endpoint and the sandbox is running."""
    found = []
    for directory in (paths.home(home) / "sandboxes").glob("*"):
        control = directory / "control.json"
        if not control.is_file() or (directory / "endpoint.json").exists():
            continue
        try:
            facts = state.load(directory.name, home)
        except Exception:  # noqa: BLE001; a stopped or unreadable one is not up
            continue
        if project is not None and facts.get('project') != str(project.resolve()):
            continue
        alive = subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", facts.get("sandbox", "")],
                               capture_output=True, text=True).stdout.strip() == "true"
        if alive:
            found.append((control.stat().st_mtime, directory.name))
    return [name for _, name in sorted(found, reverse=True)]


def _argv(args, name: str, agent: str | None, prompt: str | None) -> tuple[list[str], dict]:
    st = state.load(name, args.home)
    if not st.get('agent'):
        raise UsageError(f"Session {name} has no agent profile. Release it with openrua down --name {name}.")
    spec = st.get("agent_spec") or st["agent"]
    adapter = agents.get(agent or spec, args.home, version=None if agent else st.get("agent_version"))
    same = not agent or paths.agent_key(agent) == paths.agent_key(spec)
    model = st["model"] if same else adapter.default_model
    options = st.get("options") if same else adapter.default_options
    argv = _terminal_command(adapter, st["sandbox"], args.model or model, st["proxy"],
                             options, st.get("limits"), prompt)
    return argv, st


def _terminal_command(adapter, sandbox, model, proxy, options, limits, prompt):
    try:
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
    selected = workspace.choose(getattr(args, 'workspace', None) or Path.cwd(), args.home,
                                accept=getattr(args, 'trust_workspace', False))
    if selected is None:
        return None
    name = args.name or history.new_id()
    if paths.sandbox_dir(name, args.home).exists():
        raise UsageError(f"Session {name} already has local files.", hint="Choose a different --name.")
    values = projects.options(selected, dict(robot=args.robot, sim=args.sim, bench=args.bench,
                                              agent=agent, model=args.model), relative_to=Path.cwd())
    if not values["robot"] and not values["bench"]:
        raise UsageError("No robot is configured for this project.",
                         hint="Run openrua --setup or specify --robot and, for simulation, --sim.")
    composed = config.compose(values["robot"], values["sim"], values["bench"], args.home,
                              agent=values["agent"], model=values["model"])
    cfg = composed.cfg["agent"]
    adapter = agents.get(cfg["name"], args.home, version=cfg.get("version"))
    # Validate the opening message before preparing images or starting drivers.
    _terminal_command(adapter, "sandbox", values["model"] or cfg.get("model") or adapter.default_model,
                      "", {**adapter.default_options, **cfg.get("options", {})}, {}, prompt)
    docker_setup.ensure()
    preparation.prepare_resolved(args.home, composed, adapter, values["bench"],
                                 lambda line: print(line, flush=True))
    login.ensure(args.home, cfg["name"], (cfg.get("auth") or {}).get("mode", "native"))
    argv = [sys.executable, "-m", "openrua", "--home", str(args.home), "up"]
    if values["robot"]:
        argv.append(values["robot"])
    argv += ["--name", name, "--workspace", str(selected)]
    for flag, value in (("--agent", cfg["name"]), ("--model", values["model"]),
                        ("--sim", values["sim"] or ""), ("--bench", values["bench"] or ""),
                        ("--ros-domain", args.ros_domain), ("--task", args.task)):
        if value is not None:
            argv += [flag, str(value)]
    log = paths.launch_dir(name, args.home) / "up.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    print("Starting the robot. This can take a minute.", flush=True)
    with log.open("ab") as out:
        owner = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
                                 start_new_session=True)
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
                raise UnavailableError(f"the robot did not start (exit {owner.returncode})",
                                       hint=f"its output is in {log}")
            if time.monotonic() > deadline:
                raise UnavailableError("the robot is still starting", hint=f"its output is in {log}")
            time.sleep(0.5)
        if owner.poll() is not None or state.load(name, args.home).get("owner_pid") != owner.pid:
            raise UnavailableError(f"Could not confirm who started session {name}.",
                                   hint=f"Check {log} before starting another session.")
    except BaseException:
        if owner.poll() is None:
            owner.send_signal(signal.SIGINT)    # Request cleanup through the owner.
        raise
    return name, owner


def _turn_off(args, name: str, owner: subprocess.Popen) -> None:
    """Offer to release the session created for this terminal."""
    if owner.poll() is not None:
        _check_exit(args, name, owner.returncode)
        return
    try:
        answer = input("\nStop this sandbox and any drivers or simulator OpenRUA started? "
                       "External drivers keep running. [Y/n] ").strip().lower()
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


def run(args) -> int:
    agent, prompt = _split(args.words)
    agent = agent or args.agent
    if args.name and (paths.sandbox_dir(args.name, args.home) / "endpoint.json").exists():
        raise UnavailableError(
            "this robot has a managed conversation; direct terminal input would bypass its queue",
            hint=f"openrua --name {args.name}; use a separate up session for a native terminal")
    if args.name and state.path(args.name, args.home).is_file():
        name, owner = args.name, None
    elif args.name is None and (up := _running(args.home, Path(getattr(args, 'workspace', None) or Path.cwd()))):
        name, owner = up[0], None
        if len(up) > 1:
            print(f"Opening the agent on {name}, the newest of {len(up)} robots up "
                  f"(--name picks another).", flush=True)
    else:
        if not (sys.stdin.isatty() and sys.stdout.isatty()):
            raise UsageError("the agent's terminal needs an interactive terminal")
        started = _start_robot(args, agent, prompt)
        if started is None:
            return 0
        name, owner = started
        agent = None  # Use the exact manifest and version the new owner recorded.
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
        print("This is the agent's own terminal: Esc stops the agent, not a motion it "
              "already sent. Keep the emergency stop at hand.", flush=True)
    try:
        if owner is None:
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
    p.add_argument("--name", default=None,
                   help="session to open or create (default: the newest native session in this project, else a new one)")
    p.add_argument("--agent", default=None, help="agent, as the first word does")
    p.add_argument("--model", default=None, help="model (default: the one the robot recorded)")
    p.add_argument("--robot", default=None,
                   help="robot to start when none is up (default: the saved one)")
    p.add_argument("--sim", default=None, help="its simulator (default: the saved one)")
    p.add_argument("--bench", default=None, help="its benchmark (default: the saved one)")
    p.add_argument("--ros-domain", type=int, default=None, help="its ROS_DOMAIN_ID")
    p.add_argument("--task", default=None, help="a real robot's task sentence, for its workspace")
    p.add_argument('--workspace', default=None, help='persistent project directory (default: the current directory)')
    p.add_argument('--trust-workspace', action='store_true', help='explicitly trust this directory without a question')
    p.set_defaults(fn=run)
