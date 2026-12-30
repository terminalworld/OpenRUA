"""``openrua up <robot> --sim <simulator> [--bench <benchmark>]``: a live
robot with a sandbox terminal on it.

Stays in the foreground and releases its sandbox and any simulator or drivers
it started when the process ends. External drivers keep running. Open a second
terminal for ``openrua agent``, the coding agent's own terminal on it.
"""

from __future__ import annotations

import argparse
import asyncio
import signal
import sys
from pathlib import Path

from openrua import config
from openrua.cli import updates
from openrua.cli import workspace
from openrua.config import paths, projects
from openrua.errors import UsageError
from openrua.runner import service
from openrua.runner.control import serve_control
from openrua.runner.limits import add_limit_options, limit_overrides
from openrua.runner.live import LiveRobot, RobotRequest, open_robot
from openrua.runner.live_state import DEFAULT_NAME


class Session(LiveRobot):
    """CLI presentation of the shared live robot handle."""

    def scene(self) -> str:
        if not self.suite:
            return "(none)"
        where = (f"{self.benchmark} / {self.suite} #{self.task_id}" if self.benchmark
                 else f"{self.suite} (the simulator's own scene)")
        return f'{where}: "{self.task}"' if self.task else where

    def header(self, tag: str, prompt: str | None = None) -> str:
        """What was picked, one line each, before the agent opens."""
        agent = f"{self.agent} ({self.model})"
        if prompt:
            agent += f', opening message: "{prompt}"'
        return (f"[{tag}] robot     {self.robot}: {self.robot_model}, {self.backend}\n"
                f"[{tag}] scene     {self.scene()}\n"
                f"[{tag}] agent     {agent}")

    def banner(self) -> str:
        if self.agent is None:
            return (f"[up] {self.robot_model}, {self.backend}\n"
                    f"Run a program with openrua run --name {self.name} -- COMMAND. "
                    "Ctrl-C releases this session's resources.")
        return f"""
{self.header("up")}
[up] sandbox   {self.sandbox[:12]}, on the robot's ROS 2 graph

     openrua agent --name {self.name}            # your coding agent, on the robot
     docker exec -it -u robot -w /workspace {self.sandbox[:12]} bash   # or you

     Ctrl-C releases this session's resources and keeps the workspace."""


def notice_update(args) -> None:
    """One line when a newer OpenRUA or agent CLI is available (never a
    question: up is for scripts too)."""
    try:
        composed = config.compose(args.robot, args.sim, args.bench, args.home, agent=args.agent)
    except Exception:  # noqa: BLE001; the bring-up reports a bad selection itself
        composed = None
    updates.notice(composed, args.home)


def robot_request(args) -> RobotRequest:
    """Translate CLI options into the shared, explicit resource request."""
    return RobotRequest(
        home=args.home, name=args.name, robot=args.robot, simulator=args.sim,
        benchmark=args.bench, agent=args.agent, model=getattr(args, "model", None),
        task_suite=args.task_suite, task_id=args.task_id, task=args.task,
        init_state=args.init_state,
        project=Path(args.workspace) if args.workspace else None,
        ros_domain=args.ros_domain, limits=limit_overrides(args),
        permissions=getattr(args, "permissions", None), programs_only=getattr(args, "no_agent", False))



def open_session(args) -> Session:
    if args.name is None:
        args.name = DEFAULT_NAME
    if not getattr(args, "no_agent", False):
        notice_update(args)
    live = open_robot(robot_request(args))
    return Session(**vars(live))


async def _run(args) -> int:
    session = open_session(args)
    directory = paths.sandbox_dir(args.name, args.home)
    async with serve_control(session.power_off, directory, stopped=getattr(session, 'stopped', None)) as (control, server):
        print(session.banner(), flush=True)
        loop = asyncio.get_running_loop()
        stopped = asyncio.Event()
        installed = []
        try:
            for sig in (signal.SIGINT, signal.SIGTERM):
                loop.add_signal_handler(sig, stopped.set)
                installed.append(sig)
            while True:
                waiters = [asyncio.create_task(stopped.wait()), asyncio.create_task(server.ended.wait())]
                try:
                    await asyncio.wait(waiters, return_when=asyncio.FIRST_COMPLETED)
                finally:
                    for task in waiters:
                        task.cancel()
                    await asyncio.gather(*waiters, return_exceptions=True)
                if server.ended.is_set():
                    break
                try:
                    await control.end()
                    break
                except Exception as exc:
                    print(f"[up] shutdown incomplete: {exc}; retry Ctrl-C or openrua down", flush=True)
                    stopped.clear()
        finally:
            for sig in installed:
                loop.remove_signal_handler(sig)
    return 0


RESOURCE_OPTIONS = ('task_suite', 'task_id', 'init_state', 'task', 'workspace', 'ros_domain')


def owner_argv(verb, args, values, options=RESOURCE_OPTIONS):
    """Pass project selections and limits to the background owner without a shell."""
    argv = [sys.executable, '-m', 'openrua', '--home', str(args.home), verb]
    if values['robot']:
        argv.append(values['robot'])
    for key in ('sim', 'bench', 'agent', 'model', 'name'):
        if values[key] or key in ('sim', 'bench'):
            argv.append('--' + key + '=' + (values[key] or ''))
    for key in options:
        value = getattr(args, key)
        if value is not None:
            argv.append(f"--{key.replace('_', '-')}={value}")
    for key, value in limit_overrides(args).items():
        flag = key.replace('_', '-')
        argv.append(f'--{flag}' if value is True else f'--no-{flag}' if value is False
                    else f'--{flag}={value}')
    return argv


def detach(args) -> int:
    directory = paths.sandbox_dir(args.name, args.home)
    logs = paths.launch_dir(args.name, args.home)
    argv = owner_argv('up', args, vars(args))
    if args.no_agent:
        argv.append("--no-agent")
    print(f"Starting {args.name}. Startup log: {logs / 'up.log'}", flush=True)
    try:
        service.start(argv, directory / "control.json", logs / "up.log", logs / "start.lock",
                      timeout=900, fresh=True,
                      progress=lambda line: print(line, flush=True) if line.startswith('[prepare]') else None)
    except KeyboardInterrupt:
        print(f"Stopped waiting. The session may still start. Check openrua ps --name {args.name} "
              f"before using openrua down --name {args.name}.", file=sys.stderr)
        return 130
    print(f"Session {args.name} is ready. Check with openrua ps --name {args.name}.")
    if args.no_agent:
        print(f"Run a program with openrua run --name {args.name} -- COMMAND")
    print(f"Release with openrua down --name {args.name}")
    return 0


def run(args) -> int:
    if args.name is None:
        args.name = DEFAULT_NAME
    if args.no_agent and (args.agent or args.model or args.internet == "model-only"
                          or args.web_search is not None or args.account_connectors is not None):
        raise UsageError("Omit agent, model and agent access settings when using --no-agent.")
    selected = workspace.choose(args.workspace or Path.cwd(), args.home,
                                accept=args.trust_workspace)
    if selected is None:
        return 0
    args.workspace = str(selected)
    chosen = projects.options(selected, {key: getattr(args, key, None) for key in projects.FIELDS},
                              relative_to=Path.cwd())
    for key, value in chosen.items():
        setattr(args, key, value)
    if args.no_agent:
        args.agent = args.model = None
    if args.detach:
        return detach(args)
    return asyncio.run(_run(args))


def add_options(p, *, default_name=DEFAULT_NAME) -> None:
    """The bring-up options ``up``, ``serve`` and ``openrua`` share
    (everything but the robot positional)."""
    p.add_argument("--sim", default=None,
                   help="simulator that embodies the robot (openrua simulators); default: "
                   "the benchmark's; a real robot's file needs none")
    p.add_argument("--bench", default=None,
                   help="benchmark whose world to load (openrua benchmarks); default: the "
                   "saved benchmark, else the simulator's native scene")
    p.add_argument("--task-suite", default=None, help="scene suite (default: the profile's)")
    p.add_argument("--task-id", type=int, default=None, help="scene index (default: the profile's)")
    p.add_argument("--init-state", type=int, default=0,
                   help="episode seed / init state (simulated robots)")
    p.add_argument("--task", default=None,
                   help="task sentence to show the agent (real robots; a "
                   "simulated robot's comes from the scene)")
    p.add_argument("--name", default=default_name,
                   help=("optional session name or ID; omitted for a new automatic ID" if default_name is None
                         else f"session handle (default: {DEFAULT_NAME})"))
    p.add_argument("--agent", default=None, help="agent to open (default: the config's)")
    p.add_argument("-C", "--cd", "--workspace", dest="workspace", default=argparse.SUPPRESS,
                   help="persistent robot project directory (default: the current directory)")
    p.add_argument("--trust-workspace", action="store_true",
                   help="explicitly trust the workspace without an interactive question")
    p.add_argument("--ros-domain", type=int, default=None,
                   help="ROS_DOMAIN_ID (default: the lowest one no running robot "
                        "uses, so concurrent robots never share a graph; a real "
                        "robot: its own domain, 0)")
    add_limit_options(p, "default: not limited")


def add_permissions_option(p) -> None:
    """How a shared conversation's agent starts (openrua, serve); the native
    terminal (``openrua agent``) keeps the CLI's own prompting."""
    p.add_argument("--permissions", default=None, metavar='MODE',
                   help="selected agent's native permission mode; the plugin supplies its default; "
                   "/permissions lists supported choices")


def add_parser(sub) -> None:
    p = sub.add_parser("up", help="bring a robot up with a sandbox terminal on it",
                       description="Bring a robot up (simulated: boot its container; "
                       "real: join its graph). Ctrl-C releases resources in foreground mode. "
                       "Use --detach for background work, then openrua down to stop it. "
                       "Choose --no-agent to run programs from your editor with openrua run.")
    p.add_argument("robot", nargs="?", default=None,
                   help="robot: a type or your robot's file (openrua robots), by name "
                   "or path; default: this project's selection, else --bench's robot")
    add_options(p, default_name=argparse.SUPPRESS)
    p.add_argument("--detach", "-d", action="store_true",
                   help="start in the background and wait for the resource owner to be ready")
    p.add_argument("--no-agent", action="store_true",
                   help="prepare a sandbox for openrua run without loading agent credentials")
    p.add_argument('--model', default=None, help="model (default: the project's or configured agent's)")
    p.set_defaults(fn=run)
