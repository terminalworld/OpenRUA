"""``openrua up <robot> --sim <simulator> [--bench <benchmark>]``: a live
robot with a sandbox terminal on it.

Stays in the foreground and releases its sandbox and any simulator or drivers
it started when the process ends. External drivers keep running. Open a second
terminal for ``openrua agent``, the coding agent's own terminal on it.
"""

from __future__ import annotations

import argparse
import asyncio
from contextlib import ExitStack
import signal
from pathlib import Path

from openrua import config
from openrua.cli import updates
from openrua.cli import workspace
from openrua.config import paths, projects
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
        permissions=getattr(args, "permissions", None), history=getattr(args, "history", None))



def open_session(args, *, owner=None) -> Session:
    if args.name is None:
        args.name = DEFAULT_NAME
    notice_update(args)
    live = open_robot(robot_request(args), owner=owner)
    return Session(**vars(live))


async def _run(args) -> int:
    with ExitStack() as owner:
        return await _serve(args, open_session(args, owner=owner))


async def _serve(args, session) -> int:
    directory = paths.sandbox_dir(args.name, args.home)
    async with serve_control(session.power_off, directory, stopped=getattr(session, 'stopped', None),
                             handoff=getattr(session, 'handoff', None)) as (control, server):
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


def run(args) -> int:
    selected = workspace.choose(args.workspace or Path.cwd(), args.home,
                                accept=args.trust_workspace)
    if selected is None:
        return 0
    args.workspace = str(selected)
    chosen = projects.options(selected, {key: getattr(args, key, None) for key in projects.FIELDS},
                              relative_to=Path.cwd())
    for key, value in chosen.items():
        setattr(args, key, value)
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
    p.add_argument("--permissions", default=argparse.SUPPRESS, metavar='MODE',
                   help="selected agent's native permission mode; the plugin supplies its default; "
                   "/permissions lists supported choices")


def add_history_option(p) -> None:
    p.add_argument("--history", metavar="NAME",
                   help="let the current login use this project's named native history across sessions "
                        "(new sessions default to separate histories)")


def add_parser(sub) -> None:
    p = sub.add_parser("up", help="bring a robot up with a sandbox terminal on it",
                       description="Bring a robot up (simulated: boot its container; "
                       "real: join its graph) and stay in the foreground. "
                       "Open another terminal for openrua agent. Ctrl+C releases owned resources.")
    p.add_argument("robot", nargs="?", default=None,
                   help="robot: a type or your robot's file (openrua robots), by name "
                   "or path; default: this project's selection, else --bench's robot")
    add_options(p, default_name=argparse.SUPPRESS)
    add_history_option(p)
    p.add_argument('--model', default=None, help="model (default: the project's or configured agent's)")
    p.set_defaults(fn=run)
