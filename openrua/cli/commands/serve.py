"""Run a local shared session independently of its connected clients."""

from __future__ import annotations

import asyncio
import secrets
import signal
from pathlib import Path
from dataclasses import replace

from openrua.cli.commands import addons, connect, up
from openrua.cli import workspace
from openrua.cli.project_skills import ProjectSkills
from openrua.web import assets
from openrua.config import paths, projects
from openrua.agents.base import NotSignedIn
from openrua.errors import AuthError, OpenRUAError, UnavailableError
from openrua.runner import managed, live_state
from openrua.runner.control import project_start
from openrua.robot.cameras import CameraView
from openrua.runner.connect import ConnectFlow, ConnectRequest, open_connect
from openrua.sessions.client import write_endpoint
from openrua.sessions.http import LocalServer


async def serve(args) -> None:
    from openrua.cli.skill_scheduler import autostart
    autostart(args.home)
    flow = None
    with project_start(args.home, Path(args.workspace or Path.cwd()), shared=True):
        if getattr(args, "connect", None):
            request = ConnectRequest(home=args.home, name=args.name, folder=Path(args.connect),
                                     agent=args.agent, model=args.model, distro=args.distro,
                                     permissions=args.permissions,
                                     project=Path(args.workspace))
            owned = await managed.start(request, open_resources=open_connect)
            flow = ConnectFlow(owned, request)
        else:
            owned = await managed.start(replace(up.robot_request(args), continuing=getattr(args, 'resume_conversation', False)))
    server = None
    view = None
    published = False
    endpoint = paths.sandbox_dir(args.name, args.home) / "endpoint.json"
    loop = asyncio.get_running_loop()
    stopped = asyncio.Event()
    signals = []
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stopped.set)
            signals.append(sig)
        # The robot the session holds now: a robot just connected moves to
        # its own terminal, and the view follows.
        view = CameraView(lambda: owned.robot)
        def project():
            facts = live_state.load(args.name, args.home, require_running=False)
            return facts.get('project')
        project_skills = ProjectSkills(args.home, project)
        server = LocalServer(owned.execution, owned.end, secrets.token_urlsafe(32), port=args.port,
                             assets=assets(), artifacts=owned.artifacts,
                             actions={"project-skills": project_skills.action,
                                      "addons": addons.session_action(args.home, project),
                                      "reconnect": owned.reconnect,
                                      **({"robot": owned.maintenance.action} if owned.maintenance else {}),
                                      **({"check": flow.check} if flow else {})}, cameras=view)
        owned.on_execution = lambda execution: setattr(server, 'execution', execution)
        server.start()
        if flow:
            flow.prepare()
        write_endpoint(endpoint, server.url, server.token)
        published = True
        if flow:
            await flow.begin(server)
        print(f"[serve] {args.name} at {server.url}\n"
              f"[serve] open another terminal: openrua --home {args.home} --name {args.name}\n"
              f"[serve] browser: openrua --home {args.home} session --name {args.name} web\n"
              "[serve] closing a chat client keeps this session running; Ctrl-C here ends it", flush=True)
        while True:
            ending = [asyncio.create_task(stopped.wait()), asyncio.create_task(server.ended.wait())]
            try:
                await asyncio.wait(ending, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for task in ending:
                    task.cancel()
                await asyncio.gather(*ending, return_exceptions=True)
            if server.ended.is_set():
                break
            try:
                await owned.end()
                break
            except Exception as exc:
                print(f"[serve] shutdown incomplete: {exc}; service kept open for retry", flush=True)
                stopped.clear()
    finally:
        if view is not None:
            view.close()
        if flow:
            await flow.close()
        for sig in signals:
            loop.remove_signal_handler(sig)
        try:
            if server:
                await server.close()
        finally:
            try:
                await owned.end()
                # A failed shutdown leaves the endpoint as a deletion guard.
                # Its absence must not imply that all resources were stopped.
                if published:
                    endpoint.unlink(missing_ok=True)
            finally:
                owned.store.close()


def run(args) -> int:
    if args.connect:
        connect.check_access(args)
    selected = workspace.choose(args.workspace or Path.cwd(), args.home, accept=args.trust_workspace)
    if selected is None:
        return 0
    args.workspace = str(selected)
    if not args.connect:
        choices = projects.options(selected, {key: getattr(args, key, None) for key in projects.FIELDS},
                                   relative_to=Path.cwd())
        for key, value in choices.items():
            setattr(args, key, value)
    try:
        asyncio.run(serve(args))
    except OpenRUAError:
        raise
    except NotSignedIn as exc:
        raise AuthError(str(exc), hint=exc.hint) from exc
    except (OSError, RuntimeError, ValueError) as exc:
        raise UnavailableError(str(exc), hint="inspect the retained session logs; use a new --name to start again") from exc
    return 0


def add_parser(sub) -> None:
    p = sub.add_parser("serve", help="own a robot and shared native conversation for local clients",
                       description=__doc__)
    p.add_argument("robot", nargs="?", default=None)
    up.add_options(p)
    up.add_permissions_option(p)
    p.add_argument("--model", default=None, help="model (default: the configured agent's)")
    p.add_argument("--port", type=int, default=0, help="local port (default: choose a free port)")
    p.add_argument('--resume-conversation', action='store_true',
                   help='restart an ended project conversation without replaying actions')
    p.add_argument("--connect", default=None, metavar="FOLDER",
                   help="connect a real robot instead (see openrua connect): FOLDER is the "
                   "robot's adaptation folder inside the project workspace")
    p.add_argument("--distro", default="jazzy", choices=("jazzy", "humble"),
                   help="with --connect: the connecting terminal's ROS 2")
    p.set_defaults(fn=run)
