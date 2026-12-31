"""``openrua down``: release owned session or run resources."""

from __future__ import annotations

import argparse
import re

from openrua import robot
from openrua.config import paths
from openrua.sessions.client import Client
from openrua.errors import UnavailableError, UsageError
from openrua.cli import state
from openrua.cli.state import DEFAULT_NAME
from openrua.sandbox.down import down as sandbox_down


def release(facts: dict) -> None:
    """An interrupted foreground session can only release its recorded containers."""
    if facts.get("status") == "stopped":
        return
    if facts.get("backend") != "sim" or facts.get("interactive"):
        raise UnavailableError(
            "the resource owner is unavailable. Shutdown cannot be confirmed.",
            hint="stop the original up/run process and inspect its driver before marking or deleting this session")
    sandbox, sim = facts.get("sandbox"), facts.get("sim_id")
    pending = facts.get("pending_sandbox")
    ids = [sandbox, sim] + ([pending] if pending else [])
    if not all(re.fullmatch("[0-9a-f]{64}", cid or "") for cid in ids):
        raise UnavailableError("The session has no verified container IDs. Its containers were left alone.",
                               hint="Check docker ps -a and the original session before removing anything.")
    if pending:
        sandbox_down(pending)
    sandbox_down(sandbox)
    robot.down(sim)


def run(args) -> int:
    if getattr(args, "run", None) is not None and getattr(args, "name", None) is not None:
        raise UsageError("Choose --name or --run.")
    if getattr(args, "name", None) is None:
        args.name = DEFAULT_NAME
    if getattr(args, "run", None) is not None:
        from openrua.cli.commands.ps import show_run
        return show_run(args, stop=True)
    if getattr(args, "json", False):
        raise UsageError("Use --json with --run DIR.")
    directory = paths.sandbox_dir(args.name, args.home)
    endpoint = directory / "endpoint.json"
    if not endpoint.exists():
        endpoint = directory / "control.json"
    if endpoint.exists():
        try:
            Client.from_file(endpoint).end()
        except (OSError, ValueError, RuntimeError) as exc:
            raise UnavailableError(str(exc), hint="inspect the service before stopping its resources independently") from exc
        print("[down] session ended by its resource owner; files retained")
        return 0
    p = state.path(args.name, args.home)
    release(state.load(args.name, args.home, require_running=False))
    state.stopped(args.name, args.home)
    print(f"[down] files retained at {p.parent}")
    return 0


def add_parser(sub) -> None:
    p = sub.add_parser("down", help="stop owned resources and keep project files")
    from openrua.cli.output import add_json
    add_json(p)
    target = p.add_mutually_exclusive_group()
    target.add_argument("--run", metavar="DIR", help="release an exec run's resources after its runner exits")
    target.add_argument("--name", default=argparse.SUPPRESS, help=f"the robot's handle (default: {DEFAULT_NAME})")
    p.set_defaults(fn=run)
