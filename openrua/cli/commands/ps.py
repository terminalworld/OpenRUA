"""``openrua ps``: the attempts claimed under a runs root, live or stale."""

from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
import time
from pathlib import Path

from openrua.cli.output import add_json
from openrua.config import paths
from openrua.errors import UnavailableError, UsageError
from openrua.runner import lock, recovery
from openrua.runner.main import RUNS_ROOT
from openrua.runner.control import inspect_session, native_sessions
from openrua.runner.limits import LIMITS, limit_flags


def show_run(args, *, stop=False):
    if not args.run.strip():
        raise UnavailableError("Specify the recorded directory after --run.")
    directory = Path(args.run).expanduser()
    try:
        report = recovery.inspect_run(args.home, directory, stop=stop)
    except (ValueError, OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        raise UnavailableError(f"Could not verify run resources. {exc}") from exc
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f"{directory}: {report['state']}")
        if report.get("launcher"):
            print("Driver launcher still running.")
        for name, state in report.get("containers", {}).items():
            print(f"{name}: {state}")
        for problem in report.get("problems", []):
            print(problem)
        if report["driver"] == "external":
            print("External robot services are managed separately.")
        if report["state"] == "orphaned":
            if stop:
                print("Some resources are still running. Check the containers and bridge.log.")
            else:
                command = shlex.join(["openrua", "--home", str(args.home), "down", "--run", str(directory)])
                if report["driver"] != "sim":
                    print("Check the robot before stopping the remaining resources.")
                print(f"The runner exited. To release the resources it started, run {command}")
        if stop and report["driver"] != "sim":
            print("Check physical motion on the robot before starting another task.")
    return int(report["state"] in ("unconfirmed", "orphaned"))


def run(args) -> int:
    if args.sessions:
        if args.name is not None or args.all or args.runs_root:
            raise UsageError("Use --sessions in a project, optionally with --json.")
        warnings = []
        names = native_sessions(args.home, Path(args.workspace or Path.cwd()), warn=warnings.append)
        for warning in warnings:
            print(warning, file=sys.stderr)
        if args.json:
            print(json.dumps(names))
        elif names:
            print("Native sessions recorded in this project")
            print("Run a command below to check whether the session is still running.")
            prefix = ["openrua"]
            if args.home != paths.home():
                prefix.extend(["--home", str(args.home)])
            for name in names:
                print("  " + shlex.join([*prefix, "ps", "--name", name]))
        elif not warnings:
            print("No open native sessions found in this project's records.")
        return 1 if warnings else 0
    if getattr(args, 'name', None) is not None:
        if args.run is not None or args.all or args.runs_root:
            raise UsageError("Use --name by itself or with --json.")
        facts = inspect_session(args.name, args.home)
        row = {key: facts.get(key) for key in ('status', 'project', 'backend', 'robot', 'service_owner')}
        row['name'] = args.name
        if facts.get("agent"):
            row.update(agent=facts["agent"], agent_version=facts.get("agent_version"))
        limits = facts.get('limits')
        if isinstance(limits, dict):
            row['limits'] = {key: limits[key] for key in LIMITS if key in limits}
        if facts.get('native_history'):
            row['native_history'] = facts['native_history']
        if args.json:
            print(json.dumps(row))
        else:
            print(f"{args.name}: {row['status']} ({row['backend']}) in {row['project']}")
            if 'agent' in row:
                print(f"Agent: {row['agent']} {row['agent_version'] or '(version unknown)'}")
            if row.get('limits'):
                print("Access settings: " + " ".join(limit_flags(row['limits'])))
            if 'native_history' in row:
                print(f"Native history: {row['native_history']}")
        return 0
    if args.run is not None:
        return show_run(args)
    root = Path(args.runs_root).expanduser() if args.runs_root else RUNS_ROOT
    rows = lock.holders(root) if root.is_dir() else []
    if not args.all:
        rows = [r for r in rows if r["live"]]
    if args.json:
        print(json.dumps(rows, indent=2))
        return 0
    if not rows:
        print(f"no {'claims' if args.all else 'live attempts'} under {root}")
        return 0
    now = time.time()
    print(f"{'TRIAL':<60} {'PID':>8} {'AGE':>7}  STATE     CONTAINERS")
    for r in rows:
        age = f"{(now - r['since']) / 60:.0f}m" if r.get("since") else "?"
        state = "live" if r["live"] else "stale"
        print(f"{r['trial']:<60} {str(r.get('pid') or '?'):>8} {age:>7}  {state:<9} {r.get('stem') or ''}")
    return 0


def add_parser(sub) -> None:
    p = sub.add_parser(
        "ps", help="find native sessions, inspect a session or list trial attempts",
        description="Use --sessions to find native session names and --name to verify one. Otherwise list "
        "every trial directory that carries an attempt's claim: the "
        "process, when it started, whether it is still working (process alive, or "
        "its containers running), and its container name stem. Check this before "
        "restarting anything that launches trials; a live attempt is run over if a "
        "second writer starts on its directory. A stale claim is a crashed attempt "
        "and is taken over by the next run.")
    selection = p.add_mutually_exclusive_group()
    selection.add_argument("--sessions", action="store_true",
                           help="find native session names in this project without contacting Docker")
    selection.add_argument("--name", default=argparse.SUPPRESS, help="inspect a named openrua up session")
    selection.add_argument("--run", metavar="DIR", help="inspect an exec run by its recorded directory")
    p.add_argument("--all", "-a", action="store_true",
                   help="also list stale claims (crashed attempts, and claims archived under attempts/)")
    p.add_argument("--runs-root", default=None,
                   help=f"where runs live (default: {RUNS_ROOT}, as for openrua bench)")
    add_json(p)
    p.set_defaults(fn=run)
