"""Run a project program in a named sandbox without starting a model.

Start the environment with openrua up --no-agent. Pass a command and its
arguments after --. The program runs as the robot user in /workspace
and returns its own exit status. Stop the environment with openrua down.
"""

import argparse
import os
from pathlib import Path

from openrua import agents
from openrua.cli import state
from openrua.errors import UsageError, UnavailableError
from openrua.runner.control import inspect_session


def run(args):
    if args.name is None:
        args.name = state.DEFAULT_NAME
    command = args.command
    if command[:1] == ['--']:
        command = command[1:]
    if not command:
        raise UsageError("Specify a program after --, for example -- python3 scripts/check.py")
    facts = inspect_session(args.name, args.home)
    if facts.get('status') != 'running':
        raise UsageError(f"Session {args.name} has stopped. Start a new session with openrua up.")
    if not facts.get('programs_only'):
        raise UsageError("This sandbox has an agent profile. Use openrua agent for it, "
                         "or start a separate program sandbox with openrua up --no-agent.")
    if facts.get('project') != str(Path(args.workspace or Path.cwd()).resolve()):
        raise UsageError("This session belongs to another project. Run from that project or use -C DIR.")
    # Bash loads ROS overlays through BASH_ENV. Pass every argument literally.
    argv = [*agents.Agent.exec_argv(facts['sandbox'], stdin=True),
            'bash', '-c', 'exec -- "$@"', 'openrua', *command]
    try:
        os.execvp(argv[0], argv)
    except OSError as exc:
        raise UnavailableError(f"Cannot start Docker. {exc}") from exc


def add_parser(sub):
    parser = sub.add_parser("run", help="run a program in an existing project sandbox", description=__doc__)
    parser.add_argument("--name", default=argparse.SUPPRESS, help="session created by openrua up")
    parser.add_argument("-C", "--workspace", default=argparse.SUPPRESS, help="project directory (default: current directory)")
    parser.add_argument("command", nargs=argparse.REMAINDER, help="program and arguments")
    parser.set_defaults(fn=run)
