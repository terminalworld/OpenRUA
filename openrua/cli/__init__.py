"""Open your coding agent's terminal in this robot project, or use ``openrua <verb> ...``.

    openrua --shared                      open OpenRUA shared chat
    openrua robots | simulators | benchmarks | agents   what is available (bundled + yours)
    openrua build [robot|sandbox|proxy]    the three images (or one of them)
    openrua config set --robot panda --sim robosuite   your defaults
    openrua serve <robot> --name shared    a robot and shared conversation service
    openrua --name shared                 attach the terminal UI
    openrua session --name shared web     open the browser client
    openrua session --name shared end     end and retain files
    openrua exec "pick up the red cube"    the agent does a task on its own, recorded
    openrua up                             a live robot (real or simulated) with
                                           a sandbox terminal on its ROS 2 graph
    openrua agent                          open a coding agent on that terminal
    openrua down                           release session resources
    openrua bench --config libero_pro ...  run a benchmark
    openrua demo <trial>                   a video of a recorded trial
    openrua probe --host                   draft a profile from a live graph
    openrua config schema                  every config key and its meaning
    openrua login [agent]                  sign your coding agent in
    openrua doctor [robot]                 check docker, images, simulator, login

Each verb is a module under ``commands/`` with ``add_parser`` and
``run``; this file builds the parser, reads the environment once
(``OPENRUA_HOME`` seeds ``--home``) and turns a ``OpenRUAError`` into a
message and an exit status.
"""

from __future__ import annotations

import argparse
import os
import sys

from openrua import __version__
from openrua.cli.commands import COMMANDS
from openrua.cli.commands import start
from openrua.config import paths
from openrua.errors import OpenRUAError, UsageError


def build_parser(default_home: str | None = None) -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="openrua", description=__doc__.split("\n\n")[0])
    ap.add_argument("--version", action="version", version=f"openrua {__version__}")
    ap.add_argument("--home", default=default_home, type=paths.home,
                    help="personal preferences, logins and session state "
                    "(default: $OPENRUA_HOME or ~/.openrua)")
    start.add_options(ap)
    sub = ap.add_subparsers(dest="verb", metavar="<verb>")
    for command in COMMANDS:
        command.add_parser(sub)
    return ap


def main(argv: list[str] | None = None) -> int:
    # The one place the environment is read: OPENRUA_HOME seeds --home's
    # default; from here on the user directory travels as a parameter.
    ap = build_parser(default_home=os.environ.get("OPENRUA_HOME") or None)
    words = sys.argv[1:] if argv is None else argv
    if words and words[0] in ('--cli', 'chat'):
        ap.error(f'{words[0]} was removed. Use openrua --shared for terminal chat or openrua --name NAME '
                 'to reconnect. For scripts, use openrua session send.')
    args = ap.parse_args(words)
    if not args.verb and not (sys.stdin.isatty() and sys.stdout.isatty()) and not (args.gui or args.setup or args.resume is not None):
        ap.print_help()
        return 0
    if args.home is None:
        args.home = paths.home()
    try:
        if args.verb and args.shared:
            raise UsageError("--shared opens a shared conversation. Run openrua --shared without a subcommand.")
        if not args.verb and not start.wants_shared(args):
            # Give the default route the same native options as an explicit agent launch.
            args = ap.parse_args(["agent"], namespace=args)
        if args.permissions is not None and args.verb not in (None, "serve"):
            raise UsageError("--permissions is a shared chat setting.",
                             hint="For a native terminal, choose permissions inside the agent.")
        return (args.fn(args) if args.verb else start.run(args)) or 0
    except OpenRUAError as e:
        # What is wrong, how to fix it, and a sysexits code scripts can branch on.
        print(f"error: {e.message}", file=sys.stderr)
        if e.hint:
            print(f"hint: {e.hint}", file=sys.stderr)
        return e.exit_code
    except KeyboardInterrupt:
        print('Interrupted.', file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
