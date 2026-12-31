"""Read saved shared conversations without starting an agent or robot."""

from pathlib import Path

from openrua import __version__
from openrua.config import projects
from openrua.errors import UnavailableError, UsageError
from openrua.runner import history
from openrua.terminal import launcher
from openrua.terminal.application import Application


def run(args):
    if args.name or args.setup or args.gui or args.resume is not None or args.agent or args.robot or args.bench or args.sim:
        raise UsageError("Use openrua history [ID] [--all] without startup or resume options.")
    try:
        root = projects.resolve(args.workspace or Path.cwd())
        launcher.check_terminal(offline=True)
        with Application(launcher.runtime, launcher.entrypoint) as app:
            return browse(args.home, root, args.id, args.all, app.screen)
    except (OSError, ValueError, RuntimeError) as exc:
        raise UnavailableError(str(exc)) from exc


def browse(home, root, name, all_projects, screen):
    def local():
        return history.entries(home, root, offline=True)

    def everyone():
        return history.entries(home, offline=True)

    def view(target):
        return history.archive(home, target)

    def facts(target):
        return history.robot_facts(home, target)

    if name:
        project = history.project_directory(home, name)
        if not all_projects and project != str(root):
            raise UsageError("This record cannot be matched to the current project.",
                             hint="Run openrua history --all to find older records and other projects.")
        selected = view(name)
    else:
        selected = launcher.choose_history(local, view, screen, list_all=everyone,
                                           scope=str(root), all_projects=all_projects, offline=True)
    if not selected:
        return 0
    return launcher.chat(*selected, local, view, screen, facts=facts, list_all=everyone,
                         scope=str(root), version=__version__, offline=True)


def add_parser(sub):
    parser = sub.add_parser("history", help=__doc__, description=__doc__)
    parser.add_argument("id", nargs="?", metavar="ID", help="saved shared conversation to view")
    parser.add_argument("--all", action="store_true", default=False, help="include other projects and older records")
    parser.set_defaults(fn=run)
