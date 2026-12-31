"""Browse optional workspace files and add them without configuring a robot."""

import argparse
import asyncio
from pathlib import Path

from openrua.cli import workspace
from openrua.config import projects
from openrua.errors import OpenRUAError, UsageError
from openrua.runner import addons, project_setup


MOTION = {'arm', 'gripper', 'base'}
MOTION_NOTE = 'Review the programs together and verify the motion settings before use.'


def choices():
    rows = (f'  {name:<14}{text}' for name, text in addons.DESCRIPTIONS.items())
    return 'Optional workspace files\n' + '\n'.join(rows)


def add_parser(sub):
    parser = sub.add_parser('addons', help='browse and add workspace tools, skills and guides',
                            formatter_class=argparse.RawDescriptionHelpFormatter, epilog=choices())
    parser.set_defaults(fn=run)
    actions = parser.add_subparsers(dest='action')
    actions.add_parser('list', help='show available addons')
    add = actions.add_parser('add', help='copy missing files without replacing local edits')
    add.add_argument('names', nargs='+', metavar='NAME', help='one or more names from openrua addons list')
    compare = actions.add_parser('check', help='compare tracked files with updates in this installation')
    for command in (parser, add, compare):
        command.add_argument('-C', '--workspace', default=argparse.SUPPRESS,
                             help='project directory (default: current directory)')
        command.add_argument('--trust-workspace', action='store_true', default=argparse.SUPPRESS,
                             help='explicitly trust this project')


def check(root, args):
    if not args.trust_workspace and not projects.trusted(root, args.home):
        raise UsageError('If you trust this directory, repeat the command with --trust-workspace.')
    if not any((root / '.openrua' / name).is_file() for name in ('project', 'addons.json')):
        raise UsageError(f'No OpenRUA project or addon record found in {root}. Check the directory.')
    if not (root / '.openrua/addons.json').is_file():
        print('This project has no tracked addon files.')
        return 0
    addons.compare(root)
    return 0


def kept_files(names, created):
    return [str(path) for path in addons.sources(names) if str(path) not in created]


def report(root, names, created):
    if created:
        print(f'Added to {root}\n  ' + '\n  '.join(created))
    kept = kept_files(names, created)
    if kept:
        print('Kept your existing files: ' + ', '.join(kept))
    for path in created:
        if path.endswith('/SKILL.md'):
            print(f'In the project, run openrua skills show {Path(path).parent.name} to read the skill.')
    if MOTION.intersection(names):
        print(MOTION_NOTE)


def run(args):
    if args.action in (None, 'list'):
        print(choices())
        print('\nAdd one or more with openrua addons add camera-check depth')
        return 0
    try:
        directory = Path(args.workspace or Path.cwd()).expanduser()
        if directory.is_symlink():
            raise UsageError('Use the project directory directly instead of a symbolic link.')
        root = projects.resolve(directory)
        if args.action == 'check':
            return check(root, args)
        names = [name for item in args.names for name in item.split(',')]
        addons.sources(names)
        root = workspace.choose(root, args.home, accept=args.trust_workspace)
        if root is not None:
            report(root, names, project_setup.add_files(root, names))
        return 0
    except OpenRUAError:
        raise
    except (OSError, ValueError, RuntimeError) as exc:
        raise UsageError(f'Cannot access project addons: {exc}') from exc


def session_action(home, project):
    """Offer only bundled files in the current trusted session directory."""
    async def action(body):
        try:
            return await asyncio.to_thread(dispatch, body)
        except OpenRUAError as exc:
            raise ValueError(' '.join(filter(None, (exc.message, exc.hint)))) from exc

    def dispatch(body):
        if body == {'operation': 'list'}:
            return [{'name': name, 'description': description,
                     'files': [str(path) for path in addons.sources([name])],
                     'warning': MOTION_NOTE if name in MOTION else ''}
                    for name, description in addons.DESCRIPTIONS.items()]
        if (set(body) != {'operation', 'name'} or body['operation'] != 'add'
                or not isinstance(body['name'], str) or body['name'] not in addons.DESCRIPTIONS):
            raise ValueError('Choose an addon from the list.')
        directory = project()
        root = Path(directory) if directory else None
        if not root or root.resolve() != root or not root.is_dir() or not projects.trusted(root, home):
            raise ValueError('Open a trusted project to add files.')
        names = [body['name']]
        created = project_setup.add_files(root, names)
        return {'added': created, 'kept': kept_files(names, created)}

    return action
