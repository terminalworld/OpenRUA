"""Prepare a robot project without starting a session."""

import argparse
from pathlib import Path
import sys

import yaml

from openrua.cli import portable, workspace
from openrua.cli.commands import addons as addon_cli
from openrua.config import compose, paths, projects, startup
from openrua.errors import OpenRUAError, UsageError
from openrua.runner import addons, project_setup
from openrua.sandbox import project
from openrua.terminal import launcher


def add_parser(sub):
    parser = sub.add_parser('init', formatter_class=argparse.RawDescriptionHelpFormatter,
                            epilog=addon_cli.choices(),
                            help='prepare project files without starting a session',
                            description='Prepare the current directory or a chosen folder.\n'
                            'Use openrua on its own to set up and start a session.')
    parser.add_argument('directory', nargs='?', type=Path, help='project directory (default: current directory)')
    parser.add_argument('--trust-workspace', action='store_true', default=argparse.SUPPRESS,
                        help='explicitly trust this project before updating it')
    parser.add_argument('--robot', help='project robot configuration, simulated robot type or external camera source')
    parser.add_argument('--sim', help='simulator for a robot type')
    parser.add_argument('--bench', help='benchmark environment')
    parser.add_argument('--include-simulator', action='store_true',
                        help='include an isolated Docker Compose setup for --robot panda --sim robosuite')
    parser.add_argument('--include-discovery', action='store_true',
                        help='include private ROS discovery addresses for a real robot camera client')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--addons', metavar='NAMES',
                       help='copy missing files from one or more addons, such as camera,depth. '
                            'Camera projects start with camera unless you choose another set or none.')
    group.add_argument('--check-addons', action='store_true',
                       help='show changes to installed starters without modifying the project')
    parser.set_defaults(fn=run)


def run(args):
    try:
        return initialize(args)
    except OpenRUAError:
        raise
    except (OSError, ValueError, RuntimeError) as exc:
        raise UsageError(f'Cannot prepare the project: {exc}') from exc


def choose_environment(root: Path, *, native_agent: str | None = None, native_choices=(), screen=None):
    """Review the project environment before saving files or starting resources."""
    result = (screen or launcher.run_screen)({'mode': 'setup', 'init_only': not native_agent, 'project': str(root),
                                  'native_agent': native_agent, 'native_choices': native_choices, 'values': {},
                                  'environments': startup.verified_environments()})
    if result['action'] != ('start' if native_agent else 'init'):
        return None
    answers = result.get('values')
    if not isinstance(answers, dict) or not all(isinstance(value, str) for value in answers.values()):
        raise UsageError('Invalid setup result. No project files were saved.')
    kind = {"simulation": "sim", "real": "real"}.get(result.get("environment"))
    if native_agent and not kind:
        raise UsageError("Choose a robot or simulation configuration.")
    chosen = {key: answers.get(key) or None for key in startup.FIELDS}
    if native_choices:
        if answers.get("agent") not in {row["value"] for row in native_choices}:
            raise UsageError("Choose an agent with a native terminal.")
        chosen["agent"] = answers["agent"]
    return kind, chosen


def check_paths(root, values):
    for key in startup.FIELDS:
        path = values[key]
        if path and paths.is_path(path) and not Path(path).is_relative_to(root):
            raise UsageError(f'Copy the {key} configuration into {root} before saving it.')


def initialize(args):
    if args.directory and args.workspace:
        raise UsageError('Choose one directory with init DIR or -C DIR.')
    dest = Path(args.directory or args.workspace or Path.cwd()).expanduser()
    if dest.is_symlink():
        raise UsageError('Use the project directory directly instead of a symbolic link.')
    root = projects.resolve(dest)
    selected = None
    if args.addons is not None:
        selected = [] if args.addons == 'none' else [name.strip() for name in args.addons.split(',')]
        addons.sources(selected)
    if args.check_addons:
        if args.robot or args.sim or args.bench or args.include_simulator or args.include_discovery:
            raise UsageError('Use --check-addons on its own in the project directory.')
        return addon_cli.check(root, args)
    external = (args.robot and paths.is_path(args.robot)
                and not Path(args.robot).expanduser().resolve().is_relative_to(root))
    if args.include_simulator or args.include_discovery or external:
        if args.bench or not args.robot or root.exists():
            raise UsageError('A camera export needs --robot and a new directory. '
                             'To update a project, use a robot configuration inside it.')
        if selected is not None:
            raise UsageError('Camera exports always include the camera tools. Omit --addons.')
        return export(args, root)

    new = not root.exists()
    if not new and (args.trust_workspace or any(root.iterdir())):
        root = workspace.choose(root, args.home, accept=args.trust_workspace)
        if root is None:
            return 0
    overrides = {key: getattr(args, key) for key in startup.FIELDS}
    explicit = any(overrides.values())
    if selected is not None and not explicit:
        project_setup.initialize(root)
        return report(root, selected, project_setup.add_files(root, selected))
    saved = projects.selection(root)
    interactive = sys.stdin.isatty() and sys.stdout.isatty()
    if interactive and not explicit and not (saved.get('robot') or saved.get('bench')):
        choice = choose_environment(root)
        if choice is None:
            return 0
        _, overrides = choice
    if any(overrides.values()):
        # Replace the environment together. Leave missing benchmark dependencies
        # unset so the benchmark can supply its own robot and simulator.
        if not overrides['bench']:
            overrides = {key: value or '' for key, value in overrides.items()}
        values = projects.options(root, overrides, relative_to=Path.cwd() if explicit else root)
    else:
        values = {key: saved.get(key) for key in projects.FIELDS}
    check_paths(root, values)
    if any(values[key] for key in startup.FIELDS):
        resolved = compose(values['robot'], values['sim'] or None, values['bench'], args.home)
        created = project_setup.save(root, {key: value or '' for key, value in values.items()},
                                     resolved.cfg, args.home, selected=selected)
        if new and args.robot and args.sim and not args.bench and 'tools/perception/cam_snap.py' in created:
            # Preserve the portable camera example created by the original command.
            sensors = project_setup.camera_sensors(resolved.cfg, keep_pattern=True)
            if sensors:
                write_camera_guide(root, sensors, resolved.cfg['machine']['backend']['ros_distro'], '# Camera workspace\n')
    else:
        project_setup.initialize(root)
        created = []
    return report(root, selected, created)


def report(root, selected, created):
    if selected:
        addon_cli.report(root, selected, created)
    print(f'Project ready in {root}. Run openrua there to start a session.')
    return 0


def export(args, dest):
    if args.include_simulator and (args.robot, args.sim) != ('panda', 'robosuite'):
        raise UsageError('The simulator preview requires --robot panda --sim robosuite.')
    resolved = compose(args.robot, args.sim, home=args.home)
    backend = resolved.cfg['machine']['backend']
    if args.include_discovery and backend['kind'] != 'real':
        raise UsageError('Use --include-discovery with a real robot configuration.')
    sensors = project_setup.camera_sensors(resolved.cfg)
    if not sensors:
        raise UsageError('This configuration has no cameras.', hint='Choose a robot with a camera.')
    dest.mkdir()
    guide = '# Camera workspace\n'
    if args.include_simulator:
        portable.add_simulator(dest, resolved)
        guide = (portable.TEMPLATES / 'simulation.md').read_text()
    if args.include_discovery:
        portable.add_discovery(dest, backend)
        guide += '\n' + (portable.TEMPLATES / 'discovery.md').read_text()
    addons.copy(dest, ('camera',), portable=True)
    (dest / 'AGENTS.md').write_text(
        'Read README.md and machine.yaml first. Use the intended ROS graph. '
        'The camera tools only observe. Leave existing drivers running.\n\n' + project.WORKFLOW)
    project_setup.instruction_files(dest)
    write_camera_guide(dest, sensors, backend['ros_distro'], guide)
    print(f'Camera workspace created in {dest}. Open README.md to check the connection and save a frame.')
    return 0


def write_camera_guide(dest, sensors, distro, guide):
    with (dest / 'machine.yaml').open('x') as stream:
        stream.write(
            '# Camera configuration at initialization. Verify topics on the current graph.\n'
            + yaml.safe_dump({'sensors': sensors}, sort_keys=False))
    named = [s['name'] for s in sensors if s['kind'] == 'camera']
    check = """Check all named streams at once.

```sh
python3 tools/perception/check_cameras.py --timeout 10
```""" if named else 'Use a camera name from a live topic in place of `<name>`.'
    example = named[0] if named and named[0].isidentifier() else 'NAME'
    with (dest / 'README.md').open('x') as stream:
        stream.write(f"""{guide}
## Camera tools in a ROS shell

Use this folder in your editor or open it with your coding agent. Start in
a ROS 2 {distro.capitalize()} shell with rclpy, sensor_msgs, cv_bridge,
OpenCV, NumPy and PyYAML. Confirm the ROS domain and discovery settings
with the operator. These tools read an existing graph. They do not start
drivers or install OpenRUA.

Check the topics in machine.yaml against `ros2 topic list --no-daemon`.
{check}

Save a fresh frame using a camera name or an absolute image topic.
Choose a new output path for each observation you want to keep.

```sh
python3 tools/perception/cam_snap.py {example} observations/next/color.png
```

For depth, pass a camera name and add `--depth`. The PNG shows relative
depth. The adjacent NumPy file preserves the original values and units.
Keep machine.yaml up to date when a camera changes. Changes here do not
alter the original robot configuration.
""")
