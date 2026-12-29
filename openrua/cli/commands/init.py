"""Create a separate, editable ROS camera workspace without starting a session."""

from importlib.metadata import distribution
from pathlib import Path
import shutil

import yaml

from openrua.cli import portable
from openrua.config import compose
from openrua.errors import UsageError
from openrua.runner import check_cameras
from openrua.sandbox import project, workspace


def add_parser(sub):
    parser = sub.add_parser('init', help='create a portable camera workspace in a new directory',
                            description='Copy the camera tools and topic declarations into a new '
                            'directory. No session, device access or driver startup is needed.')
    parser.add_argument('directory', type=Path, help='new directory to create')
    parser.add_argument('--robot', required=True, help='robot configuration file or simulated robot type')
    parser.add_argument('--sim', help='simulator for a robot type')
    parser.add_argument('--include-simulator', action='store_true',
                        help='include an isolated Docker Compose setup for --robot panda --sim robosuite')
    parser.add_argument('--include-discovery', action='store_true',
                        help='include private ROS discovery addresses for a real robot camera client')
    parser.set_defaults(fn=run)


def run(args):
    dest = args.directory.expanduser()
    if args.include_simulator and (args.robot, args.sim) != ('panda', 'robosuite'):
        raise UsageError('The simulator preview requires --robot panda --sim robosuite.')
    resolved = compose(args.robot, args.sim, home=args.home)
    cfg = resolved.cfg
    if args.include_discovery and cfg['machine']['backend']['kind'] != 'real':
        raise UsageError('Use --include-discovery with a real robot configuration.')
    cameras = cfg['machine']['cameras']
    if args.include_simulator and cameras.get('list') is None:
        # Use the scene's default recording views for the quick camera check.
        cameras = dict(cameras, list=cameras['record'])
    sensors = workspace.camera_entries(cameras)
    if not sensors:
        raise UsageError('This configuration has no cameras.', hint='Choose a robot with a camera.')
    if len({s.get('name') for s in sensors}) != len(sensors):
        raise UsageError('Give each camera a distinct name in the robot configuration.')
    try:
        dest.mkdir()
    except FileExistsError:
        raise UsageError(f'{dest} already exists. Choose a new directory to keep existing files intact.') from None
    except OSError as exc:
        raise UsageError(f'Cannot create the workspace: {exc}') from exc
    try:
        backend = cfg['machine']['backend']
        guide = '# Camera workspace\n'
        if args.include_simulator:
            portable.add_simulator(dest, resolved)
            guide = (portable.TEMPLATES / 'simulation.md').read_text()
        if args.include_discovery:
            portable.add_discovery(dest, backend)
            guide += '\n' + (portable.TEMPLATES / 'discovery.md').read_text()
        write_camera_project(dest, sensors, backend['ros_distro'], guide)
    except OSError as exc:
        raise UsageError(f'Incomplete workspace in {dest}: {exc}',
                         hint='Check the destination and retry in a new directory.') from exc
    print(f'Camera workspace created in {dest}. Open README.md to check the connection and save a frame.')
    return 0


def write_camera_project(dest, sensors, distro, guide):
    tools = dest / 'tools' / 'perception'
    tools.mkdir(parents=True)
    shutil.copyfile(Path(check_cameras.__file__), tools / 'check_cameras.py')
    shutil.copyfile(Path(workspace.__file__).parent / 'workspace/tools/perception/cam_snap.py',
                    tools / 'cam_snap.py')
    license_text = distribution('openrua').read_text('licenses/LICENSE')
    if license_text:
        (dest / 'OpenRUA-LICENSE').write_text(license_text)
    manifest = {'sensors': sensors}
    (dest / 'machine.yaml').write_text(
        '# Camera configuration at initialization. Verify topics on the current graph.\n'
        + yaml.safe_dump(manifest, sort_keys=False))
    (dest / 'AGENTS.md').write_text(
        'Read README.md and machine.yaml first. Use the intended ROS graph. '
        'The camera tools only observe. Leave existing drivers running.\n\n' + project.WORKFLOW)
    named = sensors[0]['kind'] == 'camera'
    check = """Check all named streams at once.

```sh
python3 tools/perception/check_cameras.py --timeout 10
```""" if named else 'Use a camera name from a live topic in place of `<name>`.'
    example = sensors[0]['name'] if named and sensors[0]['name'].isidentifier() else 'NAME'
    (dest / 'README.md').write_text(f"""{guide}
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
