"""Check that the simulator build stages a self-contained local bridge."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

from openrua.robot.sim import install


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path.cwd())
    args = parser.parse_args()
    dockerfile, files = install.render({'python': '3.12'}, 'package-check')
    source = args.source.resolve() / 'openrua/robot/sim/bridge'
    if files != {'bridge': source}:
        raise RuntimeError(f'Expected the bridge in {source}, got {files}')
    with tempfile.TemporaryDirectory(prefix='openrua-source-check-') as directory:
        root = Path(directory)
        install.context(dockerfile, files, root)
        target = root / 'openrua/robot/sim/bridge'
        target.parent.mkdir(parents=True)
        (root / 'bridge').rename(target)
        # Docker runs the module in this layout, without the host installation.
        subprocess.run([sys.executable, '-S', '-c',
                        'from openrua.robot.sim.bridge import main; print(main.__file__)'],
                       cwd=root, check=True, env={})


if __name__ == '__main__':
    main()
