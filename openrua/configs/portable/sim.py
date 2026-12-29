"""Manage this project's isolated Panda simulation with Docker Compose."""

import argparse
import hashlib
import os
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['build', 'up', 'status', 'logs', 'run', 'down'])
    parser.add_argument('command', nargs=argparse.REMAINDER, help='command to execute with run')
    args = parser.parse_args()
    if bool(args.command) != (args.action == 'run'):
        parser.error('Only run takes a command, for example run ros2 topic list --no-daemon')
    root = Path(__file__).resolve().parent
    project = 'panda-' + hashlib.sha256(os.fsencode(root)).hexdigest()[:16]
    compose = ['docker', 'compose', '-f', str(root / 'compose.yaml'), '-p', project, '--profile', 'tools']
    command = {
        'build': ['build'],
        'up': ['up', '-d', '--wait', '--wait-timeout', '180', 'simulator'],
        'status': ['ps', '-a'],
        'logs': ['logs', '--tail', '50', 'simulator'],
        'run': ['run', '--rm', '--no-deps', '-T', 'camera', *args.command],
        'down': ['down'],
    }[args.action]
    env = dict(os.environ, PROJECT_USER=f'{os.getuid()}:{os.getgid()}')
    result = subprocess.run(compose + command, cwd=root, env=env)
    if result.returncode and args.action == 'up':
        print('Check python3 sim.py logs and use python3 sim.py down to clean up.')
    return result.returncode


if __name__ == '__main__':
    raise SystemExit(main())
