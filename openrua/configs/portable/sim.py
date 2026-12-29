"""Manage this project's isolated Panda simulation with Docker Compose."""

import argparse
import hashlib
import json
import os
import sys
from pathlib import Path
import subprocess


def running(project, root):
    """Refuse a Compose name reused by a different directory or service."""
    labels = ('com.docker.compose.project.working_dir', 'com.docker.compose.service')
    fields = ['{{json (.Label "' + key + '")}}' for key in labels]
    result = subprocess.run(
        ['docker', 'ps', '-a', '--filter', f'label=com.docker.compose.project={project}',
         '--format', '[' + ','.join([*fields, '{{json .State}}']) + ']'],
        check=True, text=True, stdout=subprocess.PIPE)
    active = False
    for line in result.stdout.splitlines():
        directory, service, state = json.loads(line)
        if directory != str(root) or service not in ('simulator', 'camera'):
            raise RuntimeError(f'Cannot verify ownership of {project}. Inspect its containers with '
                               f'docker ps -a --filter label=com.docker.compose.project={project}')
        if service == 'simulator' and state == 'running':
            active = True
    return active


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
    try:
        active = running(project, root)
        if args.action == 'run' and not active:
            print('The simulator is stopped. Start it with python3 sim.py up.', file=sys.stderr)
            return 1
        result = subprocess.run(compose + command, cwd=root, env=env)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(exc, file=sys.stderr)
        return 1
    if result.returncode and args.action == 'up':
        print('Check python3 sim.py logs and use python3 sim.py down to clean up.')
    return result.returncode


if __name__ == '__main__':
    raise SystemExit(main())
