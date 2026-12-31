"""Prepare missing images for an explicit new-session selection."""
from __future__ import annotations

import fcntl
import hashlib
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys

from openrua import agents, config, proxy
from openrua.config import paths
from openrua.config.inputs import project_image_key
from openrua.config.schema import sandbox_image, sim_image
from openrua.cli.agent_settings import resolve
from openrua.errors import UnavailableError
from openrua.sandbox.check import cli_ready


def image_exists(image: str) -> bool:
    return subprocess.run(['docker', 'image', 'inspect', image],
                          capture_output=True, timeout=30).returncode == 0


def simulator_build(composed, benchmark: str | None = None) -> list[str]:
    """Build the exact simulator or benchmark selected by the project."""
    if composed.benchmark:
        return ['build', '--bench', benchmark or composed.source]
    return ['build', '--sim', composed.simulator]


def image_commands(composed, benchmark: str | None = None,
                   limits: dict | None = None) -> list[tuple[str, list[str]]]:
    """``(image, openrua build arguments)`` for every image this selection
    runs: the simulator's, or a real robot's driver images; the sandbox
    (a real robot's own when it installs packages into it); the proxy
    only when ``limits`` keep the agent to its model service."""
    backend = composed.cfg['machine']['backend']
    selected = composed.cfg['agent']
    agent = paths.agent_spec(selected['name'], version=selected.get('version'))
    commands = []
    if backend['kind'] == 'sim':
        commands.append((backend['image'], simulator_build(composed, benchmark)))
    robot_file = None
    if backend['kind'] == 'real' and (backend.get('build') or backend.get('sandbox_install')):
        robot_file = str(paths.find('robots', composed.robot).resolve())
    for image in backend.get('build') or {}:
        commands.append((image, ['build', 'driver', '--robot', robot_file, '--image', image]))
    if backend.get('sandbox_install'):
        commands.append((backend['sandbox_image'], ['build', 'sandbox', '--robot', robot_file,
                                                    '--agent', agent]))
    else:
        commands.append((backend['sandbox_image'], ['build', 'sandbox', '--distro', backend['ros_distro'],
                                                    '--tag', backend['sandbox_image'], '--agent', agent]))
    if (limits or {}).get('internet') == 'model-only':
        commands.append((proxy.IMAGE, ['build', 'proxy']))
    return commands


def prepare(home: Path, values: dict, progress=print, limits: dict | None = None,
            *, environment_only: bool = False) -> None:
    """Build only missing images, with streamed output and retained failure logs.
    ``limits`` are the session's (a proxy image only when it needs one)."""
    composed = config.compose(values['robot'], values['sim'], values['bench'], home,
                              agent=values['agent'] or None, model=values['model'] or None)
    selected = composed.cfg['agent']
    adapter = agents.get(selected['name'], home, version=selected.get('version'))
    prepare_resolved(home, composed, adapter, values['bench'], progress, limits, environment_only=environment_only)


def prepare_resolved(home, composed, adapter, benchmark, progress, limits=None, *, environment_only=False):
    """Prepare the images for the same selection that passed the launch checks."""
    backend = composed.cfg['machine']['backend']
    image = backend['sandbox_image']
    commands = image_commands(composed, benchmark, limits)
    if environment_only:
        commands = [(name, argv) for name, argv in commands if name in {image, proxy.IMAGE}]
    simulator = composed if not environment_only and backend['kind'] == 'sim' else None
    _prepare_images(home, commands, progress, {image: _agent_probe(adapter)}, simulator=simulator)


def _reuse_simulator(composed, image: str) -> bool:
    """Keep an earlier build only when the project and image labels agree."""
    from openrua.robot.sim.build import matching_images

    if not composed.install:
        return False
    source = config.image_source(composed.simulator, composed.source if composed.benchmark else None)
    if image != sim_image(project_image_key(source.stem, composed.install)):
        return False

    try:
        for previous, version, tags in matching_images(composed.install, source.stem):
            key = project_image_key(source.stem, composed.install, version=version)
            if sim_image(key) + ":latest" in tags:
                subprocess.run(["docker", "image", "tag", previous, image],
                               capture_output=True, text=True, timeout=30, check=True)
                return True
    except (subprocess.SubprocessError, OSError, ValueError) as exc:
        raise UnavailableError(f"Cannot reuse the simulator image. {getattr(exc, 'stderr', '') or exc}",
                               hint="Check docker image ls and retry startup.") from exc
    return False


def prepare_connect(home: Path, agent: str | None = None, distro: str = 'jazzy',
                    progress=print) -> None:
    """Prepare the connecting terminal before a robot configuration exists."""
    prepare_terminal(home, agent, distro, sandbox_image(distro), progress)


def prepare_terminal(home, agent, distro, image, progress=print):
    """Install a native CLI using the selected environment's sandbox image."""
    adapter, selected = resolve(home, agent)
    requested = paths.agent_spec(selected['name'], version=adapter.version)
    _prepare_images(home, [(image, ['build', 'sandbox', '--distro', distro,
                                  '--tag', image, '--agent', requested])], progress,
                    {image: _agent_probe(adapter)})


def prepare_agent(home: Path, agent: str | None = None, progress=print) -> str:
    """Prepare the selected CLI without resolving or installing a robot."""
    from openrua.cli import agent_images
    from openrua.cli.commands.build import agent_image
    adapter, selected = resolve(home, agent)
    check = adapter.installation_check()
    probe = check[1] if check else _agent_probe(adapter)
    progress('[prepare] Checking agent tools')
    existing = agent_images.find(adapter, probe)
    if existing:
        return existing
    image = agent_image(adapter)
    requested = paths.agent_spec(selected['name'], version=adapter.version)
    _prepare_images(home, [(image, ['build', 'agent', '--agent', requested, '--tag', image])],
                    progress, {image: probe}, retain_tools=False)
    return image


def _agent_probe(adapter) -> str | None:
    check = adapter.sandbox_cli_check()
    return check[1] if check else adapter.version_probe() or (
        'command -v ' + shlex.quote(adapter.binary) if adapter.binary else None)


def _ready(image: str, probe: str | None) -> bool:
    if not image_exists(image):
        return False
    if probe is None:
        return True
    return cli_ready(image, probe)


def _prepare_images(home: Path, commands: list[tuple[str, list[str]]], progress,
                    probes: dict[str, str | None] | None = None, *,
                    retain_tools: bool = True, simulator=None) -> None:
    """Share image locks, build output and failure logs across startup paths."""
    progress('[prepare] Checking Docker')
    try:
        check = subprocess.run(['docker', 'info', '--format', '{{.ServerVersion}}'],
                               capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise UnavailableError(f'Cannot access Docker: {exc}', hint='start Docker and retry startup') from exc
    if check.returncode:
        raise UnavailableError(check.stderr.strip() or 'Docker is unavailable',
                               hint='restore Docker access and retry startup')
    directory = paths.home(home) / 'preparation'
    directory.mkdir(parents=True, exist_ok=True)
    for image, command in commands:
        key = hashlib.sha256(image.encode()).hexdigest()[:16]
        with (directory / f'{key}.lock').open('a') as lock:
            # Another frontend may already be preparing the same image.
            progress('[prepare] Checking the environment')
            progress(f'Checking {image}...')
            fcntl.flock(lock, fcntl.LOCK_EX)
            probe = (probes or {}).get(image)
            if _ready(image, probe):
                progress(f'Reusing {image}')
                continue
            if simulator and image == simulator.cfg['machine']['backend']['image'] and _reuse_simulator(simulator, image):
                progress(f'Reusing a matching local image for {image}')
                continue
            log = directory / f'{key}.log'
            if retain_tools and probe is not None and image_exists(image):
                command = [*command, '--base-image', image]
                progress(f'Keeping the existing tools and runtime settings in {image}.')
            progress(f'Building {image}. First-time downloads may be large. Log: {log}')
            progress('[prepare] Preparing agent tools' if image in (probes or {})
                     else '[prepare] Preparing the robot environment')
            argv = [sys.executable, '-m', 'openrua', '--home', str(home), *command]
            with open(log, 'w', opener=lambda p, f: os.open(p, f, 0o600)) as stream:
                process = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                           stdin=subprocess.DEVNULL, text=True, bufsize=1,
                                           start_new_session=True)
                try:
                    for line in process.stdout:
                        stream.write(line)
                        stream.flush()
                        progress(line.rstrip())
                    code = process.wait()
                except BaseException as interrupted:
                    # The build command owns Docker children too. Interrupt
                    # its whole group and wait before returning to the menu.
                    try:
                        os.killpg(process.pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    forced = False
                    try:
                        # A native check can need up to 30 seconds to remove
                        # its container; keep the owner alive for that cleanup.
                        remaining, _ = process.communicate(timeout=35)
                    except (subprocess.TimeoutExpired, KeyboardInterrupt):
                        forced = True
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        remaining, _ = process.communicate()
                    if remaining:
                        stream.write(remaining)
                        stream.flush()
                    if forced or process.returncode not in (0, 130, -signal.SIGINT):
                        detail = (remaining or '').strip()[-2000:]
                        raise UnavailableError(
                            f'Could not confirm that preparation stopped cleanly. {detail}'.strip(),
                            hint=f'inspect {log} and Docker before retrying') from interrupted
                    raise
                finally:
                    process.stdout.close()
            if code or not _ready(image, probe):
                hint = f'inspect {log}, then retry startup; completed images are reused'
                with log.open('rb') as stream:
                    stream.seek(0, 2)
                    stream.seek(max(0, stream.tell() - 8192))
                    tail = stream.read().decode(errors='replace')
                if 'cachemounts' in tail and 'no such file or directory' in tail:
                    hint = ('Docker reports a missing BuildKit working directory. Inspect docker info, '
                            'docker buildx ls and the data-root mount. Check docker ps before restarting '
                            'Docker to reinitialize the builder, then retry startup. '
                            'https://github.com/terminalworld/OpenRUA/blob/main/docs/connect.md')
                raise UnavailableError(f'Could not prepare {image}; build exit status {code}. Log: {log}',
                                       hint=hint)
            progress(f'Prepared {image}')
            progress('[prepare] Environment ready')
