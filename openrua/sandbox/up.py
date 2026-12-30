"""Verb ``up``: a reachable machine + its config -> one live sandbox.

    python3 -m openrua.sandbox.up --config <config.yaml> \
        --workspace <dir> [--task-suite S] [--image openrua-sandbox-jazzy] \
        [--network host|<docker-net>] [--static-peer <hostname>] \
        [--ros-domain N] [--internet none|proxy:<url>|open] [--join <docker-net> ...] \
        [--name <container>] [--mount SRC:DST ...] [--env K=V ...]

Internet access (default ``none``): ``none`` pairs with a network that
has no internet route; ``proxy:<url>`` sets HTTPS_PROXY/HTTP_PROXY at
creation so everyone in the container (person or agent) goes through
the whitelist proxy; ``open`` pairs with a routed network: the given
one, or one more named with ``--join`` (a sandbox on an internal network
joins a routed one after creation). Isolation is enforced by the network
(docker --internal); this flag sets the one route out and keeps the
intent explicit.

Value output: the container name (one line). File output: the seeded
workspace under --workspace. State output: a running container attached
to the given network/domain with /workspace mounted; a person enters it
with ``docker exec -it <name> bash``; launching an agent in it is the
agents package's job.

--mount/--env are generic creation-time slots (docker mounts exist only
at container creation); the package does not interpret their values.
``up`` never builds images: a missing image is an instructive error.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import uuid
from pathlib import Path

import yaml

from openrua import containers
from openrua.sandbox import SandboxError

from . import workspace as _workspace

def load(config: Path) -> dict:
    """The resolved config file as a dict, with instructive errors."""
    config = Path(config)
    if not config.is_file():
        raise SandboxError(f"config not found: {config}")
    try:
        cfg = yaml.safe_load(config.read_text())
    except yaml.YAMLError as e:
        raise SandboxError(f"config is not valid yaml: {config}: {e}")
    if not isinstance(cfg, dict):
        raise SandboxError(f"config is empty or not a mapping: {config}")
    return cfg


def write_peers(name: str, peers_xml: str) -> None:
    """(Re)write the sandbox's DDS peers profile; each ros2 process
    started in it afterwards reads the new one."""
    w = subprocess.run(["docker", "exec", "-i", name, "sh", "-c", "cat > /tmp/fastdds-peers.xml"],
                       input=peers_xml, text=True, capture_output=True)
    if w.returncode != 0:
        raise SandboxError(_death_report(name, "peers-profile write failed"))


def up(cfg: dict, workspace: Path, *, image: str, network: str = "host",
       static_peer: str | None = None, ros_domain: int = 0,
       internet: str = "none", name: str | None = None,
       mounts: tuple[str, ...] = (), env: tuple[str, ...] = (),
       run_args: tuple[str, ...] = (), networks: tuple[str, ...] = (),
       seed_workspace: bool = True, peers_xml: str | None = None,
       preserve_permissions: bool = False) -> str:
    """Create the live sandbox; returns its container ID.

    ``cfg`` is the resolved config (it seeds the workspace); everything
    about the container itself arrives as a parameter. Give every
    container a fresh workspace dir: seeding merges into an existing
    dir, and stale files from a previous session would leak into the
    new one.
    """
    # `--network` is the robot's net (DDS reachability); `--internet`
    # is the outside world. Orthogonal.
    if internet != "none" and not (internet == "open"
                                   or internet.startswith("proxy:")):
        raise SandboxError(
            f"--internet must be none, open, or proxy:<url> (got {internet!r})")
    proxy_env: list[str] = []
    if internet.startswith("proxy:"):
        url = internet.split(":", 1)[1]
        if not url:
            raise SandboxError("--internet proxy: needs a url "
                              "(e.g. proxy:http://openrua-proxy:8888)")
        # Set at creation: a person entering the sandbox has the same
        # network access as an agent.
        proxy_env = ["-e", f"HTTPS_PROXY={url}", "-e", f"HTTP_PROXY={url}"]
    try:
        inspection = subprocess.run(["docker", "image", "inspect", "--format", "{{.Id}}", image],
                                    capture_output=True, text=True, timeout=30)
    except FileNotFoundError as exc:
        raise SandboxError("Cannot inspect the sandbox image: docker was not found on PATH.",
                           hint="Install Docker or configure Podman to provide the docker command.") from exc
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise SandboxError(f"Could not inspect sandbox image {image!r}. {exc}") from exc
    if inspection.returncode:
        reason = inspection.stderr.strip()
        hint = "Run openrua build sandbox --help for build options." if "No such image" in reason else "Check docker info."
        raise SandboxError(f"Could not inspect sandbox image {image!r}. {reason}", hint=hint)
    name = name or f"sandbox-{uuid.uuid4().hex[:8]}"

    ws = Path(workspace).resolve()
    if seed_workspace:
        _workspace.seed(cfg, ws)
    # else: mount the dir AS-IS (replaying an archived workspace, custom
    # content); the caller owns what is inside.
    ws.mkdir(parents=True, exist_ok=True)  # no-template configs
    if not preserve_permissions:
        ws.chmod(0o777)  # container's non-root uid must be able to write

    if static_peer and not peers_xml:
        raise SandboxError(
            "static_peer needs the rendered peers profile too; the "
            "runner renders it (bringup.peers_profile) and "
            "passes peers_xml")
    peer_env = ["-e", f"ROS_DOMAIN_ID={ros_domain}"]
    if static_peer:
        # Multicast-less networks (docker internal nets) need a unicast
        # bootstrap peer.
        peer_env += ["-e", f"ROS_STATIC_PEERS={static_peer}"]
    if peers_xml:
        # The DDS profile, written after start (see below).
        peer_env += ["-e", "FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds-peers.xml"]
    extra = []
    for m in mounts:
        extra += ["-v", m]
    for e in env:
        extra += ["-e", e]

    # run_args: this machine's own flags for the sandbox container
    # (rootless podman's --userns=keep-id), passed through as written.
    try:
        containers.check_run_args(run_args)
    except ValueError as exc:
        raise SandboxError(str(exc)) from exc
    extra += list(run_args)

    try:
        cid = containers.create(["docker", "create", "-i", "--tty", "--name", name, "--network", network,
                                 *peer_env, *proxy_env, "-v", f"{ws}:/workspace", *extra, image, "bash"])
    except RuntimeError as exc:
        raise SandboxError(f"docker create failed for {name!r}: {exc}") from exc
    try:
        started = subprocess.run(["docker", "start", cid], capture_output=True, text=True)
        if started.returncode:
            raise SandboxError(f"docker start failed for {name!r}: {started.stderr.strip()}")
        for joined in networks:
            j = subprocess.run(["docker", "network", "connect", joined, cid],
                               capture_output=True, text=True)
            if j.returncode:
                raise SandboxError(f"could not join network {joined!r}: {j.stderr.strip()}")
        if peers_xml:
            write_peers(cid, peers_xml)
        alive = subprocess.run(["docker", "ps", "-q", "--filter", f"id={cid}"],
                               capture_output=True, text=True)
        if alive.returncode or not alive.stdout.strip():
            raise SandboxError(_death_report(cid, "exited at creation. Check docker logs"))
        if preserve_permissions:
            writable = subprocess.run(["docker", "exec", "-u", "robot", cid, "test", "-w", "/workspace"],
                                      capture_output=True, text=True)
            if writable.returncode:
                raise SandboxError(_death_report(cid, "robot user cannot write the project directory. "
                                "Rebuild the sandbox for this host user with openrua build sandbox, "
                                "or choose a directory that user can write"))
        return cid
    except BaseException:
        containers.remove(cid)
        raise


def _death_report(name: str, what: str) -> str:
    """Read the last log lines. The resource owner handles cleanup."""
    logs = subprocess.run(["docker", "logs", "--tail", "20", name],
                          capture_output=True, text=True)
    cry = (logs.stdout + logs.stderr).strip()[-1000:]
    return f"sandbox {name!r} {what}" + (f"; last output:\n{cry}" if cry else "")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config", required=True, type=Path,
                    help="resolved config yaml (the trial's suite view; "
                    "for hand runs without suite overrides the raw config "
                    "is identical)")
    ap.add_argument("--workspace", required=True, type=Path,
                    help="host dir to seed and mount at /workspace")
    ap.add_argument("--image", default=None,
                    help="sandbox image (default: the config's machine.backend.sandbox_image)")
    ap.add_argument("--network", default="host",
                    help="'host' (real machine, multicast) or a docker "
                    "network name")
    ap.add_argument("--static-peer", default=None,
                    help="unicast bootstrap peer hostname for "
                    "multicast-less networks")
    ap.add_argument("--ros-domain", type=int, default=0)
    ap.add_argument("--internet", default="none",
                    help="outside-world access: none (default) | "
                    "proxy:<url> (whitelist proxy, set at creation) | open")
    ap.add_argument("--join", action="append", default=[], metavar="NETWORK",
                    help="a further docker network to join after creation "
                    "(repeatable); a routed one gives an internal-network "
                    "sandbox the internet")
    ap.add_argument("--name", default=None,
                    help="container name (default: sandbox-<hex8>); an "
                    "existing container is left alone")
    ap.add_argument("--mount", action="append", default=[],
                    metavar="SRC:DST", help="generic creation-time mount "
                    "(repeatable; the package does not interpret it)")
    ap.add_argument("--env", action="append", default=[], metavar="K=V",
                    help="generic creation-time env var (repeatable)")
    ap.add_argument("--no-seed", action="store_true",
                    help="mount the workspace dir as-is (no template "
                    "seeding; replay/custom workspaces)")
    args = ap.parse_args()
    try:
        cfg = load(args.config)
        image = args.image or cfg.get("machine", {}).get("backend", {}).get("sandbox_image")
        if not image:
            raise SandboxError("no sandbox image: pass --image or a resolved config "
                               "with machine.backend.sandbox_image")
        name = args.name or f"sandbox-{uuid.uuid4().hex[:8]}"
        up(cfg, args.workspace, image=image,
           run_args=tuple(cfg.get("sandbox", {}).get("run_args", [])),
           network=args.network, static_peer=args.static_peer,
           ros_domain=args.ros_domain, internet=args.internet,
           name=name, networks=tuple(args.join),
           mounts=tuple(args.mount), env=tuple(args.env),
           seed_workspace=not args.no_seed)
    except SandboxError as e:
        raise SystemExit(str(e))
    print(name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
