"""``openrua probe``: read a real robot's graph and print a profile draft."""

from __future__ import annotations

import subprocess
import tempfile
import uuid
from pathlib import Path

from openrua.cli import state
from openrua.config import load_yaml
from openrua.errors import UnavailableError, UsageError
from openrua.robot.real.probe import draft_profile, read_graph
from openrua.runner.bringup import sandbox_reachability
from openrua.sandbox.down import down as sandbox_down
from openrua.config.schema import sandbox_image
from openrua.sandbox.up import up as sandbox_up


def _discovery(args) -> dict:
    given = [k for k in ("host", "static_peers", "discovery_server") if getattr(args, k)]
    if len(given) != 1:
        raise UsageError("say how to reach the graph: exactly one of --host, "
                         "--static-peers, --discovery-server")
    if args.host:
        return {"network": "host"}
    if args.static_peers:
        return {"static_peers": [p.strip() for p in args.static_peers.split(",") if p.strip()]}
    return {"discovery_server": args.discovery_server}


def _exec_in(sandbox: str):
    def diagnostic(*parts: str | bytes | None) -> str:
        return "\n".join(
            (part.decode(errors="replace") if isinstance(part, bytes) else part).strip()
            for part in parts if part
        )

    def run(cmd: str) -> str:
        hint = ("Run `docker info`, check the robot's ROS domain and discovery settings, "
                "then rerun the original `openrua probe` command.")
        try:
            result = subprocess.run(
                ["docker", "exec", sandbox, "bash", "-c", cmd],
                capture_output=True, text=True, timeout=120)
        except subprocess.TimeoutExpired as exc:
            raise UnavailableError(
                f"probe command timed out after {exc.timeout}s: {cmd}\n"
                + diagnostic(exc.stdout, exc.stderr), hint=hint) from exc
        if result.returncode:
            raise UnavailableError(
                f"probe command failed (exit {result.returncode}): {cmd}\n"
                + diagnostic(result.stdout, result.stderr), hint=hint)
        return result.stdout
    return run


def run(args) -> int:
    if args.name:
        st = state.load(args.name, args.home)
        directory = Path(st['run_directory']) if st.get('run_directory') else Path(st['workspace']).parent
        configuration = directory / 'config.yaml'
        if not configuration.is_file():
            raise UnavailableError('the running robot has no saved connection configuration',
                                   hint='use the project connection check, or run openrua probe with explicit discovery settings')
        backend = load_yaml(configuration)['machine']['backend']
        if backend['kind'] != 'real':
            raise UsageError('probe drafts profiles for real robot connections',
                             hint='choose a running real robot with --name')
        print(draft_profile(read_graph(_exec_in(st["sandbox"])),
                            backend['discovery'], ros_distro=backend['ros_distro']), end="")
        return 0
    discovery = _discovery(args)
    backend = {"kind": "real", "discovery": discovery, "ros_distro": args.distro}
    reach = sandbox_reachability(backend, "host", "probe", "none")
    name = f"openrua-probe-{uuid.uuid4().hex[:6]}"
    with tempfile.TemporaryDirectory(prefix="openrua-probe-") as tmp:
        cid = sandbox_up({"machine": {"workspace_template": None}}, Path(tmp) / "ws",
                         image=args.image or sandbox_image(args.distro), ros_domain=args.ros_domain,
                         name=name, seed_workspace=False, **reach)
        try:
            print(draft_profile(read_graph(_exec_in(cid)), discovery,
                                ros_distro=args.distro), end="")
        finally:
            sandbox_down(cid)
    return 0


def add_parser(sub) -> None:
    p = sub.add_parser("probe", help="draft a robot profile from a live ROS 2 graph",
                       description="Start a throwaway sandbox that can see the robot's "
                       "graph (or reuse a live robot's), read its topics, actions, "
                       "services and /robot_description, and print a profile draft "
                       "with TODO on what only you know. Redirect it to a file and edit.")
    p.add_argument("--host", action="store_true", help="the graph is on the host network")
    p.add_argument("--static-peers", default=None, metavar="ADDR[,ADDR]",
                   help="reach the graph through these unicast peers")
    p.add_argument("--discovery-server", default=None, metavar="HOST:PORT",
                   help="reach the graph through a Fast DDS discovery server")
    p.add_argument("--ros-domain", type=int, default=0, help="ROS_DOMAIN_ID of the graph")
    p.add_argument("--distro", default="jazzy",
                   help="the robot's ROS 2 distro: jazzy | humble (picks the sandbox image)")
    p.add_argument("--image", default=None,
                   help="sandbox image to probe from (default: openrua-sandbox-<distro>)")
    p.add_argument("--name", default=None,
                   help="probe from a robot already up under this handle instead")
    p.set_defaults(fn=run)
