"""The robot: the machine the agent operates, provided by a backend.

- ``base.py``   the contract: ``Handle`` (wait_ready, rpc, shutdown)
- ``sim/``      a simulated robot: image build, container up/down, the
                host-side client, and ``bridge/`` (the robot's own
                software, runs inside the container)
- ``real/``     a real robot: an optional launch command and a handle
                that waits for the ROS 2 graph

``up()`` and ``down()`` dispatch on ``backend["kind"]``. This package
uses shared errors and container primitives. Every value it
needs (the resolved config path, the simulator venv, the rendered peers
profile) arrives as a parameter.
"""

from __future__ import annotations

from pathlib import Path

from openrua.errors import ConfigError
from openrua.robot.base import Handle  # noqa: F401  re-exported
from openrua.robot.real.up import failed_checks, up as real_up
from openrua.robot.sim.down import down as sim_down
from openrua.robot.sim.up import up as sim_up

KINDS = ("sim", "real")


def service_owner(backend: dict) -> str:
    """Who starts and stops the simulator or driver behind this connection."""
    return "external" if backend["kind"] == "real" and not backend.get("launch") else "openrua"


def not_ready(backend: dict) -> list[dict]:
    """A real robot's startup checks that do not hold; empty for a robot
    without any, or a simulated one."""
    if backend.get("kind") != "real":
        return []
    return failed_checks(backend.get("startup_checks") or [], backend.get("cwd"))


def up(backend: dict, *, name: str, config_path: str, task_suite: str,
       task_id: int, log_path: Path, network: str | None = None,
       ros_domain: int = 0, static_peer: str | None = None,
       peers_xml: str | None = None, moveit_log: str | None = None,
       probe_argv: list[str] | None = None, record: str | None = None,
       record_cameras: tuple[str, ...] = (), record_every: int = 1,
       record_size: str | None = None, run_label: str | None = None) -> Handle:
    """Bring the robot up and return its handle (not yet waited for).

    ``probe_argv`` is the real backend's (a command that succeeds once
    the graph is visible). ``record`` names a directory for the
    simulated robot's camera frames; a real robot has no renderer and
    refuses it. The other keyword arguments apply to both."""
    kind = backend.get("kind")
    if record and kind != "sim":
        raise ConfigError("only a simulated robot can record camera frames "
                          f"(machine.backend.kind is {kind!r})")
    if kind == "sim":
        return sim_up(
            name=name, image=backend["image"],
            config_path=config_path, task_suite=task_suite, task_id=task_id,
            log_path=log_path, moveit_log=moveit_log, network=network,
            static_peer=static_peer, peers_xml=peers_xml, ros_domain=ros_domain,
            gpus=bool(backend.get("gpus", False)), resources=backend.get("resources"),
            record=record, record_cameras=record_cameras,
            record_every=record_every, record_size=record_size, run_label=run_label)
    if kind == "real":
        return real_up(name=name, launch=backend.get("launch"), log_path=log_path,
                       probe_argv=probe_argv, image=backend.get("image"), ros_domain=ros_domain,
                       cwd=backend.get("cwd"), run_label=run_label, stop_timeout_s=backend.get("stop_timeout_s", 30.0))
    raise ConfigError(f"machine.backend.kind must be one of {KINDS}, got {kind!r}")


def down(name: str, kind: str = "sim") -> None:
    """Force the robot down from outside, when its handle is gone or dead."""
    if kind == "sim":
        sim_down(name)
    elif kind == "real":
        raise ConfigError("a real robot must be stopped through its owning handle or session",
                          hint="use openrua down --name <session> while its up/run/serve owner is running")
    else:
        raise ConfigError(f"machine.backend.kind must be one of {KINDS}, got {kind!r}")
