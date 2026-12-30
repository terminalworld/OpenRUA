"""The bridge process: environment + ROS 2 surface + control line, one process.

``openrua-bridge --config <resolved yaml> --task-suite <name> --task-id
<n>`` (or ``python -m openrua.robot.sim.bridge.main``) is the simulated
robot container's entry command, started by ``robot.sim.up``. Pure
wiring: every piece of logic lives in the sibling packages; this file
creates them and passes them to each other.

The config arrives already resolved to this trial's suite view; nothing
here imports any other part of openrua, so the bridge package can be
installed on its own inside the container.

Runs inside the container (imports rclpy); host-side code never imports
``openrua.robot.sim.bridge``.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys
import threading
import time


def recording(cfg: dict, directory: str | None, cameras: str | None,
              every: int = 1, size: str | None = None):
    """The monitor's Recording from the arguments, or None. Camera names
    come from the flag, else the profile's ``cameras.record``; the
    resolution is ``size`` (WxH), else the profile's; ``every`` is the
    step stride."""
    if not directory:
        return None
    from .rpc import Recording

    cam_cfg = cfg.get("machine", {}).get("cameras", {})
    names = ([c.strip() for c in cameras.split(",") if c.strip()] if cameras
             else list(cam_cfg.get("record") or []))
    if not names:
        raise ValueError("--record needs camera names: pass --record-cameras "
                         "or set machine.cameras.record in the robot profile")
    w, h = size.lower().split("x") if size else cam_cfg.get("resolution", [640, 480])
    return Recording(directory, [(n, int(w), int(h)) for n in names], every=every)


def start_moveit(sim, log: Path):
    """Keep serving sensor jobs until the launch process reports readiness."""
    launch = Path(__file__).resolve().parent / "ros" / "launch" / "moveit.launch.py"
    with log.open("w") as output:
        proc = subprocess.Popen(["ros2", "launch", str(launch)], stdout=output, stderr=subprocess.STDOUT)
    deadline = time.monotonic() + 120
    try:
        with log.open(errors="replace") as stream:
            pending = ""
            while True:
                status = proc.poll()
                if status is not None:
                    raise RuntimeError(f"MoveIt exited during startup (status {status}). See {log}")
                # A cached service list can miss a newly launched move_group.
                pending += stream.read()
                if "initialization complete" in pending:
                    return proc
                pending = pending.rsplit("\n", 1)[-1]
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"move_group did not become ready. See {log}")
                sim.run_pending(timeout=0.1)
    except BaseException:
        if proc.poll() is None:
            proc.terminate()
        raise


def main() -> None:
    # Reserve the real stdout for the control channel, then route fd 1 to
    # stderr; simulator libraries print to stdout (LIBERO does) and would
    # otherwise pollute the JSON channel; dup2 catches C-level prints too.
    import os

    ctl_out = os.fdopen(os.dup(1), "w")
    os.dup2(2, 1)
    sys.stdout = sys.stderr

    import rclpy
    import yaml
    from rclpy.executors import MultiThreadedExecutor

    from . import engines, environments
    from .environments.worker import Worker
    from .ros.cancel import MotionCanceler
    from .ros.node import GraphNode
    from .rpc import ControlChannel, Monitor, Recording

    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--ready-file", help="create a readiness marker on a fresh container tmpfs")
    ap.add_argument("--task-suite", required=True)
    ap.add_argument("--task-id", type=int, required=True)
    ap.add_argument("--moveit-log", default="/tmp/moveit.log",
                    help="host-visible path for the planning stack's log "
                    "(a mid-trial move_group death must be diagnosable "
                    "afterwards)")
    ap.add_argument("--record", default=None, metavar="DIR",
                    help="write every sim step's camera frames under DIR "
                    "(off when absent)")
    ap.add_argument("--record-cameras", default=None,
                    help="comma-separated camera names for --record "
                    "(default: the config's machine.cameras.record)")
    ap.add_argument("--record-every", type=int, default=1, metavar="N",
                    help="record one sim step in N (default 1: every step)")
    ap.add_argument("--record-size", default=None, metavar="WxH",
                    help="frame size for --record (default: the config's "
                    "machine.cameras.resolution). Rendering only: the graph's "
                    "cameras keep their resolution")
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    if cfg.get("protocol", {}).get("clock", {}).get("mode", "paused") != "paused":
        raise NotImplementedError("free-running clock is the sub-experiment switch")

    # The main thread creates the env (and its EGL context) and becomes the
    # single sim-owner thread; everything else submits jobs to it.
    sim = Worker()
    loader = environments.load(cfg["task"]["loader"])
    env, task_ctx = loader.create(cfg, args.task_suite, args.task_id)
    env.reset()
    sim.bind_current_thread()
    # The engine is the bridge's only view of the world from here on:
    # the graph and the control line read joints, poses and cameras
    # through it and never name a physics engine themselves.
    engine_spec = cfg["machine"].get("backend", {}).get("simulator", {}).get("engine")
    if not engine_spec:
        raise ValueError("resolved config names no engine (machine.backend.simulator."
                         "engine): the simulator file needs an entry_point line; a "
                         "config written before 0.0.3 must be composed again")
    engine = engines.bind(engine_spec, env, cfg)

    rclpy.init()
    node = GraphNode(engine, cfg, sim)
    # The graph re-aligns itself whenever the world is restored under it;
    # simulation only fires the slot, this wiring is the whole coupling.
    arms = cfg["machine"].get("arms") or [{}]
    monitor = Monitor(env, task_ctx, loader, engine, sim, on_reset=node.refresh,
                      record=recording(cfg, args.record, args.record_cameras,
                                       args.record_every, args.record_size),
                      hand_body=arms[0].get("hand_body"))

    stop = {"flag": False}

    def _shutdown(_req: dict) -> dict:
        stop["flag"] = True
        return {}

    node.sensors.publish()

    # ROS spins on background threads; the main thread stays the sim owner
    # and executes the job queue.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # The robot starts complete: the planning stack is the robot's own
    # software, brought up here. The readiness wait services the sim
    # job queue so sensor timers keep flowing meanwhile; the host's
    # first question waits until the whole robot answers.
    moveit_proc = None
    if cfg.get("machine", {}).get("planning", {}).get("moveit"):
        moveit_proc = start_moveit(sim, Path(args.moveit_log))

    # The line opens ONLY when the whole robot stands (env + graph +
    # planning stack): the caller's first answered question is the
    # completeness signal, and the preflight can never race a
    # still-warming MoveIt.
    ControlChannel(
        {**monitor.handlers(), "shutdown": _shutdown, "cancel_motion": MotionCanceler(node)},
        on_eof=lambda: stop.update(flag=True),
        out=ctl_out,
    ).start()
    if args.ready_file:
        with open(args.ready_file, "x"):
            pass
    print("robot ready", file=sys.stderr, flush=True)
    try:
        while rclpy.ok() and not stop["flag"]:
            sim.run_pending(timeout=0.1)
    finally:
        if moveit_proc is not None:
            moveit_proc.terminate()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        env.close()


if __name__ == "__main__":
    main()
