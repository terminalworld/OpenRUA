"""``openrua bench``: a task set on a robot, one trial per (task, seed).

``openrua bench --config <benchmark> --run-id <label> --task-suite S
--task-ids 0,1 --seeds 0,1,2 --operator agent``
"""

from __future__ import annotations

import argparse
from copy import deepcopy
import math
import signal
import threading
from contextlib import contextmanager
from pathlib import Path

from openrua import agents, proxy
from openrua.config import (apply_suite_overrides, load_config, normalize_arms,
                            resolve_wall_clock_min)
from openrua.config import paths
from openrua.errors import UnavailableError, UsageError
from openrua.robot import not_ready
from openrua.robot.cameras import camera_topics
from openrua.runner import lock
from openrua.runner.limits import add_limit_options, limit_overrides
from openrua.runner.live import not_ready_hint, not_ready_message
from openrua.runner import record
from openrua.runner.operators import OPERATORS
from openrua.runner.trial import REAL_RECORD_FPS, run_trial, say as _say
from openrua.sandbox import project, workspace

# Benchmark data lands under the caller's working directory by default
# (--runs-root overrides); the package never writes into itself.
RUNS_ROOT = Path("runs")


def add_recording_options(ap: argparse.ArgumentParser) -> None:
    ap.add_argument(
        "--record-fps", type=float, default=None, metavar="FPS",
        help=f"requested frames per second per real robot camera (default: {REAL_RECORD_FPS:g}); "
             "actual capture depends on camera input and computer load",
    )
    ap.add_argument(
        "--record-wait", type=float, default=None, metavar="SECONDS",
        help="wait up to SECONDS for a saved frame from every selected camera "
             "before starting a real robot task (default: start without waiting)",
    )
    ap.add_argument(
        "--no-video", action="store_true",
        help="keep recorded frames without automatically exporting camera MP4s",
    )



def add_arguments(ap: argparse.ArgumentParser, include_home: bool = True) -> None:
    """The ``openrua bench`` arguments, on any parser (the cli passes its
    own subparser and supplies ``--home`` itself)."""
    ap.add_argument("--config", required=True,
                    help="benchmark config (benchmarks/<name>.yaml)")
    ap.add_argument("--robot", default=None,
                    help="robot (type or your robot's file) name or path; overrides the "
                    "config's robot: line")
    ap.add_argument("--sim", default=None,
                    help="simulator name or path; overrides the config's simulator: line")
    ap.add_argument("--agent", default=None,
                    help="agent name (openrua agents); overrides the config's agent.name. "
                    "A different agent drops the config's agent section: its model "
                    "and options come from its own manifest and your defaults")
    ap.add_argument("--model", default=None,
                    help="model name; overrides the config's (or the agent's default) model")
    ap.add_argument("--run-id", required=True)
    ap.add_argument("--task-suite", required=True)
    ap.add_argument("--task-ids", default="0")
    ap.add_argument("--seeds", default="0")
    ap.add_argument("--operator", default="none", choices=sorted(OPERATORS))
    ap.add_argument(
        "--task", default=None,
        help="task sentence for a real robot (no bridge to ask); a simulated "
        "robot's task comes from the benchmark and this is ignored",
    )
    ap.add_argument(
        "--script", default=None,
        help="command-sequence file for --operator script (canonical "
        "source: a trial's commands.sh condensate); runs in the sandbox "
        "on the native surface, open-loop best-effort",
    )
    ap.add_argument(
        "--record", nargs="?", const="", default=None, metavar="CAMERAS",
        help="record the simulated robot's cameras every sim step into the "
        "trial's frames/ (what `openrua demo` renders); a comma-separated "
        "camera list, or none for the profile's cameras.record. Rendering "
        "costs wall clock on whole-room scenes: record a replay "
        "(--operator script), not the experiment",
    )
    ap.add_argument(
        "--record-every", type=int, default=1, metavar="N",
        help="with --record, write one sim step in N (default 1: every step). "
        "Each recorded step renders every camera in software; a demo played "
        "at --speed N shows nothing of the steps between, so N here cuts the "
        "replay's time by about that factor at no cost to the video",
    )
    ap.add_argument(
        "--record-size", default=None, metavar="WxH",
        help="with --record, render the frames at this size instead of the "
        "profile's camera resolution (the graph's cameras keep theirs, so a "
        "replay is unaffected); a sharper demo costs render time per step",
    )
    add_recording_options(ap)
    ap.add_argument(
        "--wall-clock-min", type=float, default=None,
        help="override of the config's protocol.active_wall_clock_minutes "
        "(the config is the default's single source)",
    )
    add_limit_options(ap, "default: the config's protocol.limits")
    ap.add_argument(
        "--ros-domain", type=int, default=None,
        help="ROS_DOMAIN_ID for this run's containers (default: each trial "
        "takes the lowest domain no running container uses, so concurrent "
        "runs never share a DDS graph; a real robot: its own domain, 0)",
    )
    ap.add_argument(
        "--credentials-dir", default=None,
        help="agent login-profile override (default: the config's "
        "agent.credentials_dir, then native login discovery)",
    )
    ap.add_argument(
        "--token-file", default=None,
        help="file holding <token_env>=<token> for the sandbox CLI; given, "
        "the sandbox authenticates with that token and no credentials "
        "file is mounted",
    )
    ap.add_argument(
        "--runs-root", default=None,
        help="where run data lands (default: ./runs)",
    )
    if include_home:
        ap.add_argument(
            "--home", default=None,
            help="the user directory (default: ~/.openrua); robot and benchmark "
            "names, simulators and login profiles are looked up under it",
        )
    ap.add_argument(
        "--account-alias", default=None,
        help="non-secret label of the credentials profile, recorded in the "
        "trial result for per-account accounting",
    )


def run(args: argparse.Namespace) -> int:
    """Run the task set described by parsed arguments; returns the exit status."""
    if args.operator == "agent" and args.token_file:
        # See --token-file: the launcher runs with cwd=trial_dir, so a
        # relative path would resolve to nothing by the time docker reads it.
        args.token_file = str(Path(args.token_file).expanduser().resolve())
    args.task_ids = [int(x) for x in str(args.task_ids).split(",")]
    args.seeds = [int(x) for x in str(args.seeds).split(",")]
    # None: no recording; (): the profile's cameras.record; names: those.
    # Parsed once, here; provenance records the same value.
    args.record = (None if args.record is None
                   else tuple(c.strip() for c in args.record.split(",") if c.strip()))
    home = paths.home(args.home)
    cfg_path = paths.find("benchmarks", args.config).resolve()
    cfg = load_config(cfg_path, args.robot, home, sim=args.sim,
                      agent=args.agent, model=args.model)
    return run_set(cfg, cfg_path, args, home, cfg["task"]["benchmark"])


STOPPED_EXIT = 130   # the shell's code for a run ended by Ctrl-C


@contextmanager
def stops_like_ctrl_c():
    """A hangup (the terminal or the SSH connection closed) or a terminate
    stops the run as Ctrl-C does: in order, the robot powered off."""
    signals = (signal.SIGTERM, signal.SIGHUP)
    main = threading.current_thread() is threading.main_thread()
    before = {sig: signal.signal(sig, signal.default_int_handler) for sig in signals} if main else {}
    try:
        yield
    finally:
        for sig, handler in before.items():
            signal.signal(sig, handler)


def run_set(cfg: dict, cfg_path: Path, args: argparse.Namespace, home: Path,
            label: str) -> int:
    with stops_like_ctrl_c():
        return _run_set(cfg, cfg_path, args, home, label)


def _run_set(cfg: dict, cfg_path: Path, args: argparse.Namespace, home: Path,
             label: str) -> int:
    """One trial per (task, seed) of ``args.task_ids`` and ``args.seeds`` in
    ``args.task_suite``, on the resolved ``cfg`` (written from
    ``cfg_path``), recorded under ``<runs root>/<label>/<run id>``. The
    shared body of ``openrua bench`` and ``openrua exec``."""
    input_config = deepcopy(cfg)
    cfg = deepcopy(cfg)
    record_cameras = args.record
    record_fps = getattr(args, "record_fps", None)
    if record_fps is not None:
        if isinstance(record_fps, bool) or not math.isfinite(record_fps) or record_fps <= 0:
            raise UsageError("--record-fps must be a positive finite number")
        if cfg["machine"]["backend"].get("kind") != "real":
            raise UsageError("--record-fps controls live cameras on a real robot")
        if record_cameras is None:
            raise UsageError("--record-fps requires camera recording",
                             hint="remove --no-record; with bench, pass --record")
    record_wait = getattr(args, "record_wait", None)
    if record_wait is not None:
        if not math.isfinite(record_wait) or record_wait <= 0:
            raise UsageError("--record-wait must be a positive number of seconds")
        if cfg["machine"]["backend"].get("kind") != "real":
            raise UsageError("--record-wait checks live cameras on a real robot")
        if record_cameras is None:
            raise UsageError("--record-wait requires camera recording",
                             hint="remove --no-record; with bench, pass --record")
    if cfg["machine"]["backend"].get("kind") != "sim" and not args.task:
        raise UsageError("a real robot has no benchmark task to ask for",
                         hint="pass --task \"<what the agent should do>\"")
    # A real robot's own startup checks, before any trial starts it.
    unready = not_ready(cfg["machine"]["backend"])
    if unready:
        raise UnavailableError(not_ready_message(unready),
                               hint=not_ready_hint(unready, cfg["machine"]["backend"]))
    if record_cameras is not None and cfg["machine"]["backend"].get("kind") != "sim":
        # A real robot's frames come from its camera topics; one without
        # cameras has nothing to record.
        named, _ = camera_topics(cfg)
        missing = sorted(set(record_cameras) - set(named))
        if missing:
            raise UsageError(f"no camera named {', '.join(missing)} to record",
                             hint=f"this robot has: {', '.join(sorted(named)) or 'no cameras'}")
        if not named:
            if record_fps is not None:
                raise UsageError("--record-fps needs at least one camera in the robot configuration")
            if record_wait is not None:
                raise UsageError("--record-wait needs at least one camera in the robot configuration")
            record_cameras = None
    elif record_cameras == () and not cfg["machine"].get("cameras", {}).get("record"):
        raise UsageError("--record needs camera names: the robot profile sets no "
                         "cameras.record", hint="pass --record <main>,<inset> or add "
                         "cameras.record to the profile")
    if args.record_every < 1:
        raise UsageError("--record-every must be at least 1")
    if args.record_size is not None:
        w, _, h = args.record_size.lower().partition("x")
        if not (w.isdigit() and h.isdigit()):
            raise UsageError("--record-size takes WxH, like 1280x960")
    if args.wall_clock_min is None:
        args.wall_clock_min = resolve_wall_clock_min(cfg)
    # Limits named on the command line go into the config itself, so the
    # run's config.json and every trial's config.yaml say what applied.
    cfg["protocol"]["limits"].update(limit_overrides(args))
    # The per-suite view, computed exactly once; everyone downstream
    # reads the resulting file.
    apply_suite_overrides(cfg, args.task_suite)
    normalize_arms(cfg)
    agent = agents.get(cfg.get("agent", {}).get("name"), home,
                       version=cfg.get("agent", {}).get("version"))
    if args.operator == "agent":
        agents.require_batch(agent)
    project_root = getattr(args, 'project', None)
    if project_root is not None:
        project_root = Path(project_root).resolve()
        records = Path(args.runs_root).expanduser().resolve() / label if args.runs_root else None
        run_dir = project.run_directory(project_root, args.run_id, records=records)
        _say(f"[exec] Run files will be saved in {run_dir}")
        if cfg["machine"]["backend"].get("kind") == "real" and record_cameras is None:
            _say("[exec] Camera recording is off.")
    else:
        runs_root = Path(args.runs_root).expanduser() if args.runs_root else RUNS_ROOT
        run_dir = runs_root.resolve() / label / args.run_id
        run_dir.mkdir(parents=True, exist_ok=True)
    prompt = project.PROMPT if project_root is not None else agents.PROMPT
    prov = {**record.provenance(
        cfg_path, cfg, args, agent=agent,
        template_hash=workspace.template_hash(cfg) if project_root is None else project.template_hash(cfg),
        prompt=prompt, resume_prompt=agents.RESUME_PROMPT,
        code_root=paths.code_root(), proxy_image=proxy.IMAGE,
    ), "input_config": input_config}
    if project_root is not None:
        prov['project'] = str(project_root)
        prov['robot_materials_template_sha256'] = prov.pop('workspace_template_sha256')
    op = OPERATORS[args.operator]
    for task_id in args.task_ids:
        for seed in args.seeds:
            try:
                rec = run_trial(
                    cfg, cfg_path, run_dir, args.task_suite, task_id, seed, op,
                    args.wall_clock_min, ros_domain=args.ros_domain,
                    credentials_dir=args.credentials_dir,
                    account_alias=args.account_alias, script=args.script,
                    token_file=args.token_file, home=home, task=args.task,
                    record_cameras=record_cameras, record_every=args.record_every,
                    record_size=args.record_size, progress=getattr(args, "progress", None),
                    judge=getattr(args, "judge", None),
                    provenance=prov,
                    **({'record_fps': record_fps} if record_fps is not None else {}),
                    **({'record_wait': record_wait} if record_wait is not None else {}),
                    **({'export_video': True} if record_cameras is not None
                       and not getattr(args, "no_video", False) else {}),
                    **({'project_root': project_root, 'prompt_template': prompt,
                        'personal_skills': getattr(args, 'personal_skills', True)}
                       if project_root is not None else {}),
                )
            except lock.TrialLocked as e:
                # Not a failure of this trial: someone else is doing it.
                raise SystemExit(f"[trial] {e}")
            trial_dir = (run_dir / "trials" / f"{args.task_suite}-{task_id}"
                         / f"seed{seed}")
            record.write_run_summary(run_dir)
            summary = f"success={rec['success']}"
            if 'scene_task_language' in rec and rec['success'] is not None:
                summary = f"Scene score only ({summary}). Your custom task is unscored."
            _say(f"[{args.task_suite}:{task_id} seed{seed}] "
                 f"{summary} term={rec['termination']} wall={rec['wall_seconds']}s")
            recording = rec.get("recording", {})
            if recording.get("status") in {"incomplete", "failed"}:
                _say("[trial] Camera recording did not complete.")
                if recording.get("missing_cameras"):
                    _say("[trial] No frames arrived from: " + ", ".join(recording["missing_cameras"]))
                for error in recording.get("errors", []):
                    _say(f"[trial] {error}")
                _say(f"[trial] Inspect {trial_dir / 'frames' / 'camera.log'} "
                     f"and {trial_dir / 'result.json'} for recording details.")
            cleanup_errors = (rec.get("cleanup") or {}).get("errors", [])
            if rec.get("verdict_error") or cleanup_errors:
                if rec.get("verdict_error"):
                    _say(f"[trial] Could not obtain a human verdict: {rec['verdict_error']}")
                for error in cleanup_errors:
                    _say(f"[trial] Could not finish {error['step']}: {error['error']}")
                _say(f"[trial] The execution result is saved. Inspect {trial_dir / 'result.json'} "
                     "before starting another trial.")
            if rec["termination"] == "stopped" or rec.get("interrupted"):
                _say(f"[trial] stopped; the record is in {trial_dir}")
                return STOPPED_EXIT
            if rec.get("verdict_error") or cleanup_errors:
                return 1
            if project_root is not None and rec.get("anomaly"):
                hint = rec.get("anomaly_hint")
                for image, build in getattr(args, "image_builds", {}).items():
                    if f"No such image: {image}" in rec["anomaly"]:
                        hint = build
                        break
                _say(f"[exec] {rec['anomaly']}")
                if hint:
                    _say(hint)
                _say(f"[exec] See {trial_dir / 'result.json'} for details.")
                return 1
            if project_root is not None and rec["termination"] in ("quota_limit", "sandbox_lost"):
                reason = ("The agent reached its account quota." if rec["termination"] == "quota_limit"
                          else "OpenRUA could not confirm the containers needed to resume.")
                _say(f"[exec] {reason} Check {trial_dir / 'result.json'} before retrying.")
                return 1
            if project_root is not None and rec["termination"] == "launcher_failed":
                code = rec["operator_meta"].get("launcher_returncode")
                reason = f"exited with status {code}" if code else "produced no output"
                _say(f"[exec] The agent {reason}. Check the logs in {trial_dir}")
                if hint := rec["operator_meta"].get("failure_hint"):
                    _say(f"[exec] {hint}")
                return 1
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(prog="openrua bench", description=__doc__.split("\n\n")[0])
    add_arguments(ap)
    return run(ap.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
