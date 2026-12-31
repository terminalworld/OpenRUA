"""One trial: bring-up, reset, preflight, operator, verdict, record, teardown.

Owns the ``runs/<benchmark>/<run-id>/trials/<suite>-<task>/seed<n>/``
layout; what the files say is ``record``'s knowledge (paths passed in).
Blind single-episode protocol: success predicates stay on the robot's
truth side and never reach the agent; reset and initial placement are
invisible on the agent's surface, which removes the basis for
oracle-retry.
"""

from __future__ import annotations

import os
import re
import math
import signal
import traceback
import hashlib
import shutil
import subprocess
import threading
import time
import uuid
from contextlib import contextmanager
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path

from openrua import agents
from openrua.config import paths
from openrua.errors import OpenRUAError
from openrua.proxy.up import ensure as ensure_proxy
from openrua.robot import service_owner
from openrua.robot.cameras import CameraTap, camera_topics
from openrua.runner import lock, recovery
from openrua.runner import record
from openrua.runner.bringup import (agent_proxy_url, bring_up, ensure_networks,
                                    internet_access, start_episode)
from openrua.runner.motion import request_cancellation, motion_actions
from openrua.runner.operators import none_operator, script_operator
from openrua.runner.preflight import failure_summary, run_preflight
from openrua.runner.session import last_words
from openrua.runner import project_setup
from openrua.sandbox import project, workspace
from openrua.sandbox.down import down as sandbox_down
from openrua.sandbox.down import stop_processes


DNS_LABEL_MAX = 63  # RFC 1035, single label


def _sandbox_version(sandbox_name: str, agent) -> str | None:
    """The agent CLI's version as the sandbox reports it, or None."""
    if not agent.version_probe():
        return None
    try:
        r = subprocess.run(["docker", "exec", sandbox_name, "bash", "-c", agent.version_probe()],
                           capture_output=True, text=True, timeout=60)
        return r.stdout.strip() or None
    except (OSError, subprocess.TimeoutExpired):
        return None


def attempt_names(run_dir: Path, task_id: int, seed: int) -> tuple[str, str, str]:
    """The container names of one attempt: ``(stem, sim, sandbox)``.

    Container names double as DNS labels for DDS peer resolution; a
    label over the DNS limit silently fails to resolve and the bridge
    dies at node creation. The budget is derived from the actual
    suffixes so renaming one cannot reopen the hole. The attempt tag
    keeps reruns of one trial (and leftovers of a crashed attempt) from
    colliding on names: names identify attempts, not trial keys."""
    suffixes = ("-sim", "-sandbox")
    attempt_tag = uuid.uuid4().hex[:6]
    # Preserve the user's run directory. Only the internal names need
    # to work as Docker names and DDS hostnames.
    label = re.sub(r"[^a-zA-Z0-9_.-]+", "-", run_dir.name)
    stem = f"rc-{label}-{task_id}-{seed}"
    budget = (DNS_LABEL_MAX - len(f"-{attempt_tag}")
              - max(len(s) for s in suffixes))
    if len(stem) > budget:
        digest = hashlib.sha256(stem.encode()).hexdigest()[:8]
        stem = f"{stem[:budget - len(digest) - 1]}-{digest}"
    stem = f"{stem}-{attempt_tag}"
    assert all(len(stem + s) <= DNS_LABEL_MAX for s in suffixes)
    return stem, f"{stem}-sim", f"{stem}-sandbox"


def claim(trial_dir: Path, stem: str):
    """Take the trial directory for this attempt, moving a previous
    attempt's artifacts aside. Claim first: a second writer's opening
    act would otherwise pull a running attempt's transcript out from
    under it. The claim itself is handed to the archive so it is not
    moved aside with the evidence. Returns the lock to release when the
    attempt ends."""
    held = lock.acquire(trial_dir, stem)
    if held is None:
        info = lock.holder(trial_dir) or {}
        raise lock.TrialLocked(
            f"{trial_dir}: a live attempt already owns this trial "
            f"(pid {info.get('pid')} on {info.get('host')}); refusing to "
            "write alongside it")
    record.archive_prior_attempt(trial_dir, keep=[held.path])
    return held


def episode_task(rec: dict, machine, scored: bool, seed: int, task: str | None,
                 *, override: bool = False) -> str:
    """Start the episode and return its task sentence. A simulated robot
    is reset to ``seed`` and asked; a real robot has no truth side, so
    the caller's sentence is the task and the verdict is not
    applicable. A project task can override a simulated scene's instruction;
    its original instruction is retained beside the task the agent receives.
    Records what identifies the episode's world (a loader
    may fill ``init_state``; robocasa names the kitchen)."""
    if scored:
        info = start_episode(machine, seed)
        # A scene that states no task of its own (a simulator's native
        # scene) takes the caller's sentence; it still judges success.
        language = task if override and task is not None else info.get("language", "") or task or ""
        if override and task is not None and info.get('language') != language:
            rec['scene_task_language'] = info.get('language', '')
        if info.get("init_state"):
            rec["init_state"] = info["init_state"]
    else:
        language = task or ""
        rec["verdict"] = "not_applicable"
    rec["task_language"] = language
    if not language.strip():
        raise RuntimeError("empty task: the scene states none; give one as a sentence"
                           if scored else "empty task: a real robot needs --task")
    return language


def operate(cfg: dict, machine, sandbox_name: str, operator, ctx: dict) -> dict:
    """Run the operator under the sim-stall watchdog. The ``success``
    verb runs through the sim thread; if it stops answering, the physics
    owner is wedged: kill the sandbox (stops the agent's quota burn) and
    raise. Timeout sizing: a single trajectory goal executes as one
    sim-thread job and can legitimately run minutes of wall time under
    software rendering; a short timeout would kill healthy trials, a
    long one merely detects wedges later."""
    stall: dict = {}
    wd_stop = threading.Event()
    probe_timeout = float(cfg.get("protocol", {}).get("stall_probe_timeout_s", 600.0))

    def watchdog():
        while not wd_stop.wait(120.0):
            probe: dict = {}

            def ask():
                try:  # rpc timeout == probe timeout: the thread ends
                    # (and releases the rpc lock) the moment the
                    # verdict is due
                    probe["r"] = machine.rpc({"cmd": "success"}, "watchdog",
                                             timeout_s=probe_timeout)
                except Exception:  # noqa: BLE001; timeout = no answer
                    pass

            t = threading.Thread(target=ask, daemon=True)
            t.start()
            t.join(probe_timeout + 10.0)
            if t.is_alive() or "r" not in probe:
                stall["msg"] = ("sim stall: control line unresponsive "
                                f">{probe_timeout:.0f}s (watchdog)")
                subprocess.run(["docker", "kill", sandbox_name], capture_output=True)
                return

    threading.Thread(target=watchdog, daemon=True).start()
    try:
        op_meta = operator(ctx)
    finally:
        wd_stop.set()
        if on_end := ctx.pop("on_execution_end", None):
            on_end()
    if stall:
        raise RuntimeError(stall["msg"])
    return op_meta


REAL_RECORD_FPS = 2.0   # frames a second per camera: enough to see a run, light on the robot's computer


def _recording_cameras(cfg: dict, names: tuple[str, ...]) -> dict[str, str]:
    named, _ = camera_topics(cfg)
    chosen = {n: t for n, t in named.items() if not names or n in names}
    missing = sorted(set(names) - set(named))
    if missing or not chosen:
        raise ValueError(f"no camera to record named {', '.join(missing) or 'on this robot'}"
                         f"; it has: {', '.join(sorted(named)) or 'none'}")
    return chosen


def record_cameras_of(cfg: dict, sandbox: str, frames: Path, names: tuple[str, ...],
                      fps: float = REAL_RECORD_FPS) -> CameraTap:
    """A real robot renders nothing: its frames come from its camera
    topics, ``fps`` a second, into the frames/ layout ``openrua
    demo`` reads. ``names`` picks cameras (empty: all of them)."""
    chosen = _recording_cameras(cfg, names)
    tap = CameraTap(sandbox, chosen, fps=fps, record=frames)
    tap.start()
    return tap


def say(text: str) -> None:
    try:
        print(text, flush=True)
    except OSError:   # the terminal is gone (a hangup)
        pass


@contextmanager
def held_interrupts():
    """While a run is being stopped, a further Ctrl-C,
    hangup or terminate is noted, not obeyed: stopping half way would
    leave it running. (Signals belong to the main thread; elsewhere this
    holds nothing.)"""
    def note(*_):
        say("[trial] Waiting for the run to release its resources.")
    held = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    main = threading.current_thread() is threading.main_thread()
    before = {sig: signal.signal(sig, note) for sig in held} if main else {}
    try:
        yield
    finally:
        for sig, handler in before.items():
            signal.signal(sig, handler)


def halt(rec: dict, cfg: dict, sandbox_name: str, agent_stopped: bool, machine) -> None:
    """End command producers, then request cancellation on owned motion ports."""
    backend = cfg["machine"]["backend"]
    try:
        if not agent_stopped:
            stop_processes(sandbox_name)
    finally:
        if backend.get("kind") == "real" and backend.get("launch") and machine.stopped() is None:
            rec["motion_cancellation"] = request_cancellation(sandbox_name, motion_actions(cfg["machine"]))
            for action, status in rec["motion_cancellation"].items():
                say(f"[trial] {action} cancellation: {status}")
        if backend.get("kind") == "real":
            say("[trial] Check the robot directly before restarting.")


def score(rec: dict, machine) -> None:
    """Blind single episode: one ask, after the operator is done. The
    bridge latches success per step (official any-step-success
    semantics); the end-state verdict is recorded alongside, and the
    closing step count so step-economy statistics exist for failed
    trials too."""
    verdict = machine.rpc({"cmd": "success"})
    rec["success"] = bool(verdict["success"])
    if "success_end_state" in verdict:
        rec["success_end_state"] = bool(verdict["success_end_state"])
    if "success_at" in verdict:  # time-to-success (post-hoc budgets)
        rec["success_at"] = verdict["success_at"]
    # Guarded on its own: auxiliary telemetry must never retract an
    # already-obtained verdict. The end state (every object's pose and
    # the hand) is what a failed trial is diagnosed against later: how
    # far from the goal region, which object was moved.
    try:
        rec["end_state"] = {
            "objects": machine.rpc({"cmd": "objects"}, timeout_s=60.0).get("objects"),
            "hand": machine.rpc({"cmd": "hand"}, timeout_s=60.0),
        }
    except Exception:  # noqa: BLE001
        rec["end_state"] = None
    try:
        rec["steps_total"] = machine.rpc({"cmd": "steps"}, timeout_s=60.0).get("steps")
    except Exception:  # noqa: BLE001
        rec["steps_total"] = None
    rec["steps_semantics"] = "episode"  # steps since reset


def run_trial(cfg, cfg_path, run_dir, task_suite, task_id, seed, operator,
              wall_cap_min, ros_domain=None, credentials_dir=None, home=None,
              account_alias=None, script=None, token_file=None, task=None,
              record_cameras=None, record_every=1, record_size=None,
              progress=None, judge=None, project_root: Path | None = None,
              prompt_template: str | None = None, provenance: dict | None = None,
              record_wait: float | None = None, export_video: bool = False,
              record_fps: float | None = None, personal_skills: bool = True):
    """One trial: claim the directory, bring the robot and sandbox up,
    start the episode, preflight, operate, score, write the record.
    ``task`` is the task sentence for a robot with no truth side (a real
    robot); a simulated robot's task comes from its bridge unless a project
    invocation supplies its own instruction.
    ``record_cameras`` (None, or a tuple of camera names, empty for the
    profile's default) makes the robot write its frames under the trial,
    one step in ``record_every``, at ``record_size`` (WxH) when given.
    ``record_wait`` optionally waits this many seconds for every selected
    real camera to save a complete frame before starting the operator.
    ``record_fps`` sets the requested sample rate of each real camera.
    ``export_video`` exports recorded cameras after cleanup, while this
    attempt still owns its files. Export failure does not change the verdict.
    ``progress`` receives the agent's steps as it works (a person
    watching); ``judge``, on a robot nothing scores, is asked whether the
    task was done, given the agent's last words, and answers True, False
    or None (no answer)."""
    real = cfg.get("machine", {}).get("backend", {}).get("kind") == "real"
    if record_fps is not None:
        if isinstance(record_fps, bool) or not math.isfinite(record_fps) or record_fps <= 0:
            raise ValueError("--record-fps must be a positive finite number.")
        if not real or record_cameras is None:
            raise ValueError("--record-fps requires a real robot with camera recording enabled.")
        _recording_cameras(cfg, record_cameras)
    fps = REAL_RECORD_FPS if record_fps is None else record_fps
    if record_wait is not None:
        if isinstance(record_wait, bool) or not math.isfinite(record_wait) or record_wait <= 0:
            raise ValueError("--record-wait must be a positive number of seconds.")
        if not real or record_cameras is None:
            raise ValueError("--record-wait requires a real robot with camera recording enabled.")
        _recording_cameras(cfg, record_cameras)
    input_config = deepcopy(cfg)
    cfg = deepcopy(cfg)
    selected_agent = cfg.setdefault("agent", {})
    agent = agents.get(selected_agent.get("name"), home, version=selected_agent.get("version"))
    selected_agent["name"] = paths.agent_spec(selected_agent.get("name") or agent.name)
    selected_agent["version"] = agent.version
    selected_agent["model"] = selected_agent.get("model") or agent.default_model
    selected_agent["options"] = {**agent.default_options, **selected_agent.get("options", {})}
    cfg["protocol"]["active_wall_clock_minutes"] = wall_cap_min
    # Replay and startup checks share the image, without the operator's login.
    use_login = operator not in (none_operator, script_operator)
    key_file = agents.api_key_file(agent, selected_agent.get("auth")) if use_login else None
    if key_file is not None and (token_file or credentials_dir or account_alias):
        raise ValueError("explicit API authentication cannot be combined with token-file or account/profile overrides")
    scored = cfg.get("machine", {}).get("backend", {}).get("kind") == "sim"
    trial_dir = run_dir / "trials" / f"{task_suite}-{task_id}" / f"seed{seed}"
    trial_dir.mkdir(parents=True, exist_ok=True)
    stem, sim_name, sandbox_name = attempt_names(run_dir, task_id, seed)
    limits = cfg["protocol"]["limits"]
    network = ensure_networks(cfg["machine"]["backend"], limits["internet"])

    t0 = time.time()
    rec: dict = {
        "task_suite": task_suite,
        "task_id": task_id,
        "init_state_id": seed,
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "auth_mode": ("none" if not use_login else "api" if key_file is not None
                      else "token_file" if token_file else "native"),
        # Which workspace the agent actually got. The run-level
        # config.json carries this too, but only a trial-level stamp can
        # tell trials apart after a mid-campaign template edit.
        "workspace_template_sha256": workspace.template_hash(cfg) if project_root is None else project.template_hash(cfg),
        # Names identify attempts (uuid tag): the handle that joins this
        # record to docker events and logs when a container dies
        # out-of-band.
        "containers": {"sim": sim_name, "sandbox": sandbox_name},
        "service_owner": service_owner(cfg["machine"]["backend"]),
        "ros_domain": ros_domain,   # None until bring_up picked one
        "active_wall_cap_min": wall_cap_min,
        "cleanup": {"status": "pending", "errors": []},
    }
    if real and record_cameras is not None:
        rec["record_fps"] = fps
    if record_wait is not None:
        rec["recording_check"] = {"timeout_s": record_wait, "status": "pending", "elapsed_seconds": 0.0}
    if project_root is not None:
        project_root = project_root.expanduser().resolve()
        rec['project'] = str(project_root)
        rec['robot_materials_template_sha256'] = rec.pop('workspace_template_sha256')
    rec["limits"] = limits
    proxy_url = (ensure_proxy(network, "\n".join(agent.whitelist))
                 if limits["internet"] == "model-only" else "")
    if use_login and account_alias:
        rec["account_alias"] = account_alias
    creds_home = None
    if use_login and key_file is None:
        creds_home = agents.resolve_profile(
            agent, credentials_dir or selected_agent.get("credentials_dir"),
            paths.credentials_dir(home) / agent.name,
            user_home=Path.home(), environment=os.environ, link=token_file is None)
    dest = paths.sandbox_dir(stem, home) / "profile"
    held = claim(trial_dir, stem)
    try:
        profile = None
        if key_file is not None:
            profile = agent.prepare_api_profile(key_file, dest, limits=limits)
        elif use_login:
            profile = agent.prepare_profile(creds_home, dest, limits=limits,
                                            require_credentials=token_file is None)
    except BaseException:
        held.release()
        raise
    profile_dir = profile.directory if profile else None
    secrets = []

    def read_secrets() -> None:
        if profile is None:
            return
        try:
            secrets.extend(record.secret_strings(creds_home, strict=True) if creds_home is not None else [])
            if profile.read_secrets is not None:
                secrets.extend(profile.read_secrets())
            if token_file:
                secrets.extend(record.secret_strings_from_env_file(Path(token_file), strict=True))
        except Exception:  # noqa: BLE001; credential errors can themselves contain secrets
            raise RuntimeError(
                'Could not read current credentials for redaction. No new result data was saved. '
                'Any earlier result and the profile are retained.') from None

    try:
        read_secrets()
    except BaseException:
        held.release()
        raise
    # Container construction inside the try: a failure after the sandbox
    # is up must still write result.json and tear the sandbox down, not
    # orphan it and kill the rest of the invocation's queue.
    sandbox_live = False
    machine = None
    tap = None
    operating = False
    op_meta = None
    recording_check_started = None
    resources = None

    def persist(*, refresh_secrets: bool = True) -> None:
        # Each snapshot states how far the runner got; later scoring or
        # cleanup replaces it without discarding the execution outcome.
        # Exceptions can contain a token refreshed just before the failure.
        # Refuse a new snapshot if its redaction inputs cannot be read.
        if refresh_secrets:
            read_secrets()
        if tap is not None:
            rec["recording"] = tap.status()
        rec["wall_seconds"] = round(time.time() - t0, 1)
        record.write_result(trial_dir, record.scrub_value(rec, secrets))

    def clean(step, action) -> bool:
        try:
            action()
            return True
        except Exception as exc:  # noqa: BLE001; other resources still need cleanup
            rec["cleanup"]["errors"].append({
                "step": step, "error": f"{type(exc).__name__}: {exc}",
                "traceback": traceback.format_exc(),
            })
            return False

    def finish_recording() -> None:
        nonlocal tap
        if tap is None:
            return
        current, tap = tap, None
        stopped = clean("camera recording", current.stop)
        rec["recording"] = current.status()
        if not stopped:
            rec["recording"]["status"] = "failed"
        elif rec["recording"]["status"] == "completed":
            say("[trial] Camera recording stopped. The frames are saved.")

    try:
        trial_provenance = {
            **deepcopy(provenance or {}),
            "input_config": deepcopy((provenance or {}).get("input_config", input_config)),
            "config": cfg,
            "wall_clock_cap_min": wall_cap_min,
            "containers": rec["containers"],
            "service_owner": rec["service_owner"],
            "ros_domain": ros_domain,
            "agent_cli": {"name": agent.name, "version_pin": agent.version},
        }
        if project_root is not None:
            trial_provenance["personal_skills_enabled"] = personal_skills
        if real and record_cameras is not None:
            trial_provenance["record_fps"] = fps
        if record_wait is not None:
            trial_provenance["record_wait"] = record_wait
        record.write_run_config(run_dir, record.scrub_value(trial_provenance, secrets))
        record.write_trial_provenance(trial_dir, record.scrub_value(trial_provenance, secrets))
        mounts = profile.mounts if profile else ()
        if project_root is not None:
            materials = project_setup.prepare(cfg, project_root, paths.sandbox_dir(stem, home))
            from openrua.runner.skills import prepare as prepare_skills
            mounts = project.runtime_mounts(project_root, materials, mounts)
            skills_home = paths.home(home) if personal_skills else None
            mounts = (*mounts, *prepare_skills(project_root, skills_home, agent, materials))
        prompt_file = None
        if prompt_template is not None:
            prompt_file = trial_dir / 'prompt.txt'
            prompt_file.write_text(prompt_template)
        # The trial's resolved suite view: computed once (main applied
        # the overrides), written as an artifact by bring_up and read by
        # every party below. bring_up tears its own sandbox down if the
        # robot fails, so sandbox_live flips only on success.
        if project_root is not None:
            resources = recovery.register(paths.home(home), run_dir, sandbox_name, cfg["machine"], project_root)
        config_path, machine, rec["ros_domain"], sandbox_id = bring_up(
            cfg, trial_dir, sim_name, sandbox_name, task_suite, task_id,
            network, internet_access(proxy_url), mounts,
            ros_domain, robot_log=trial_dir / "bridge.log", home=home,
            record_cameras=None if real else record_cameras, record_every=record_every,
            record_size=record_size,
            recovery=resources,
            **({'workspace': project_root, 'seed_workspace': False} if project_root is not None else {}))
        sandbox_live = True
        rec["containers"]["sandbox_id"] = sandbox_id
        if scored:
            rec["containers"]["sim_id"] = getattr(machine, "container_id", None)
        # The CLI version that actually ran: read inside the sandbox.
        rec["agent_version"] = _sandbox_version(sandbox_id, agent)
        task_language = episode_task(rec, machine, scored, seed, task,
                                     override=project_root is not None)
        resolved_proxy = agent_proxy_url(cfg["machine"]["backend"], proxy_url)
        trial_provenance.update({
            "ros_domain": rec["ros_domain"],
            "agent_cli": {**trial_provenance["agent_cli"], "version": rec["agent_version"]},
            "agent_proxy": resolved_proxy,
        })
        record.write_trial_provenance(trial_dir, record.scrub_value(trial_provenance, secrets))
        # Preflight: every verifiable promise the workspace docs make,
        # asserted from the sandbox before the agent starts. Red refuses
        # the trial as an anomaly; the agent never pays for a wrong
        # description.
        conf = run_preflight(cfg, sandbox_id, agent, check_template_tools=project_root is None,
                             check_credentials=use_login)
        rec["preflight"] = conf["checks"]
        if not conf["ok"]:
            if conf.get("details"):
                rec["preflight_details"] = conf["details"]
            raise RuntimeError(f"preflight failed: {failure_summary(conf)}")
        if real and record_cameras is not None:
            tap = record_cameras_of(cfg, sandbox_id, trial_dir / "frames", record_cameras, fps)
            rec["recorded_cameras"] = sorted(tap.cameras)
            say(f"[trial] Starting camera recording for {', '.join(rec['recorded_cameras'])}.")
            if record_wait is not None:
                persist()
                recording_check_started = time.monotonic()
                tap.wait_for_frames(record_wait)
                rec["recording_check"].update(
                    status="passed", elapsed_seconds=round(time.monotonic() - recording_check_started, 3))
                persist()
        operating = True
        op_meta = operate(cfg, machine, sandbox_id, operator, {
            "machine": machine,
            "trial_dir": trial_dir,
            "profile_dir": profile_dir,
            "cfg": cfg,
            "sandbox": sandbox_id,
            "sim": getattr(machine, "container_id", None) if scored else None,
            "task_language": task_language,
            "active_wall_clock_min": wall_cap_min,
            "proxy": resolved_proxy,
            "limits": limits,
            "script": script,
            "token_file": token_file if use_login else None,
            "home": home,
            "progress": progress,
            "on_execution_end": (lambda: clean("camera stop request", tap.request_stop)) if tap else None,
            **({'prompt_file': prompt_file} if prompt_file is not None else {}),
        })
        rec["operator_meta"] = op_meta
        rec["termination"] = op_meta.get("termination", "operator_done")
        rec["success"] = None
        rec["steps_total"] = None
        rec["anomaly"] = None
        stopped = rec["termination"] == "stopped"
        if stopped or (real and rec["termination"] not in ("self_finished", "operator_done")):
            # A timeout may be classified as a launcher failure or a turn limit.
            # Never wait for a person to score an interrupted hardware run.
            judge = None
            with held_interrupts():
                halt(rec, cfg, sandbox_id, agent_stopped=stopped, machine=machine)
        rec["agent_final_message"] = last_words(trial_dir / "transcript.jsonl", agent)
        if judge is not None and not scored:
            rec["verdict"] = "pending"
        persist()
        with held_interrupts():
            finish_recording()
            if scored:
                score(rec, machine)
        if "recording" in rec:
            persist()
        if judge is not None and not scored:
            try:
                answer = judge(rec["agent_final_message"])
            except (EOFError, KeyboardInterrupt):
                # Leaving the scoring prompt does not undo the completed task.
                rec["verdict"] = "not_applicable"
            except Exception as exc:  # noqa: BLE001; an unanswered judgment is not failure
                rec["verdict_error"] = f"{type(exc).__name__}: {exc}"
            else:
                rec["verdict"] = "not_applicable" if answer is None else "person"
                if answer is not None:
                    rec["success"] = bool(answer)
    except KeyboardInterrupt:
        # Stopped outside the agent's segment: during bring-up, preflight,
        # a quota wait, or the verdict. No verdict then.
        if op_meta is None:
            rec["termination"] = "stopped"
        else:
            rec["interrupted"] = True
        rec.setdefault("success", None)
        rec["anomaly"] = None
        with held_interrupts():
            if operating and op_meta is None:
                clean("active motion", lambda: halt(rec, cfg, sandbox_id, False, machine))
    except Exception as exc:  # noqa: BLE001; anomaly ledger, not a crash
        rec.setdefault("success", None)
        if op_meta is None:
            rec["termination"] = "anomaly"
            if operating and real:
                with held_interrupts():
                    clean("active motion", lambda: halt(rec, cfg, sandbox_id, False, machine))
        rec["anomaly"] = f"{type(exc).__name__}: {exc}"
        if isinstance(exc, OpenRUAError) and exc.hint:
            rec["anomaly_hint"] = exc.hint
        # The one-liner names the failure; the stack finds it. Host-side
        # errors have no bridge.log to fall back on.
        rec["anomaly_traceback"] = traceback.format_exc()
    finally:
        if record_wait is not None and rec["recording_check"]["status"] == "pending":
            check = rec["recording_check"]
            if recording_check_started is None:
                check["status"] = "skipped"
            else:
                check.update(status="canceled" if rec["termination"] == "stopped" else "failed",
                             elapsed_seconds=round(time.monotonic() - recording_check_started, 3))
        try:
            try:
                persist()
            finally:
                with held_interrupts():
                    finish_recording()
                    if machine is not None:
                        clean("robot", machine.shutdown)
                    if sandbox_live:
                        clean("agent sandbox", lambda: sandbox_down(sandbox_id))
                    if clean("credential redaction", read_secrets):
                        clean("trial artifacts", lambda: record.finalize_trial(
                            trial_dir, agent, secrets, profile_dir=profile_dir))
                    profile_removed = False
                    if not rec["cleanup"]["errors"] and paths.sandbox_dir(stem, home).exists():
                        profile_removed = clean("temporary profile", lambda: shutil.rmtree(
                            paths.sandbox_dir(stem, home)))
                    if rec["cleanup"]["errors"]:
                        rec["cleanup"]["retained_directory"] = str(paths.sandbox_dir(stem, home))
                    rec["cleanup"]["status"] = "failed" if rec["cleanup"]["errors"] else "completed"
                    # Native processes have stopped and the final credential
                    # read succeeded before artifact collection. Only skip a
                    # reread when we just removed that profile ourselves.
                    persist(refresh_secrets=not profile_removed)
            if export_video and record_cameras is not None and (not real or "recording" in rec):
                from openrua.runner.video import export_videos

                safe_rec = record.scrub_value(rec, secrets)
                try:
                    export_videos(trial_dir, safe_rec, secrets=secrets)
                except KeyboardInterrupt:
                    rec["interrupted"] = True
                finally:
                    if "video_export" in safe_rec:
                        rec["video_export"] = safe_rec["video_export"]
                    # Encoding time is not part of the execution's elapsed time.
                    record.write_result(trial_dir, record.scrub_value(rec, secrets))
        finally:
            held.release()
            # A failed simulator launch unwinds its sandbox before returning.
            # A killed or interrupted launch may still have a create in flight.
            if (resources and rec["cleanup"]["status"] == "completed"
                    and (sandbox_live or (scored and rec["termination"] == "anomaly"))):
                resources.finished()
    return record.scrub_value(rec, secrets)
