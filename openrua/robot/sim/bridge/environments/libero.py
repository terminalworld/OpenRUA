"""LIBERO family loader: the fork's factory, the fork's predicates.

Serves LIBERO, LIBERO-PRO, LIBERO-Plus and LIBERO-Mem, each from its
own fork installed as ``libero``. Two package layouts exist: the
LIBERO-PRO fork flattens the package (``from libero import benchmark``),
the others keep upstream's nesting (``from libero.libero import
benchmark``); ``_libero()`` finds whichever is installed. A task whose
init-state file the fork does not ship (LIBERO-Mem ships four of ten)
starts from a seeded ``env.reset()`` instead, and a fork whose success
predicate advances a subgoal state machine (LIBERO-Mem's ``inc=``) is
called that way on every step.
"""

from __future__ import annotations

import importlib
import importlib.util
import os
import re
from pathlib import Path

import yaml


def _libero():
    """The fork's inner package (``benchmark``, ``envs``, ``get_libero_path``
    live there), whichever layout is installed."""
    import libero
    try:
        from libero import libero as inner   # upstream layout: libero.libero
        if hasattr(inner, "get_libero_path"):
            return inner
    except ImportError:
        pass
    return libero                            # LIBERO-PRO's flattened layout


def write_libero_settings() -> Path:
    """LIBERO reads ``~/.libero/config.yaml`` at import and, when the
    file is missing, asks on stdin where to keep datasets; on the bridge
    that stdin is the control line, and the question would swallow the
    host's first request. Write the package's own default paths first so
    the import never asks. Nothing here may import ``libero``: the top
    level package is located by name only (``find_spec`` of a dotted
    name imports the parent, which is the very import being pre-empted),
    and the inner package directory, where upstream's layout keeps
    ``bddl_files``, is found on disk. Some forks ship the top-level
    ``libero/`` without an ``__init__.py`` (a namespace package: no
    origin, only search locations); the directory is the same."""
    spec = importlib.util.find_spec("libero")
    if spec is None:
        raise ImportError("libero is not installed in this simulator image")
    if spec.origin is not None:
        root = Path(spec.origin).parent
    elif spec.submodule_search_locations:
        root = Path(next(iter(spec.submodule_search_locations)))
    else:
        raise ImportError("libero is not installed in this simulator image")
    if (root / "libero" / "__init__.py").exists():   # upstream: libero.libero
        root = root / "libero"
    settings_dir = Path(os.environ.get("LIBERO_CONFIG_PATH", "~/.libero")).expanduser()
    settings_dir.mkdir(parents=True, exist_ok=True)
    path = settings_dir / "config.yaml"
    path.write_text(yaml.safe_dump({
        "benchmark_root": str(root),
        "bddl_files": str(root / "bddl_files"),
        "init_states": str(root / "init_files"),
        "datasets": str(root.parent / "datasets"),
        "assets": str(root / "assets"),
    }))
    return path


def _bddl_language(get_libero_path, task) -> str:
    """The task sentence from its bddl ``(:language ...)`` line, the
    AUTHORITATIVE source: perturbed variants (the *_task cells) change
    goal AND language in the bddl while the fork's static task map still
    returns the original sentence; reading task.language would hand the
    agent the WRONG instruction for an entire protocol column."""
    bddl_path = os.path.join(get_libero_path("bddl_files"), task.problem_folder, task.bddl_file)
    m = re.search(r"\(:language\s+(.+?)\)\s*$", open(bddl_path).read(), re.MULTILINE)
    return m.group(1).strip() if m else getattr(task, "language", "")


class LiberoLoader:
    success_on_step_only = False

    def tasks(self, cfg: dict, task_suite: str) -> list[dict]:
        """Every task of a suite with its sentence, without building an
        env (the catalog ``openrua benchmarks <name>`` prints)."""
        write_libero_settings()
        lib = _libero()
        benchmark = importlib.import_module(lib.__name__ + ".benchmark")
        suite = benchmark.get_benchmark_dict()[task_suite]()
        return [{"task_id": i, "language": _bddl_language(lib.get_libero_path, suite.get_task(i))}
                for i in range(suite.n_tasks)]

    def create(self, cfg: dict, task_suite: str, task_id: int):
        import inspect

        write_libero_settings()
        lib = _libero()
        benchmark = importlib.import_module(lib.__name__ + ".benchmark")
        OffScreenRenderEnv = importlib.import_module(lib.__name__ + ".envs").OffScreenRenderEnv
        get_libero_path = lib.get_libero_path

        suite = benchmark.get_benchmark_dict()[task_suite]()
        task = suite.get_task(task_id)
        res = cfg.get("machine", {}).get("cameras", {}).get(
            "resolution", [640, 480])
        env = OffScreenRenderEnv(
            bddl_file_name=os.path.join(
                get_libero_path("bddl_files"), task.problem_folder, task.bddl_file
            ),
            # JOINT_POSITION is the config's base action space (real-robot
            # shape: both graph ports sit above a joint layer; FJT tracks
            # joints natively, twist runs differential IK like moveit_servo).
            # OSC was rejected after measurement: its null-space bias fights
            # joint-space goals (0.23 rad residual, see plan P1 log).
            controller=cfg.get("machine", {}).get("controller",
                                                  "JOINT_POSITION"),
            camera_heights=res[1],
            camera_widths=res[0],
            # Termination belongs to the evaluator (triple-OR rule), never to
            # the env: the default horizon=1000 made the env refuse stepping
            # mid-trial (smoke seed1 hit "executing action in terminated
            # episode" and the agent inferred a phantom time budget). The
            # motion-step budget question vs the VLA protocol's max_steps is a
            # disclosed protocol asymmetry (plan P5 ledger).
            horizon=int(cfg.get("protocol", {}).get("horizon", 10**9)),
        )
        language = _bddl_language(get_libero_path, task)
        # LIBERO-Mem counts how many steps a subgoal holds. A watchdog
        # probe or final verdict must not count as another step.
        params = inspect.signature(env.env._check_success).parameters
        self.success_on_step_only = "inc" in params
        return env, {
            "suite": suite,
            "task": task,
            "task_id": task_id,
            "language": language,
        }

    def init_state(self, ctx: dict, seed: int):
        """Fixed benchmark init-state files, the seed indexing into them;
        a task without a file (LIBERO-Mem ships four of ten) starts from
        a seeded reset instead."""
        try:
            states = ctx["suite"].get_task_init_states(ctx["task_id"])
        except FileNotFoundError:
            return {"seed": seed}
        return states[seed]

    def reset(self, env, ctx: dict, state) -> None:
        if isinstance(state, dict) and "seed" in state:
            env.seed(state["seed"])
            env.reset()
        else:
            env.reset()
            env.set_init_state(state)
        if hasattr(env.env, "reset_subgoal_progress"):
            env.env.reset_subgoal_progress()
            # The pinned LIBERO-Mem reset clears the counters but leaves
            # the previous episode's permanent failure flag set.
            if hasattr(env.env, "_overshot"):
                env.env._overshot = False

    def success(self, env) -> bool:
        """The benchmark's ORIGINAL BDDL goal predicate, in place."""
        if self.success_on_step_only:
            return bool(env.env._check_success(inc=True))
        return bool(env.check_success())

    def task_info(self, env, ctx: dict) -> dict:
        return {
            "language": ctx.get("language")
            or getattr(ctx.get("task"), "language", ""),
            "name": getattr(ctx.get("task"), "name", ""),
        }


LOADER = LiberoLoader()
