"""Reading and layering config files: yaml in, validated dicts out.

Every file is validated against its schema model; unknown keys are
errors. Consumers read plain dicts (``dump()``): defaults filled in,
absent optionals left out.

``compose`` assembles one resolved config from a robot (type or
instance), a simulator and, when named, a benchmark, plus the defaults
files; ``load_config`` is the benchmark-first entry the runner uses;
``assemble`` folds robot type, embodiments and install into the
``machine:`` dict every downstream unit reads. ``apply_suite_overrides``
and ``normalize_arms`` derive the per-suite view a trial actually runs.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml
from pydantic import BaseModel, ValidationError

from openrua import containers
from openrua.config import paths
from openrua.config.inputs import driver_images, install_digest
from openrua.config.schema import (SIM_CAMERA, Benchmark, CameraType, Machine,
                                   ResolvedConfig, RobotInstance, RobotInstanceOverType,
                                   RobotType, SimulatorProfile, UserConfig, sim_image)
from openrua.errors import ConfigError, NotFound, PersonalConfigError, UsageError


_PROJECT_CHOICES = {"robot", "simulator", "benchmark"}


def validate(model: type[BaseModel], data: Any, source: str | Path) -> BaseModel:
    """Validate ``data`` (parsed yaml) against ``model``; raise ConfigError
    naming ``source`` and each bad key path."""
    try:
        return model.model_validate(data if data is not None else {})
    except ValidationError as e:
        lines, moved = [], []
        for err in e.errors():
            loc = ".".join(str(x) for x in err["loc"]) or "<root>"
            message = err["msg"].removeprefix("Value error, ")
            if model is UserConfig and err["type"] == "extra_forbidden" and loc in _PROJECT_CHOICES:
                moved.append(loc)
            else:
                lines.append(f"  {loc}: {message}")
        if moved:
            lines.append(f"  Remove these project settings from this file: {', '.join(moved)}. "
                         "Keep your agent preferences. To reuse the environment, run openrua init "
                         "in the intended project and choose it there.")
        raise ConfigError(f"{source}: invalid configuration\n"
                          + "\n".join(lines),
                          hint="openrua config schema prints every key and its meaning") from None


def dump(model: BaseModel) -> dict:
    """The dict consumers read: defaults filled in, absent optionals
    (None) left out so ``cfg.get(key, default)`` keeps its meaning."""
    return model.model_dump(exclude_none=True, by_alias=True)


def load_yaml(path: Path) -> Any:
    try:
        return yaml.safe_load(path.read_text())
    except yaml.YAMLError as e:
        # Parser excerpts can contain private settings.
        mark = getattr(e, "problem_mark", None)
        where = f" at line {mark.line + 1}, column {mark.column + 1}" if mark else ""
        problem = getattr(e, "problem", None)
        detail = f": {problem}" if problem else ""
        raise ConfigError(f"{path}: not valid YAML{where}{detail}") from None
    except (UnicodeError, OSError) as e:
        raise ConfigError(f"{path}: cannot read YAML: {e}") from None


def load_user_config(path: Path) -> UserConfig:
    """The user's defaults file; absent = no defaults."""
    if not path.is_file():
        return UserConfig()
    try:
        user = validate(UserConfig, load_yaml(path), path)
        containers.check_run_args(user.sandbox.run_args)
    except ConfigError as exc:
        raise PersonalConfigError(exc.message, hint=(
            'Run openrua config check --user after editing. '
            'See openrua config schema --user for supported settings.')) from exc
    except ValueError as exc:
        raise PersonalConfigError(f"{path}: {exc}", hint="Run openrua config check --user after editing.") from exc
    return user


def default_agent_name(*defaults: UserConfig) -> str | None:
    """The agent the defaults files name, highest layer that wrote it."""
    name = None
    for d in defaults:
        name = d.agent or name
    return name


def layer_agent(bench_agent: dict, *defaults: UserConfig, agent: str | None = None) -> dict:
    """The resolved ``agent:`` section for one agent: the defaults
    files' facts about it (``agents.<name>``, lowest layer first: the
    package's file, then the user's), then the benchmark's agent
    section over them. The agent is ``agent`` (a command's --agent),
    else the benchmark's ``agent.name``, else the defaults' name. A
    benchmark section naming a different agent is that agent's and is
    left out; ``options`` merge key by key, every other key is replaced
    by the higher layer."""
    name = agent or bench_agent.get("name") or default_agent_name(*defaults)
    if not name:
        raise ConfigError("no agent named", hint="openrua config set --agent <name>, or "
                          "agent.name in the benchmark file, or --agent")
    base, pin = paths.split_pin(name)
    canonical = paths.agent_key(name)
    keys = tuple(dict.fromkeys((base, canonical, name)))
    layers = [d.agents[key].model_dump(exclude_unset=True, exclude_none=True)
              for d in defaults for key in keys if key in d.agents]
    bench_name = bench_agent.get('name')
    bench_base = paths.agent_key(bench_name) if bench_name is not None else None
    if bench_base in (None, canonical):
        layers.append({k: v for k, v in bench_agent.items() if k != "name"})
    out: dict = {"name": name}
    for layer in layers:
        for k, v in layer.items():
            if k == "options":
                out["options"] = {**out.get("options", {}), **(v or {})}
            else:
                out[k] = v
    if pin:
        # The explicit pin stays in name and outranks a configured version.
        out.pop('version', None)
    return out


def layer_sandbox(*defaults: UserConfig) -> dict:
    """The sandbox section comes from the defaults files only (a machine
    fact); the highest layer that wrote a key supplies it."""
    out: dict = {}
    for d in defaults:
        out.update(d.sandbox.model_dump(exclude_unset=True))
    return out


def _merge(dst: dict, src: dict) -> dict:
    """Deep merge ``src`` into ``dst`` in place; None deletes a key."""
    for k, v in src.items():
        if v is None:
            dst.pop(k, None)
        elif isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)
    return dst


def load_robot(robot: str, home: Path | None = None) -> tuple[str, dict]:
    """A robots/ file by bundled name or by path. Returns ``("type", facts)`` for a robot type or
    ``("instance", {"type": ..., "machine": ...})`` for a particular
    (usually real) robot; a file with a ``machine:`` section is an
    instance."""
    p = paths.find("robots", robot)
    data = load_yaml(p)
    if isinstance(data, dict) and "machine" in data:
        # Only the keys the file wrote, so an instance over a type replaces
        # exactly what it says (defaults are filled in after the merge).
        # Over a type the machine is partial (the type's gripper interface,
        # the instance's gripper behaviour) and is validated after the merge.
        model = RobotInstanceOverType if data.get("type") else RobotInstance
        inst = validate(model, data, p).model_dump(exclude_unset=True, by_alias=True)
        return "instance", {**inst, "source": str(p)}
    return "type", dump(validate(RobotType, data, p))


def load_simulator(sim: str, home: Path | None = None) -> dict:
    """A simulators/ file by bundled name or by path, validated
    (SimulatorProfile); the install's relative files made absolute."""
    del home
    p = paths.find("simulators", sim)
    s = dump(validate(SimulatorProfile, load_yaml(p), p))
    _absolutize_install(s["install"], p)
    return s


def load_benchmark(bench: str) -> tuple[Path, dict]:
    """A benchmarks/ file by bundled name or by path, validated
    (Benchmark); returns the file and the dict, the install's relative
    files made absolute."""
    p = paths.find("benchmarks", bench)
    parsed = validate(Benchmark, load_yaml(p), p)
    b = dump(parsed)
    # Only authored agent facts override user defaults. Filling native auth
    # here would silently replace an explicit API choice before composition.
    b['agent'] = parsed.agent.model_dump(exclude_unset=True, exclude_none=True)
    if b.get("install"):
        _absolutize_install(b["install"], p)
    for key in ('robot', 'simulator'):
        if b.get(key) and paths.is_path(b[key]):
            b[key] = str((p.resolve().parent / Path(b[key]).expanduser()).resolve())
    return p, b


def _absolutize_install(install: dict, declared_in: Path) -> None:
    """Files an install section names relative to its own yaml
    (``requirements``, a checkout's ``patch``) become absolute, and a
    ``shell`` gets ``here``: the declaration's own directory of files,
    ``<name>/`` next to ``<name>.yaml`` (the renderer copies it into the
    image for ``{here}``), so the section can be merged with another
    file's and rendered anywhere."""
    declared_in = Path(declared_in).expanduser().resolve()
    here = declared_in.parent

    def absolute(rel: str) -> str:
        q = Path(rel).expanduser()
        return str(q if q.is_absolute() else here / q)

    if install.get("requirements"):
        install["requirements"] = absolute(install["requirements"])
    for c in install.get("checkouts") or []:
        if c.get("patch"):
            c["patch"] = absolute(c["patch"])
    if install.get("shell"):
        install["here"] = str(here / declared_in.stem)


def install_for(sim: str, bench: str | None = None) -> dict:
    """The install a simulator, and a benchmark over it, declare: the
    simulator's section with the benchmark's written keys over it."""
    install = copy.deepcopy(load_simulator(sim)["install"])
    if bench:
        _, b = load_benchmark(bench)
        install.update(_written(b.get("install")))
    return install


def _written(overrides: dict | None) -> dict:
    """The keys a benchmark's install section actually writes."""
    return {k: v for k, v in (overrides or {}).items() if v is not None}


def image_source(sim: str, bench: str | None = None) -> Path:
    """The declaration that owns the effective installation recipe."""
    source = paths.find('simulators', sim).resolve()
    if bench:
        p, b = load_benchmark(bench)
        if _written(b.get("install")):
            source = p.resolve()
    return source


def image_owner(sim: str, bench: str | None = None) -> str:
    """The image key for a bundled or project-owned installation recipe."""
    source = image_source(sim, bench)
    if source.is_relative_to(paths.package_config_path().parent.resolve()):
        return source.stem
    return source.stem + '-' + install_digest(install_for(sim, bench))[:16]


def join_notes(*layers: dict | None) -> dict:
    """Notes from each file that describes part of a machine, in the
    order given, joined kind by kind: a later file adds to an earlier
    one's observations instead of replacing them."""
    out: dict = {}
    for layer in layers:
        for kind, lines in (layer or {}).items():
            out.setdefault(kind, []).extend(lines)
    return out


def assemble(robot_type: dict, embodiments: list[dict], install: dict,
             cameras: dict | None, source: str, engine: str | None = None,
             image: str = "", sim_notes: dict | None = None,
             scene_notes: dict | None = None) -> dict:
    """robot type + embodiments (simulator's, then the benchmark's) +
    install + the resolved engine + the image -> the ``machine:`` dict
    (Machine, validated). Later embodiments write over earlier ones,
    key by key; notes are joined: robot type, simulator, embodiments,
    benchmark scene."""
    m = copy.deepcopy(robot_type)
    notes = join_notes(robot_type.get("notes"), sim_notes,
                       *(e.get("notes") for e in embodiments), scene_notes)
    for e in embodiments:
        _merge(m, {k: v for k, v in e.items() if k != "notes"})
    m.pop("notes", None)
    if notes:
        m["notes"] = notes
    if cameras is not None:
        m["cameras"] = copy.deepcopy(cameras)
    backend = {"kind": "sim", "ros_distro": install["ros_distro"],
               "gpus": install.get("gpus", False), "image": image,
               "simulator": {"engine": engine}}
    if install.get("resources") is not None:
        backend["resources"] = install["resources"]
    m["backend"] = backend
    return dump(validate(Machine, m, source))


def resolve_cameras(machine: dict, declared_in: Path | None, source: str) -> dict:
    """Read the camera types ``machine.cameras.list`` names into
    ``machine.cameras.types``, in place: the bridge, preflight, the
    manifest and the tools then read one set of topics. A bare name is a
    camera of the simulation bridge; a real robot names each camera's
    type, and declares none with ``[]``. Type paths are relative to the
    file naming them."""
    cams = machine.setdefault("cameras", {})
    entries = cams.get("list")
    real = machine.get("backend", {}).get("kind") == "real"
    if entries is None and real:
        raise ConfigError(f"{source}: a real robot lists its cameras",
                          hint="cameras: {list: [{name: <name>, type: <type file>, "
                               "mount: wrist|fixed}]}, or list: [] for none")
    wanted = set()
    for e in entries if entries is not None else [SIM_CAMERA]:
        if isinstance(e, str):
            if real and entries is not None:
                raise ConfigError(f"{source}: camera {e!r} needs its type on a real robot",
                                  hint=f"{{name: {e}, type: <type file>, mount: wrist|fixed}}")
            wanted.add(SIM_CAMERA)
        else:
            wanted.add(e["type"])
    types = {}
    for t in sorted(wanted):
        spec = Path(t).expanduser()
        if paths.is_path(t) and not spec.is_absolute() and declared_in is not None:
            spec = declared_in.parent / spec
        p = paths.find("cameras", spec if paths.is_path(t) else t)
        types[t] = dump(validate(CameraType, load_yaml(p), p))
    cams["types"] = types
    return machine


def _instance_machine(inst: dict, home: Path | None) -> dict:
    """An instance's machine over its type's facts (when it names one)."""
    source = inst.get("source", "robot instance")
    if not inst.get("type"):
        return dump(validate(Machine, inst["machine"], source))
    spec = inst['type']
    if paths.is_path(spec):
        spec = str((Path(inst['source']).resolve().parent / Path(spec).expanduser()).resolve())
    kind, facts = load_robot(spec, home)
    if kind != "type":
        raise ConfigError(f"robot instance names type {inst['type']!r}, which is itself "
                          "an instance (has a machine: section)")
    m = copy.deepcopy(facts)
    notes = join_notes(facts.get("notes"), inst["machine"].get("notes"))
    _merge(m, {k: v for k, v in inst["machine"].items() if k != "notes"})
    m.pop("notes", None)
    if notes:
        m["notes"] = notes
    return dump(validate(Machine, m, f"{source} (over robot type {inst['type']})"))


def _who_embodies(robot: str, home: Path | None) -> list[str]:
    """Benchmarks whose scenes bring this robot type, for error hints."""
    out = []
    for e in paths.available("benchmarks"):
        try:
            b = validate(Benchmark, load_yaml(e.path), e.path)
        except ConfigError:
            continue
        if robot in b.scenes.robots:
            out.append(e.name)
    return out


@dataclass
class Composed:
    """One resolved config and where it came from."""
    cfg: dict
    suite: str | None
    task_id: int | None
    robot: str
    simulator: str | None      # None for a real-robot instance
    benchmark: str | None      # None for native scenes or free use of a real robot
    install: dict | None = None  # the simulator's install with the benchmark's over it
    source: str | None = None


def compose(robot: str | None, sim: str | None = None, bench: str | None = None,
            home: Path | None = None, agent: str | None = None,
            model: str | None = None) -> Composed:
    """robot (type or instance) + simulator + optional benchmark -> one
    resolved config (ResolvedConfig, validated) and the scene to load.

    A benchmark supplies robot and simulator when the arguments do not.
    A robot type needs
    a simulator that embodies it (its ``robots:``) or a benchmark whose
    ``scenes.robots`` does; a robot instance (a real robot) brings its
    own machine and takes no simulator. Without a benchmark the
    simulator's native scene is loaded; a real robot has no task catalog.
    """
    defaults = load_user_config(paths.package_config_path())
    user = load_user_config(paths.config_path(home))
    explicit_sim = sim
    b = bench_path = None
    if bench:
        bench_path, b = load_benchmark(bench)
        if sim and b.get('simulator'):
            expected = paths.find('simulators', b['simulator']).resolve()
            actual = paths.find('simulators', sim).resolve()
            if actual != expected:
                same_engine = paths.entry_point('simulators', load_simulator(sim)['entry_point'], actual) == paths.entry_point(
                    'simulators', load_simulator(b['simulator'])['entry_point'], expected)
                if paths.is_path(b['simulator']) or not same_engine:
                    raise ConfigError(f"benchmark {bench} requires simulator {b['simulator']}, not {sim}",
                                      hint=f'use --bench {bench} without overriding --sim')
        robot = robot or b.get("robot")
        sim = b.get("simulator") if sim is None else sim
    composed_install = None
    if b is not None and b.get("machine") and not robot:
        machine, simulator, robot = b["machine"], None, "(inline machine:)"
        resolve_cameras(machine, bench_path, str(bench_path))
    else:
        if not robot:
            raise UsageError("name a robot",
                             hint="openrua robots lists them; openrua config set --robot <name> "
                                  "makes one the default")
        kind, r = load_robot(robot, home)
        if kind == "instance":
            if explicit_sim and not (b and b.get("simulator") == explicit_sim):
                raise UsageError(f"{robot} is a robot instance with its own machine: "
                                 "and takes no --sim")
            machine, simulator = _instance_machine(r, home), None
            resolve_cameras(machine, Path(r["source"]), r["source"])
            # A launch command runs where its file is, so it may name the
            # driver's files relative to it.
            here = Path(r["source"]).resolve().parent
            machine["backend"].setdefault("cwd", str(here))
            # Build directories are named relative to the file too.
            build = machine["backend"].get("build") or {}
            machine["backend"]["build"] = {image: str((here / context).resolve())
                                           for image, context in build.items()}
            driver_images(machine['backend'])
        else:
            if not sim:
                raise UsageError(f"{robot} is a robot type: name the simulator that "
                                 "embodies it (--sim) or a benchmark (--bench)",
                                 hint="openrua simulators / openrua benchmarks list them; "
                                      "openrua config set --sim <name> makes one the default")
            s = load_simulator(sim, home)
            robot_name = paths.find('robots', robot).stem
            embodiments = [e for e in (s["robots"].get(robot_name),
                                       (b or {}).get("scenes", {}).get("robots", {}).get(robot_name))
                           if e]
            if not embodiments:
                brings = _who_embodies(robot, home)
                hint = (f"benchmarks that bring {robot}: {', '.join(brings)}; pass one "
                        "with --bench" if brings else "openrua robots / openrua simulators")
                raise ConfigError(f"simulator {sim} does not embody {robot} (it has: "
                                  f"{', '.join(sorted(s['robots'])) or 'none'})", hint=hint)
            install = copy.deepcopy(s["install"])
            install.update(_written((b or {}).get("install")))
            composed_install = install
            cameras = ((b or {}).get("scenes", {}).get("cameras")
                       or (s.get("native") or {}).get("cameras"))
            if not b and not s.get("native"):
                raise UsageError(f"simulator {sim} has no native scene: name a benchmark "
                                 "(--bench)", hint="openrua benchmarks lists them")
            machine = assemble(r, embodiments, install, cameras,
                               f"{robot} on {sim}" + (f" for {bench}" if bench else ""),
                               engine=paths.entry_point("simulators", s["entry_point"],
                                                        paths.find("simulators", sim)),
                               image=sim_image(paths.find('simulators', sim).stem),
                               sim_notes=s.get("notes"),
                               scene_notes=(b or {}).get("scenes", {}).get("notes"))
            resolve_cameras(machine, None, f"{robot} on {sim}")
            simulator = sim
    if b is not None:
        cfg = {k: copy.deepcopy(v) for k, v in b.items()
               if k in ("task", "protocol", "agent", "suite_overrides")}
        cfg["task"]["loader"] = paths.entry_point("benchmarks", b["entry_point"], bench_path)
        source = bench_path
    elif machine["backend"]["kind"] == "real":
        cfg = {}
        source = str(robot)
    else:
        sim_path, native = (None, None)
        if simulator:
            sim_path = paths.find("simulators", sim)
            native = load_simulator(sim, home).get("native")
        if native is None:
            raise UsageError(f"{robot} has no native scene: name a benchmark (--bench)")
        cfg = {"task": {"benchmark": sim_path.stem, "suites": [native["scene"]],
                        "init_states": "seeded-reset",
                        "loader": paths.entry_point("benchmarks", native["entry_point"],
                                                    sim_path)}}
        source = f"{sim} native scene"
    cfg["machine"] = machine
    cfg["agent"] = layer_agent(cfg.get("agent", {}), defaults, user, agent=agent)
    if model:
        cfg["agent"]["model"] = model
    cfg["sandbox"] = layer_sandbox(defaults, user)
    cfg = dump(validate(ResolvedConfig, cfg, source))
    if simulator:
        cfg['machine']['backend']['image'] = sim_image(image_owner(simulator, bench))
    suites = cfg.get("task", {}).get("suites", [])
    suite = (b or {}).get("scenes", {}).get("default_suite") or (suites[0] if suites else None)
    if suite is not None and suite not in suites:
        raise ConfigError(f"{source}: scenes.default_suite {suite!r} is not in task.suites")
    return Composed(cfg, suite, 0 if suite is not None else None, robot, simulator,
                    (b or {}).get("task", {}).get("benchmark") if b else None,
                    composed_install, str(bench_path) if b else str(robot) if simulator is None else str(paths.find('simulators', simulator)))


def load_config(path: Path | str, robot: str | None = None,
                home: Path | None = None, sim: str | None = None,
                agent: str | None = None, model: str | None = None) -> dict:
    """A benchmark config (name or path), assembled with its robot and
    simulator (the arguments win over the file's ``robot:`` /
    ``simulator:`` lines) and the defaults files; ``agent`` and
    ``model`` likewise win over the file's agent section. Returns the
    resolved dict (ResolvedConfig, validated)."""
    return compose(robot, sim, str(path), home, agent, model=model).cfg


def apply_suite_overrides(cfg: dict, task_suite: str) -> dict:
    """Deep-merge ``cfg["suite_overrides"][task_suite]`` into cfg, in place.

    ``None`` deletes a key: a suite whose robot mounts no gripper nulls
    ``machine.ports.gripper`` and ``machine.gripper`` so the robot and
    machine.yaml agree. Every consumer reads the result (the trial's
    config.yaml). The offline check uses a fresh copy for each suite.
    """
    def merge(dst: dict, src: dict) -> None:
        for k, v in src.items():
            if v is None:
                dst.pop(k, None)
            elif isinstance(v, dict) and isinstance(dst.get(k), dict):
                merge(dst[k], v)
            else:
                dst[k] = v

    ov = (cfg.get("suite_overrides") or {}).get(task_suite)
    if ov:
        merge(cfg, ov)
        # The override is authored as raw yaml; the merged view must still
        # fit the schema (a misspelled key in an override is the same
        # mistake as one in the profile).
        checked = dump(validate(
            ResolvedConfig, cfg, f"suite_overrides.{task_suite}"))
        cfg.clear()
        cfg.update(checked)
    return cfg


def normalize_arms(cfg: dict) -> dict:
    """Materialize ``machine.arms`` (the per-arm view), in place.

    Single-arm configs author the flat fields (``arm``/``ports``/
    ``gripper``/``frames``); this synthesizes ``arms[0]`` from them so
    every downstream unit (bridge ports, sensors, manifest, preflight)
    loops one uniform list. Multi-arm suites author ``machine.arms``
    explicitly in their suite override and the flat fields are ignored.
    Runs once here, lands in config.yaml; nobody else re-derives it.
    """
    m = cfg.get("machine")
    if not m or "arms" in m:
        return cfg
    ports = m.get("ports", {})
    tf = m.get("tf", {})
    frames = m.get("frames", {})
    arm = {
        "label": "",
        "joints": m.get("arm", {}).get("joints", []),
        "limits_rad": m.get("arm", {}).get("limits_rad", []),
        "single_point": m.get("arm", {}).get("single_point"),
        "gripper": m.get("gripper"),
        "ports": {k: ports[k] for k in
                  ("trajectory", "gripper", "twist", "wrench") if ports.get(k)},
        "hand_body": tf.get("hand_body"),
        "tf_base_body": tf.get("base_body"),
        "base_frame": frames.get("base"),
        "hand_frame": frames.get("hand"),
    }
    # The schema already required what a robot needs; only the written
    # facts are copied, never a stand-in.
    m["arms"] = [{k: v for k, v in arm.items() if v is not None or k == "gripper"}]
    return cfg


# One shared fallback when a config omits protocol.active_wall_clock_minutes.
# The bundled configs set the key explicitly.
DEFAULT_WALL_CLOCK_MIN = 30.0

# The budget used to be protocol.wall_clock_minutes, before it stopped
# counting time a trial spends suspended at a quota wall. A config still
# carrying the old key is refused rather than read as if nothing changed:
# accepting it would run active-time semantics under a name that
# promised total time.
LEGACY_WALL_CLOCK_KEY = "wall_clock_minutes"


def resolve_wall_clock_min(cfg: dict) -> float:
    """The trial's active wall-clock budget in minutes, from the config."""
    protocol = cfg.get("protocol", {})
    if LEGACY_WALL_CLOCK_KEY in protocol:
        raise ValueError(
            f"config uses protocol.{LEGACY_WALL_CLOCK_KEY}, which was renamed "
            "to protocol.active_wall_clock_minutes (the budget counts active "
            "time only, not time suspended at a quota wall). Fix it with:\n"
            f"  sed -i 's/{LEGACY_WALL_CLOCK_KEY}:/active_wall_clock_minutes:/' "
            "<config.yaml>")
    return float(protocol.get("active_wall_clock_minutes",
                              DEFAULT_WALL_CLOCK_MIN))
