"""Finding agents: manifests under configs/agents, code behind ``entry_point``.

A manifest (``<name>.yaml``) is read and validated without importing any
code; the module its ``entry_point`` names is imported only when an
``Agent`` is actually needed. A bundled name resolves under
``openrua/plugins/agents/``; a manifest of your own is passed as a path
and its entry_point is a path relative to it (``./my_agent.py``). Both
expose ``HOOKS``, an Agent subclass.
"""

from __future__ import annotations

import hashlib
import importlib
import importlib.util
import json
import logging
import sys
from dataclasses import dataclass
from pathlib import Path

from openrua import config
from openrua.agents.base import Agent, Credentials
from openrua.config import paths
from openrua.errors import ConfigError, NotFound, UsageError

_log = logging.getLogger(__name__)


@dataclass(frozen=True)
class Manifest:
    """One validated manifest and where it came from."""
    name: str
    path: Path
    fields: dict                       # the validated manifest as a dict
    install_template: str = ""

    @property
    def install(self) -> str:
        return self.fields["install"]

    @property
    def whitelist(self) -> tuple[str, ...]:
        return tuple(self.fields["whitelist"])


split_pin = paths.split_pin


def _read(path: Path, version: str | None = None) -> Manifest:
    """Validate one manifest. ``version`` pins the CLI (from ``name@version``
    or a config's ``agent.version``); without a pin the install line
    installs whatever is current, and no version check is minted."""
    m = config.validate(config.AgentManifest, config.load_yaml(path), path)
    fields = config.dump(m)
    version = version or m.version
    if version and not paths.valid_agent_version(version):
        raise UsageError('invalid CLI version; use a release identifier without shell syntax')
    fields["version"] = version
    install = fields["install"]
    fields["install"] = (install.replace("{version}", version) if version
                         else install.replace("@{version}", "").replace("{version}", ""))
    if fields.get("entry_point"):
        fields["entry_point"] = paths.entry_point("agents", fields["entry_point"], path)
    return Manifest(m.name, path, fields, install)


def manifests() -> list[Manifest]:
    """Every bundled agent manifest, validated. A manifest that fails
    validation is logged and skipped; it hides nothing else."""
    out: list[Manifest] = []
    for e in paths.available("agents"):
        try:
            out.append(_read(e.path))
        except Exception as exc:  # noqa: BLE001
            _log.warning("agent manifest %s skipped: %s", e.path, exc)
    return out


def manifest(spec: str, version: str | None = None) -> Manifest:
    """The manifest for ``name`` or ``name@version`` (a bundled name or a
    path); unknown names list what exists."""
    if not spec:
        raise ValueError("agent name is empty; a resolved config always carries agent.name")
    name, pin = split_pin(spec)
    return _read(paths.find("agents", name), version=pin or version)


def _load_hooks(entry_point: str) -> type[Agent]:
    """The ``HOOKS`` class of a resolved entry point: a module path
    (``openrua.plugins.agents.<name>``) or an absolute file path."""
    if entry_point.endswith(".py"):
        module = _import_file(Path(entry_point))
    else:
        try:
            module = importlib.import_module(entry_point)
        except ModuleNotFoundError as e:
            if e.name != entry_point:
                raise
            raise NotFound(f"entry_point module {entry_point!r} not found") from None
    cls = getattr(module, "HOOKS", None)
    if not (isinstance(cls, type) and issubclass(cls, Agent)):
        raise TypeError(f"{module.__name__} exposes no HOOKS (an Agent subclass)")
    return cls


def _import_file(path: Path):
    """Import one module by file path under a private name, so two files
    of the same stem never collide. A failure removes the
    half-initialised module so a retry starts clean."""
    modname = f"_openrua_entry_point_{path.stem}_{abs(hash(str(path)))}"
    if modname in sys.modules:
        return sys.modules[modname]
    spec = importlib.util.spec_from_file_location(modname, path)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[modname] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(modname, None)
        raise
    return module


def compose(m: Manifest) -> Agent:
    """Manifest + entry point -> Agent. Without ``entry_point:`` the plain
    contract class is used; it has no launch command, which check_agent
    reports."""
    fields = dict(m.fields)
    fields['install_template'] = m.install_template or m.install
    entry = fields.pop("entry_point", None)
    cls = _load_hooks(entry) if entry else Agent
    if fields.get("credentials") is not None:
        creds = dict(fields["credentials"])
        if creds.get("login") is not None:
            creds["login"] = tuple(creds["login"])
        fields["credentials"] = Credentials(**creds)
    fields["whitelist"] = tuple(fields.get("whitelist", ()))
    if fields.get("version_argv") is not None:
        fields["version_argv"] = tuple(fields["version_argv"])
    try:
        return cls(**fields)
    except ValueError as exc:
        raise ConfigError(f"{m.name}: {exc}") from exc


def get(spec: str, home: Path | None = None, version: str | None = None) -> Agent:
    """The Agent for an ``agent.name`` (or ``name@version``, or a manifest
    path): manifest found, entry point imported. ``version`` is a
    config's ``agent.version``. ``home`` is accepted for call-site
    symmetry and unused: agents are bundled or passed as paths."""
    del home
    return compose(manifest(spec, version))


def resolve(home: Path, spec: str | None):
    package = config.load_user_config(paths.package_config_path())
    user = config.load_user_config(paths.config_path(home))
    requested = spec or config.default_agent_name(package, user) or ''
    selected = config.layer_agent({}, package, user, agent=requested or None)
    _, pin = paths.split_pin(selected['name'])
    selected['name'] = paths.agent_key(selected['name'])
    if pin:
        selected['version'] = pin
    return get(selected['name'], home, version=selected.get('version')), selected


def require_chat(agent: Agent) -> None:
    """Check shared chat separately from the CLI's own terminal."""
    if "conversation" not in agent.capabilities:
        hint = "Run openrua --setup to choose a chat agent."
        if "interactive_argv" in agent.capabilities:
            hint += " For the agent's own terminal in a configured project, use openrua agent."
        elif "launch_argv" in agent.capabilities:
            hint += " For a scripted task, use openrua exec."
        raise UsageError(f"{agent.name} does not support shared chat.", hint=hint)


def require_batch(agent: Agent) -> None:
    """Check the selected adapter before allocating resources for a batch task."""
    if "launch_argv" not in agent.capabilities:
        raise UsageError(f"{agent.name} cannot run unattended tasks.",
                         hint="Run openrua agents and choose a batch agent with --agent.")


@dataclass(frozen=True)
class Listed:
    name: str
    path: Path
    agent: Agent | None    # None when the entry point failed to load
    error: str | None = None


def available() -> list[Listed]:
    """Every bundled agent, each composed in isolation: a broken entry
    point is listed with its error and hides nothing else."""
    out: list[Listed] = []
    for m in manifests():
        try:
            out.append(Listed(m.name, m.path, compose(m)))
        except Exception as exc:  # noqa: BLE001
            _log.warning("agent %s failed to load: %s", m.path, exc)
            out.append(Listed(m.name, m.path, None, error=str(exc)))
    return out


def fact_sha256(agent, kind: str) -> str:
    """The hash of one agent's baked-in fact: its install line
    (``install``) or its whitelist (``whitelist``). Takes an Agent or a
    Manifest."""
    if kind == 'install':
        fields = agent.fields if isinstance(agent, Manifest) else vars(agent)
        text = json.dumps([fields.get('prepare', ''), fields.get('prepare_check', ''),
                           agent.install_template or agent.install], sort_keys=True)
    else:
        text = "\n".join(agent.whitelist)
    return hashlib.sha256(text.encode()).hexdigest()


def preinstall(agents) -> str:
    """One shell chain installing every agent's CLI (the sandbox image's
    PREINSTALL slot). Takes Agents or Manifests; nothing to install
    contributes nothing."""
    return " && ".join(a.install for a in agents if a.install)


def preparation(agents) -> str:
    """Prepare only dependencies whose native compatibility check fails."""
    stages = []
    for agent in agents:
        fields = agent.fields if isinstance(agent, Manifest) else vars(agent)
        command, check = fields.get('prepare'), fields.get('prepare_check')
        if command:
            stages.append(f'if ! ({check}); then ({command}); fi && ({check})')
    return ' && '.join(stages)


def whitelist(agents) -> tuple[str, ...]:
    """The union of the agents' proxy whitelists, first occurrence order.
    Takes Agents or Manifests."""
    seen: list[str] = []
    for a in agents:
        for line in a.whitelist:
            if line not in seen:
                seen.append(line)
    return tuple(seen)
