"""Change the native agent sandbox while the original owner keeps the robot."""

from __future__ import annotations

from contextlib import ExitStack
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from openrua import agents
from openrua.agents.registry import resolve
from openrua.config import paths
from openrua.errors import UnavailableError, UsageError
from openrua.runner import bringup, live, live_state as state, native_history
from openrua.runner.control import terminal_lock
from openrua.sandbox.down import down


def idle(sandbox):
    """The ROS CLI starts a discovery cache even after a simple topic listing."""
    result = subprocess.run(["docker", "top", sandbox, "-eo", "pid,stat,comm,args"], text=True,
                            capture_output=True, timeout=10)
    rows = result.stdout.splitlines()
    if result.returncode or len(rows) < 2 or not rows[1].strip() or not rows[1].split()[0].isdigit():
        raise UnavailableError("Cannot check processes in the current sandbox.")
    busy = []
    for row in rows[2:]:
        fields = row.split(None, 3)
        if len(fields) < 4:
            raise UnavailableError("Cannot identify a process in the current sandbox.")
        _, status, program, command = fields
        if status.startswith("Z") or command.startswith(
                "/usr/bin/python3 -c from ros2cli.daemon.daemonize import main; main() --name ros2-daemon "):
            continue
        busy.append(program)
    if busy:
        raise UnavailableError("The agent sandbox still has running processes (" + ", ".join(busy[:5]) +
                               "). Close the terminals and stop background programs before switching.",
                               hint=f"Inspect them with docker top {sandbox[:12]} -eo pid,comm.")


def selection(home, agent, model):
    """Both processes resolve the requested agent from their own trusted settings."""
    if not isinstance(agent, str) or paths.split_pin(agent)[0] not in {e.name for e in paths.available("agents")}:
        raise UsageError("Choose a bundled agent from openrua agents.")
    adapter, selected = resolve(home, agent)
    if "interactive_argv" not in adapter.capabilities:
        raise UsageError(f"{agent} has no native terminal.")
    key = agents.api_key_file(adapter, selected.get("auth"))
    source = key or agents.resolve_profile(adapter, selected.get("credentials_dir"),
                                           paths.credentials_dir(home) / adapter.name,
                                           user_home=Path.home(), environment=os.environ)
    selected["model"] = model or selected.get("model") or adapter.default_model
    selected["options"] = {**adapter.default_options, **selected.get("options", {})}
    return adapter, selected, key, str(source.resolve())


class Handoff:
    """Only the up process owns these handles. Never start or reset a robot here."""

    def __init__(self, request, cfg, project, network, domain, machine, current, history):
        self.name, self.home = request.name, request.home
        self.cfg, self.project = cfg, project
        self.network, self.domain, self.machine = network, domain, machine
        self.current, self.history = current, history
        self.pending = None
        self.identity = project.stat()

    def shutdown(self):
        try:
            if self.pending:
                down(self.pending)
                self.pending = None
        finally:
            live.stop_resources(self.current, self.machine.shutdown)

    def __call__(self, *, sandbox, agent, source, model=None, history=None):
        directory = paths.sandbox_dir(self.name, self.home)
        with terminal_lock(directory, switch=True):
            return self._replace(directory, sandbox, agent, source, model, history)

    def _replace(self, directory, sandbox, agent, source, model, history):
        if any(value is not None and not isinstance(value, str) for value in (model, history)):
            raise UsageError("Invalid agent model or history name.")
        old = state.load(self.name, self.home)
        old.pop("pending_sandbox", None)  # A final state write may have failed after successful removal.
        if self.pending or sandbox != self.current or old['sandbox'] != sandbox:
            raise UnavailableError("The session changed. Check its current agent before switching.")
        if not os.path.samestat(self.identity, self.project.stat()):
            raise UsageError("The project directory changed. Check the current workspace before switching.")
        if directory.resolve().is_relative_to(self.project):
            raise UsageError("Keep the OpenRUA home outside the project to separate agent profiles.")
        idle(sandbox)
        adapter, selected, key_file, expected = selection(self.home, agent, model)
        if source != expected:
            raise UsageError("The session owner uses a different login location. Check the agent settings.")
        if paths.agent_key(agent) == paths.agent_key(old["agent_spec"]):
            raise UsageError("The session already uses this agent.")
        limits = old['limits']
        model, options = selected["model"], selected["options"]
        proxy = (live.ensure_proxy(self.network, "\n".join(adapter.whitelist))
                 if limits["internet"] == "model-only" else "")
        backend = self.cfg['machine']['backend']
        endpoint = bringup.agent_proxy_url(backend, proxy)
        if not adapter.interactive_argv("sandbox", model, endpoint, options=options, limits=limits):
            raise UsageError(f"{agent} has no native terminal.")
        with ExitStack() as incoming:
            mount = incoming.enter_context(native_history.use(
                self.home, history, self.project, selected['name'], adapter)) if history else None
            dest = Path(tempfile.mkdtemp(dir=directory, prefix=adapter.name + "-"))
            cleanup = incoming.enter_context(ExitStack())
            cleanup.callback(shutil.rmtree, dest)
            cfg = dict(self.cfg, agent=selected)
            mounts = live.profile_mounts(self.home, adapter, selected, dest / "profile", key_file, limits)
            if mount:
                mounts = (*mounts, mount)
            _, mounts = live.project_mounts(cfg, self.project, dest, self.home, adapter, mounts)
            _, _, candidate = bringup.prepare_sandbox(
                cfg, dest, old['sim'], dest.name, self.network,
                bringup.internet_access(proxy), mounts, self.domain, self.project, False)
            self.pending = candidate
            try:
                state.save(self.name, self.home, **old, pending_sandbox=candidate)
                if backend['kind'] == 'sim' and backend['ros_distro'] not in bringup.NAMES_RESOLVE:
                    address = bringup.address_on(self.machine.container_id, self.network)
                    bringup.sandbox_peers(candidate, bringup.peers_profile([address]))
                version = live.check_agent_cli(candidate, adapter, backend, old['robot'])
                probe = subprocess.run(bringup.graph_probe(candidate), capture_output=True, text=True, timeout=15)
                if probe.returncode:
                    raise UnavailableError(f"The new sandbox cannot see the ROS graph. {probe.stderr.strip()}")
                if reason := self.machine.stopped():
                    raise UnavailableError(reason)
                idle(sandbox)
                updated = dict(old, sandbox=candidate, agent=adapter.name, agent_spec=selected['name'],
                               agent_title=adapter.title or adapter.name, model=model, options=options,
                               agent_version=agents.version_from_output(version) or adapter.version,
                               mounts=list(mounts), proxy=endpoint, auth_mode="api" if key_file else "native",
                               permissions=agents.saved_permissions(adapter, {}))
                updated.pop("native_history", None)
                if history:
                    updated['native_history'] = history
                state.save(self.name, self.home, **updated, pending_sandbox=sandbox)
            except BaseException:
                try:
                    down(candidate)
                except BaseException:
                    cleanup.pop_all()
                    self.history.enter_context(incoming.pop_all())
                    raise
                self.pending = None
                state.save(self.name, self.home, **old)
                raise
            cleanup.pop_all()
            self.current, self.pending = candidate, sandbox
            try:
                down(sandbox)
                self.pending = None
                self.history.close()
                state.save(self.name, self.home, **updated)
            finally:
                self.history.enter_context(incoming.pop_all())
        print(f"[up] {adapter.name} is ready in sandbox {candidate[:12]}.", flush=True)
        return candidate
