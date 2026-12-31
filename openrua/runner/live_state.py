"""Retained session facts, separate from whether its robot is running."""

from __future__ import annotations

import os
import shlex
from pathlib import Path
import tempfile

import yaml

from openrua.config import paths
from openrua.errors import NotFound, UnavailableError, UsageError

DEFAULT_NAME = "openrua"


def check_profile_location(directory: Path, project: Path | None) -> None:
    """Keep session profiles and credentials out of the mounted project."""
    if project is not None and directory.resolve().is_relative_to(project.expanduser().resolve()):
        raise UsageError("Keep the OpenRUA home outside the project to separate agent profiles.",
                         hint="Use openrua --home /path/outside/project or choose another project.")


def project_identity(project: Path, *, hint: str = "") -> dict[str, int]:
    """A running sandbox keeps its original directory even if the path is reused."""
    try:
        info = project.stat()
    except OSError as exc:
        raise UsageError(f"Cannot check the project directory at {project}. {exc}", hint=hint) from exc
    return {"device": info.st_dev, "inode": info.st_ino}


def check_project(facts: dict, *, name: str = "", home: Path | None = None) -> None:
    if "project_identity" not in facts:  # Earlier sessions only recorded a path.
        return
    hint = "Check the project directory before starting again."
    if name:
        command = ["openrua"] if home is None or home == paths.home() else ["openrua", "--home", str(home)]
        check = shlex.join([*command, "ps", "--name", name])
        stop = shlex.join([*command, "down", "--name", name])
        hint = f"Inspect the old session with {check}. When it is safe to stop, run {stop}."
    if not isinstance(facts.get("project"), str) or not facts["project"]:
        raise UsageError("The session record is missing its project directory.", hint=hint)
    if project_identity(Path(facts["project"]), hint=hint) != facts["project_identity"]:
        raise UsageError(f"The project directory at {facts['project']} has been replaced.", hint=hint)


def container_names(name: str) -> tuple[str, str]:
    """(robot container, sandbox container) for a handle."""
    return f"{name}-sim", f"{name}-sandbox"


def path(name: str, home: Path) -> Path:
    return paths.sandbox_dir(name, home) / "state.yaml"


def save(name: str, home: Path, **facts) -> None:
    """Replace retained facts only after the complete new snapshot is written."""
    target = path(name, home)
    target.parent.mkdir(parents=True, exist_ok=True)
    content = yaml.safe_dump(facts, sort_keys=False)
    fd, temporary = tempfile.mkstemp(prefix=".state-", dir=target.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(content)
        os.replace(temporary, target)
    finally:
        Path(temporary).unlink(missing_ok=True)


def load(name: str, home: Path, *, require_running: bool = True) -> dict:
    p = path(name, home)
    if not p.is_file():
        raise NotFound(f"no live robot named {name!r} (nothing at {p})",
                       hint=f"openrua up <robot> --name {name}")
    try:
        facts = yaml.load(p.read_text(), Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise UnavailableError(f"Cannot read the session record at {p}.",
                               hint="Inspect the file before restarting this session.") from exc
    if not isinstance(facts, dict) or not facts:
        raise UnavailableError(f"Invalid session record at {p}.")
    if require_running and facts.get("status", "running") != "running":
        raise NotFound(f"session {name!r} is stopped; its files remain at {p.parent}",
                       hint="start a new session with openrua up <robot> --name <new-name>")
    return facts



def reserve(name: str, home: Path) -> None:
    """Claim a new handle without overwriting retained or active materials."""
    directory = paths.sandbox_dir(name, home)
    directory.parent.mkdir(parents=True, exist_ok=True)
    try:
        directory.mkdir()
    except FileExistsError as exc:
        raise UsageError(
            f"session directory already exists: {directory}",
            hint=f"use --name <new-name> to keep it, or explicitly delete it with "
                 f"openrua --home {home} clean --name {name}") from exc


def stopped(name: str, home: Path) -> None:
    """Mark a stopped session while retaining its files and native agent profile."""
    if path(name, home).is_file():
        facts = load(name, home, require_running=False)
        facts["status"] = "stopped"
        facts.pop("pending_sandbox", None)
        save(name, home, **facts)
