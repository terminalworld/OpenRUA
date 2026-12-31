"""Resolve one agent's user defaults consistently, including explicit pins."""

from openrua.agents.registry import resolve as resolve
from openrua.config import paths


def project_model(saved: dict, requested: str | None) -> str | None:
    """Keep a project's model only when it belongs to the chosen agent."""
    if requested is None:
        return saved.get('model')
    return saved.get('model') if paths.agent_key(requested) == paths.agent_key(saved.get('agent') or '') else None
