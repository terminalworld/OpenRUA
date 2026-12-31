"""Agents: the contract, the registry, the launcher, the prompts.

Every fact about a particular coding agent lives in its manifest
(``configs/agents/<name>.yaml``) and its hooks module
(``plugins/agents/<hooks>.py``); every consumer reaches an agent through
``get(name)``. Configs carry ``agent.name`` (the package default is in
``configs/config.yaml``), recorded per trial in ``operator_meta.agent``
so post-hoc tools resolve the agent a trial actually ran.
"""

from openrua.agents.base import HOOK_NAMES, Agent, Credentials, PreparedProfile, ProfileLogin, version_from_output, saved_permissions  # noqa: F401
from openrua.agents.credentials import api_key_file, prepare_profile, resolve_profile  # noqa: F401
from openrua.agents.prompts import PROMPT, RESUME_PROMPT  # noqa: F401
from openrua.agents.registry import (  # noqa: F401
    Listed, Manifest, available, compose, fact_sha256, get, manifest, manifests, preinstall, preparation,
    require_batch, require_chat, split_pin, whitelist,
)
