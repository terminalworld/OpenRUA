"""Mistral Vibe's native terminal with an isolated API key profile."""
from __future__ import annotations

import os
from pathlib import Path
import re

from openrua.agents.base import Agent, NotSignedIn, PreparedProfile, ProfileLogin, _copy_profile


class Vibe(Agent):
    model_selection = False
    requires_api_key = True

    def login_hint(self, creds_home):
        return ("To use API billing and make Vibe your default agent, run openrua config set --user "
                "--agent vibe --auth api --api-key-file /absolute/path/to/key")

    def inspect_login(self, source):
        return ProfileLogin(False, "This preview requires an explicit Mistral API key file.")

    def prepare_profile(self, source, dest, **kwargs):
        raise NotSignedIn("Vibe requires an explicit API key file.", hint=self.login_hint(source))

    def read_api_key(self, path):
        key = super().read_api_key(path)
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", key):
            raise ValueError("Use the raw Mistral API key without a variable name or quotes.")
        return key

    def prepare_api_profile(self, key_file: Path, dest: Path, **kwargs):
        key = self.read_api_key(key_file)
        directory, _ = _copy_profile(key_file, dest, None, False, "")
        with os.fdopen(os.open(directory / self.credentials.filename, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as stream:
            stream.write(f"MISTRAL_API_KEY={key}\n")
        return PreparedProfile(directory, self.sandbox_mounts(directory), lambda: [key])

    def interactive_argv(self, sandbox, model, proxy, options=None, prompt=None, limits=None, **kwargs):
        if any((limits or {}).get(key) is False for key in ("web_search", "account_connectors")):
            raise ValueError("Vibe cannot disable web search or account connectors through OpenRUA.")
        if options:
            raise ValueError("Choose Vibe settings in the native terminal.")
        env = ["-e", f"{self.credentials.config_env}={self.credentials.mount_point}"]
        if proxy:
            env.extend(["-e", f"HTTPS_PROXY={proxy}", "-e", f"HTTP_PROXY={proxy}"])
        argv = [*self.exec_argv(sandbox, env, interactive=True), self.binary]
        if model and model != self.default_model:
            argv.extend(["--model", model])
        if prompt:
            argv.extend(["--", prompt])
        return argv

    def resume_argv(self, sandbox, model, proxy, **kwargs):
        return [*self.interactive_argv(sandbox, self.default_model, proxy, **kwargs), "--resume"]


HOOKS = Vibe
