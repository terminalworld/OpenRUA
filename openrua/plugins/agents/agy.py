"""Run Antigravity in its own terminal with explicit Gemini API authentication."""
from __future__ import annotations

import os
from pathlib import Path
import re

from openrua.agents.base import Agent, NotSignedIn, PreparedProfile, ProfileLogin, _copy_profile


class Antigravity(Agent):
    _key = "/agy-profile/key"
    requires_api_key = True
    model_selection = False

    def __init__(self, **fields):
        super().__init__(**fields)
        if self.version != "1.6.7":
            raise ValueError("This plugin supports Antigravity CLI 1.6.7 only. "
                             "Use agy without a version to install the supported release.")

    def login_hint(self, creds_home):
        return ("To use Gemini API billing and make Antigravity your default agent, run "
                "openrua config set --user --agent agy --auth api --api-key-file /absolute/path/to/key")

    def inspect_login(self, source):
        return ProfileLogin(False, "This preview requires an explicit Gemini API key file.")

    def prepare_profile(self, source, dest, **kwargs):
        raise NotSignedIn("Antigravity requires an explicit Gemini API key file.", hint=self.login_hint(source))

    def read_api_key(self, path):
        key = super().read_api_key(path)
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", key):
            raise ValueError("Use the raw Gemini API key without a variable name or quotes.")
        return key

    def prepare_api_profile(self, key_file: Path, dest: Path, **kwargs):
        key = self.read_api_key(key_file)
        directory, _ = _copy_profile(key_file, dest, None, False, "")
        fd = os.open(directory / "key", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w") as stream:
            stream.write(key)
        return PreparedProfile(directory, (f"{directory}/key:{self._key}:ro",), lambda: [key])

    def credentials_check(self):
        return "credentials_readable", f"test -s {self._key} && test -r {self._key}"

    def interactive_argv(self, sandbox, model, proxy, options=None, prompt=None, limits=None, **kwargs):
        if any((limits or {}).get(key) is False for key in ("web_search", "account_connectors")):
            raise ValueError("Antigravity cannot disable web search or account connectors through OpenRUA.")
        if options:
            raise ValueError("Choose Antigravity settings in the native terminal.")
        env = ["-e", f"HTTPS_PROXY={proxy}", "-e", f"HTTP_PROXY={proxy}"] if proxy else []
        # Read the key inside the container. Keep user arguments out of shell source.
        command = 'GEMINI_API_KEY=$(cat "$1") && test -n "$GEMINI_API_KEY" && export GEMINI_API_KEY && shift && exec "$@"'
        argv = [*self.exec_argv(sandbox, env, interactive=True), "sh", "-c", command, "agy",
                self._key,
                self.binary, "--no-server", "--settings", '{"modelProvider":"gemini"}']
        if model and model != self.default_model:
            argv.append("--model=" + model)
        if prompt:
            argv.append("--prompt-interactive=" + prompt)
        return argv


HOOKS = Antigravity
