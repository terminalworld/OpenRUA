"""Antigravity accepts explicit Gemini API access and keeps its native controls."""
import os
import subprocess

import pytest

from openrua import agents
from openrua.agents.base import NotSignedIn


def test_agy_rejects_an_unknown_archive_before_building(tmp_path, capsys):
    from openrua.cli import main

    assert main(["--home", str(tmp_path), "build", "agent", "--agent", "agy@1.6.8"]) != 0
    assert "Antigravity CLI 1.6.7 only" in capsys.readouterr().err


def test_agy_requires_explicit_gemini_access(tmp_path, monkeypatch):
    adapter = agents.get("agy")
    assert not {"launch_argv", "conversation", "resume_argv"} & adapter.capabilities
    monkeypatch.setenv("GEMINI_API_KEY", "unrequested")
    with pytest.raises(ValueError, match="--auth api"):
        agents.api_key_file(adapter, None)
    with pytest.raises(NotSignedIn):
        adapter.prepare_profile(tmp_path, tmp_path / "session")
    source = tmp_path / "key"
    source.write_text("synthetic-key_2\n")
    profile = adapter.prepare_api_profile(source, tmp_path / "session")
    key = profile.directory / "key"
    assert profile.mounts == (f"{key}:/agy-profile/key:ro",)
    assert key.read_text() == "synthetic-key_2"
    assert key.stat().st_mode & 0o777 == 0o600
    assert profile.read_secrets() == ["synthetic-key_2"]
    source.write_text("GEMINI_API_KEY=bad")
    with pytest.raises(ValueError, match="raw Gemini"):
        adapter.prepare_api_profile(source, profile.directory)
    assert key.read_text() == "synthetic-key_2"


def test_agy_launch_keeps_key_and_arguments_separate(tmp_path):
    adapter = agents.get("agy")
    prompt = '--dangerously-skip-permissions $(exit 7) "hello"'
    argv = adapter.interactive_argv("box", "name", "http://proxy", prompt=prompt)
    assert "HTTPS_PROXY=http://proxy" in argv
    assert "--dangerously-skip-permissions" not in argv
    cmd = argv[argv.index("box") + 1:]
    cmd[cmd.index("/agy-profile/key")] = str(tmp_path / "key")
    probe = tmp_path / "agy"
    probe.write_text('#!/bin/sh\ntest "$GEMINI_API_KEY" = synthetic || exit 4\nprintf "%s\\n" "$@"\n')
    probe.chmod(0o700)
    env = dict(PATH=f"{tmp_path}:{os.defpath}")
    assert subprocess.run(cmd, env=env, capture_output=True).returncode != 0
    (tmp_path / "key").write_text("synthetic")
    assert subprocess.check_output(cmd, env=env, text=True).splitlines() == [
        "--no-server", "--settings", '{"modelProvider":"gemini"}', "--model=name",
        "--prompt-interactive=" + prompt]
    for option in ("web_search", "account_connectors"):
        with pytest.raises(ValueError, match="cannot disable"):
            adapter.interactive_argv("box", "", "", limits={option: False})
