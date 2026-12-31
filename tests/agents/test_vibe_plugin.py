"""Vibe starts in its own terminal with an explicitly selected API profile."""
from unittest.mock import Mock

import pytest

from openrua import agents
from openrua.agents.base import NotSignedIn
from openrua.cli import build_parser
from openrua.cli.commands import agent
from openrua.errors import UsageError
from openrua.runner.handoff import selection


def test_vibe_has_a_native_terminal_and_keeps_its_own_defaults():
    adapter = agents.get("vibe")
    assert not {"launch_argv", "conversation"} & adapter.capabilities
    assert adapter.history_mount is None
    argv = adapter.interactive_argv("box", adapter.default_model, "http://proxy:8888")
    assert argv[-2:] == ["box", "vibe"]
    assert "VIBE_HOME=/vibe-home" in argv and "HTTPS_PROXY=http://proxy:8888" in argv
    assert "--auto-approve" not in argv
    assert adapter.interactive_argv("box", "chosen", "", prompt="--auto-approve")[-4:] == [
        "--model", "chosen", "--", "--auto-approve"]
    assert adapter.resume_argv("box", "chosen", "")[-3:] == ["box", "vibe", "--resume"]
    for flag in ("account_connectors", "web_search"):
        with pytest.raises(ValueError, match="cannot disable"):
            adapter.resume_argv("box", "model", "", limits={flag: False})


def test_vibe_cannot_silently_pick_up_a_native_login(tmp_path, monkeypatch):
    monkeypatch.setenv("MISTRAL_API_KEY", "unrequested")
    monkeypatch.setenv("VIBE_HOME", str(tmp_path))
    (tmp_path / ".env").write_text("MISTRAL_API_KEY=unrequested")
    adapter = agents.get("vibe")
    assert not adapter.inspect_login(tmp_path).available
    with pytest.raises(NotSignedIn, match="explicit"):
        adapter.prepare_profile(tmp_path, tmp_path / "profile")
    with pytest.raises(ValueError, match="--auth api"):
        selection(tmp_path, "vibe", None)
    monkeypatch.setattr(agent.docker_setup, "ensure", lambda: pytest.fail("no Docker setup"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "vibe", "--robot", "panda",
                                      "--sim", "robosuite", "--bench", ""])
    with pytest.raises(UsageError, match="--auth api"):
        agent._prepare(args, tmp_path / "project", "desk", "vibe", None, app=Mock())


def test_vibe_key_is_private_and_never_interpreted_as_configuration(tmp_path):
    adapter = agents.get("vibe")
    key = tmp_path / "secret"
    key.write_text("synthetic-mistral-key\n")
    profile = adapter.prepare_api_profile(key, tmp_path / "profile")
    local = profile.directory / ".env"
    assert local.read_text() == "MISTRAL_API_KEY=synthetic-mistral-key\n"
    assert local.stat().st_mode & 0o777 == 0o600
    assert profile.read_secrets() == ["synthetic-mistral-key"]
    assert profile.mounts == (f"{profile.directory}:/vibe-home",)
    assert "synthetic-mistral-key" not in repr(profile)
    for bad in ("MISTRAL_API_KEY=another", "key\nB=other", "key#comment"):
        key.write_text(bad)
        with pytest.raises(ValueError) as exc:
            adapter.prepare_api_profile(key, profile.directory)
        with pytest.raises(ValueError) as early:
            agents.api_key_file(adapter, {"mode": "api", "key_file": str(key)})
        assert str(early.value) == str(exc.value)
        assert bad not in str(exc.value)
        assert local.read_text() == "MISTRAL_API_KEY=synthetic-mistral-key\n"
