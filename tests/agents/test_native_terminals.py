"""Native terminals that do their own sign-in inside the current sandbox."""

import pytest

from openrua import agents
from openrua.errors import UsageError
from openrua.runner import handoff, live


@pytest.mark.parametrize("name, flag", [
    ("copilot", "--interactive"), ("deepseek", None),
    ("grok", None), ("mcode", None), ("opencode", "--prompt"), ("pi", None), ("qwen", "--prompt-interactive"),
])
def test_native_terminal(name, flag, tmp_path, capsys):
    agent, settings, key, source = handoff.selection(tmp_path, name, None)
    assert key is None and not source
    assert live.profile_mounts(tmp_path, agent, settings, tmp_path / "profile", key, {}) == ()
    assert str(tmp_path) not in capsys.readouterr().out
    assert not list(tmp_path.iterdir())
    base = agent.interactive_argv("box", settings["model"], "")
    command = ["dsh", "--profile", "pi-tui"] if name == "deepseek" else [name]
    env = ["-e", "ROS_HOME=/tmp/ros", "-e", "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"] if name == "deepseek" else []
    assert base == ["docker", "exec", "-it", "-u", "robot", "-w", "/workspace",
                    "-e", "HOME=/home/robot", *env, "box", *command]
    prompt = "--help $(echo test)\nread the project"
    tail = [flag + "=" + prompt] if flag else ["--", prompt]
    model = ["--model", "custom"] if name == "pi" else ["--model=custom"]
    if name == "deepseek":
        with pytest.raises(ValueError, match="DeepSeek Harness"):
            agent.interactive_argv("box", "custom", "")
        with pytest.raises(ValueError, match="DeepSeek Harness"):
            agent.interactive_argv("box", "", "", prompt="daemon stop")
    elif name == "mcode":
        assert agent.interactive_argv("box", "custom", "") == base + model
        with pytest.raises(ValueError, match="type your message"):
            agent.interactive_argv("box", "", "", prompt="update")
    else:
        assert agent.interactive_argv("box", "custom", "", prompt=prompt) == base + model + tail
    assert not agent.history_mount
    assert agent.resume_argv("box", "", "") is None
    with pytest.raises(UsageError):
        agents.require_batch(agent)
    with pytest.raises(UsageError):
        agents.require_chat(agent)
    with pytest.raises(ValueError, match="credentials_dir"):
        agents.api_key_file(agent, {}, credentials_dir="host")
    with pytest.raises(ValueError):
        agents.api_key_file(agent, {"mode": "api", "key_file": "key"})
    with pytest.raises(ValueError):
        agent.interactive_argv("box", "", "http://proxy")
    with pytest.raises(ValueError):
        agent.interactive_argv("box", "", "", options={"permissions": "auto"})


@pytest.mark.parametrize("limits", [
    {"internet": "model-only"}, {"account_connectors": False}, {"web_search": False},
])
def test_unsupported_limits_fail_before_network_or_robot_setup(tmp_path, monkeypatch, limits):
    monkeypatch.setattr(live, "not_ready", lambda *a: pytest.fail("ran robot startup checks"))
    monkeypatch.setattr(live, "ensure_networks", lambda *a: pytest.fail("started networking"))
    request = live.RobotRequest(home=tmp_path, agent="qwen", robot="panda", simulator="robosuite", limits=limits)
    with pytest.raises(UsageError, match="cannot"):
        live.open_robot(request)
    assert not list(tmp_path.iterdir())


def test_pi_keeps_opening_messages_separate_from_files_and_flags():
    pi = agents.get("pi")
    with pytest.raises(ValueError, match="file reference"):
        pi.interactive_argv("box", "", "", prompt="@file")
    with pytest.raises(ValueError, match="model name"):
        pi.interactive_argv("box", "--print", "")
