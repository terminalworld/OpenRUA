"""Browsing saved conversations never contacts a live owner."""

import pytest

from openrua.cli import build_parser
from openrua.cli.commands import history as command
from openrua.errors import UsageError
from openrua.runner import history, live_state
from openrua.sessions.core import Session, initial_state
from openrua.sessions.store import SQLiteStore


def record(home, name, project, closed):
    live_state.save(name, home, project=str(project), workspace=str(project),
                    status="stopped" if closed else "running")
    directory = live_state.path(name, home).parent
    (directory / "endpoint.json").touch()
    store = SQLiteStore(directory / "conversation.sqlite", initial_state())
    session = Session(store)
    session.enqueue("cli", "1", "Read the camera")
    if closed:
        session.close()
    store.close()


def test_view_stays_readonly_even_when_switching_to_a_live_chat(tmp_path, monkeypatch):
    root = tmp_path / "project"
    record(tmp_path, "first", root, True)
    record(tmp_path, "second", root, False)
    record(tmp_path, "another", tmp_path / "elsewhere", True)
    monkeypatch.setattr(history.Client, "from_file", lambda *a: pytest.fail("contacted service"))
    monkeypatch.setattr(history, "open_session", lambda *a: pytest.fail("started a session"))
    monkeypatch.setattr(history.ArchiveClient, "with_workspace", lambda self, show: show({}))
    actions = iter([dict(action="select", id="first"), dict(action="history"),
                    dict(action="select", id="second"), dict(action="quit")])
    opened = []

    def screen(spec):
        if spec["mode"] == "history":
            assert spec["offline"] and {r["id"] for r in spec["rows"]} == {"first", "second"}
        else:
            assert spec["mode"] == "chat" and spec["connection"]["read_only"] and not spec["can_setup"]
            opened.append(spec["name"])
        return next(actions)

    assert command.browse(tmp_path, root, None, False, screen) == 0
    assert opened == ["first", "second"] and not root.exists()


def test_broken_project_record_does_not_hide_a_readable_journal(tmp_path, monkeypatch):
    record(tmp_path, "old", tmp_path, True)
    live_state.path("old", tmp_path).write_text("invalid: [")
    assert history.entries(tmp_path, tmp_path, offline=True) == []
    assert history.entries(tmp_path, offline=True)[0]["id"] == "old"
    with pytest.raises(UsageError, match="current project"):
        command.browse(tmp_path, tmp_path, "old", False, None)
    client, name = history.archive(tmp_path, "old")
    assert client.read_only and client.snapshot()["state"]["messages"][0]["text"] == "Read the camera"
    assert not client.artifacts.root


def test_offline_history_in_a_pipe_does_not_suggest_starting_a_session(tmp_path, monkeypatch):
    from openrua.errors import UnavailableError

    monkeypatch.setattr(command.launcher.sys.stdout, "isatty", lambda: False)
    monkeypatch.setattr(command.launcher, "runtime", lambda: None)
    monkeypatch.setattr(command.launcher, "entrypoint", lambda: None)
    args = build_parser().parse_args(["--home", str(tmp_path), "history"])
    with pytest.raises(UnavailableError, match="openrua history in an interactive terminal") as error:
        command.run(args)
    assert "--gui" not in str(error.value) and "read-only" in str(error.value)


def test_history_cannot_launch_another_mode(tmp_path):
    args = build_parser().parse_args(["--home", str(tmp_path), "--setup", "history"])
    with pytest.raises(UsageError, match="startup"):
        command.run(args)


def test_reading_closed_journal_leaves_the_directory_unchanged(tmp_path):
    record(tmp_path, "saved", tmp_path, True)
    directory = live_state.path("saved", tmp_path).parent

    def files():
        return {p.name: (p.stat().st_mtime_ns, p.read_bytes()) for p in directory.iterdir()}

    before = files()
    assert history.entries(tmp_path, offline=True)[0]["title"] == "Read the camera"
    client, _ = history.archive(tmp_path, "saved")
    assert client.events()
    assert files() == before


def test_active_journal_includes_committed_messages(tmp_path):
    path = live_state.path("active", tmp_path).parent / "conversation.sqlite"
    store = SQLiteStore(path, initial_state())
    try:
        session = Session(store)
        session.enqueue("cli", "1", "Still working")
        assert history.entries(tmp_path, offline=True)[0]["title"] == "Still working"
    finally:
        store.close()


@pytest.mark.parametrize("invalid", [".", "/tmp/\0", 123])
def test_invalid_paths_never_become_the_viewers_working_directory(tmp_path, monkeypatch, invalid):
    monkeypatch.chdir(tmp_path)
    record(tmp_path, "old", tmp_path, True)
    live_state.save("old", tmp_path, project=invalid, workspace=invalid)
    assert history.entries(tmp_path, tmp_path, offline=True) == []
    assert history.entries(tmp_path, offline=True)[0]["id"] == "old"
    assert history.archive(tmp_path, "old")[0].artifacts.root is None


def test_archive_does_not_follow_events_after_the_snapshot():
    from types import SimpleNamespace
    from openrua.terminal import launcher

    client = SimpleNamespace(read_only=True, reason="Saved", snapshot=lambda: {"cursor": 1},
                             events=lambda cursor: [{"seq": 1}, {"seq": 2}])
    assert launcher.connection(client)["events"] == [{"seq": 1}]
