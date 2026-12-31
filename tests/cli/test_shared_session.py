"""Existing commands cannot bypass or delete a managed conversation."""

import json

import pytest

from openrua.cli import build_parser
from openrua.cli.commands import agent, clean, down
from openrua.errors import UnavailableError


def endpoint(tmp_path):
    directory = tmp_path / "sandboxes/managed"
    directory.mkdir(parents=True)
    path = directory / "endpoint.json"
    path.write_text(json.dumps({"url": "http://127.0.0.1:1234", "token": "private"}))
    return path


def test_native_terminal_cannot_bypass_shared_queue(tmp_path, monkeypatch):
    endpoint(tmp_path)
    monkeypatch.setattr(agent.os, "execvp", lambda *a: pytest.fail("must not start second agent"))
    args = build_parser().parse_args(["--home", str(tmp_path), "agent", "--name", "managed"])
    with pytest.raises(UnavailableError, match="bypass"):
        agent.run(args)


def test_clean_keeps_shared_service_materials_even_without_containers(tmp_path, monkeypatch):
    path = endpoint(tmp_path)
    monkeypatch.setattr(clean, "running", lambda *a: False)
    args = build_parser().parse_args(["--home", str(tmp_path), "clean", "--name", "managed", "--all"])
    with pytest.raises(UnavailableError, match="files kept"):
        clean.run(args)
    assert path.exists()


def test_down_uses_shared_owner_instead_of_independent_shutdown(tmp_path, monkeypatch):
    endpoint(tmp_path)
    calls = []
    monkeypatch.setattr(down.Client, "end", lambda self: calls.append("end"))
    monkeypatch.setattr(down, "sandbox_down", lambda *a: pytest.fail("must not bypass owner"))
    args = build_parser().parse_args(["--home", str(tmp_path), "down", "--name", "managed"])
    assert down.run(args) == 0
    assert calls == ["end"]


def test_closed_session_records_remain_readable_without_service(tmp_path, capsys):
    from openrua.sessions.core import Session, initial_state
    from openrua.sessions.store import SQLiteStore
    from openrua.cli.commands import session
    path = tmp_path / "sandboxes/saved/conversation.sqlite"
    store = SQLiteStore(path, initial_state())
    core = Session(store)
    core.enqueue("cli", "1", "inspect")
    core.close()
    store.close()
    args = build_parser().parse_args(["--home", str(tmp_path), "session", "--name", "saved", "status"])
    assert session.run(args) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["state"]["closed"]
    assert result["state"]["messages"][0]["text"] == "inspect"


def test_serve_session_commands_and_down_share_one_resource_owner(tmp_path, monkeypatch, capsys):
    import asyncio
    from types import SimpleNamespace
    from openrua.cli.commands import session, serve
    from openrua.runner.managed import ManagedSession
    from openrua.sessions.store import SQLiteStore
    from tests.sessions.test_execution import setup, until

    async def run():
        directory = tmp_path / "sandboxes/shared"
        store, core, native, execution = await setup(directory)
        stopped = []
        owned = ManagedSession(SimpleNamespace(power_off=lambda: stopped.append(True)), execution, store, name="shared", home=tmp_path)
        async def start(request):
            assert request.name == "shared"
            return owned
        monkeypatch.setattr(serve.managed, "start", start)
        args = build_parser().parse_args(["--home", str(tmp_path), "serve", "--name", "shared"])
        serving = asyncio.create_task(serve.serve(args))
        try:
            await until(lambda: (directory / "endpoint.json").exists())
            send_args = build_parser().parse_args(["--home", str(tmp_path), "session", "--name", "shared", "send", "inspect"])
            assert await asyncio.to_thread(session.run, send_args) == 0
            await until(lambda: bool(store.snapshot()["state"]["active"]))
            turn_id = store.snapshot()["state"]["active"]
            await native.frames.put({"kind": "text_delta", "turn_id": turn_id, "data": {"text": "inspection complete", "item_id": "reply"}})
            await native.frames.put({"kind": "turn_finished", "turn_id": turn_id, "data": {"status": "completed"}})
            await until(lambda: store.snapshot()["state"]["messages"][0]["status"] == "completed")
            events_args = build_parser().parse_args(["--home", str(tmp_path), "session", "--name", "shared", "events"])
            assert await asyncio.to_thread(session.run, events_args) == 0
            assert stopped == [] and not serving.done()
            end_args = build_parser().parse_args(["--home", str(tmp_path), "down", "--name", "shared"])
            assert await asyncio.to_thread(down.run, end_args) == 0
            await asyncio.wait_for(serving, 3)
            assert stopped == [True]
            assert not (directory / "endpoint.json").exists()
            retained = SQLiteStore.open_readonly(directory / "session.sqlite")
            try:
                assert retained.snapshot()["state"]["closed"]
            finally:
                retained.close()
        finally:
            if not serving.done():
                serving.cancel()
                await asyncio.gather(serving, return_exceptions=True)
    asyncio.run(run())
    assert "inspection complete" in capsys.readouterr().out


def test_aborted_service_with_failed_shutdown_keeps_deletion_guard(tmp_path, monkeypatch):
    import asyncio
    from types import SimpleNamespace
    from openrua.cli.commands import serve
    from openrua.runner.managed import ManagedSession
    from openrua.sessions.store import SQLiteStore
    from tests.sessions.test_execution import setup, until

    async def run():
        directory = tmp_path / "sandboxes/shared"
        store, core, native, execution = await setup(directory)
        workspace = directory / "workspace"
        workspace.mkdir()
        (workspace / "control.py").write_text("# retained user program\n")

        def fail_shutdown():
            raise RuntimeError("driver shutdown unconfirmed")

        owned = ManagedSession(SimpleNamespace(power_off=fail_shutdown), execution, store, name="shared", home=tmp_path)

        async def start(request):
            return owned

        monkeypatch.setattr(serve.managed, "start", start)
        monkeypatch.setattr(clean, "running", lambda _: False)
        args = build_parser().parse_args(["--home", str(tmp_path), "serve", "--name", "shared"])
        serving = asyncio.create_task(serve.serve(args))
        try:
            await until(lambda: (directory / "endpoint.json").exists())
            await execution.command("enqueue", client_id="cli", request_id="1", text="inspect")
            await execution.command("enqueue", client_id="web", request_id="1", text="grasp")
            serving.cancel()
            with pytest.raises(UnavailableError, match="driver shutdown unconfirmed"):
                await serving

            assert (directory / "endpoint.json").exists()
            retained = SQLiteStore.open_readonly(directory / "session.sqlite")
            try:
                snapshot = retained.snapshot()["state"]
                assert not snapshot["closed"] and snapshot["paused"]
                assert [m["status"] for m in snapshot["messages"]] == ["unknown", "queued"]
            finally:
                retained.close()
            clean_args = build_parser().parse_args([
                "--home", str(tmp_path), "clean", "--name", "shared", "--all"])
            with pytest.raises(UnavailableError, match="files kept"):
                clean.run(clean_args)
            assert (workspace / "control.py").read_text() == "# retained user program\n"
        finally:
            if not serving.done():
                serving.cancel()
            await asyncio.gather(serving, return_exceptions=True)
            await execution.close()
    asyncio.run(run())


@pytest.mark.parametrize('outcome', ['repair', 'begin_failure', 'shutdown_failure'])
def test_connect_service_publishes_initial_check_and_preserves_shutdown_guard(tmp_path, monkeypatch, outcome):
    import asyncio
    from types import SimpleNamespace
    from openrua.cli import skill_scheduler
    from openrua.cli.commands import serve
    from openrua.runner import connect
    from openrua.runner.managed import ManagedSession
    from openrua.sessions.client import Client
    from openrua.sessions.store import SQLiteStore
    from tests.sessions.test_execution import setup, until

    async def run():
        directory = tmp_path / 'sandboxes/connecting'
        store, core, native, execution = await setup(directory)
        (directory / 'connect').mkdir()
        project = tmp_path / 'project'
        project.mkdir()
        connect.state.save('connecting', tmp_path, agent_spec='fixture')
        public_endpoint = directory / 'endpoint.json'
        stopped, order = [], []

        def power_off():
            stopped.append(True)
            if outcome == 'shutdown_failure':
                raise RuntimeError('driver shutdown unconfirmed')

        owned = ManagedSession(SimpleNamespace(power_off=power_off), execution, store,
                               name='connecting', home=tmp_path)

        async def start(request, **kwargs):
            return owned

        write = serve.write_endpoint

        def publish(*args):
            assert store.snapshot()['state']['checks']['host']['status'] == 'running'
            order.append('publish')
            write(*args)

        def report():
            assert public_endpoint.exists()
            assert (directory / 'connect/endpoint.json').exists()
            order.append('report')
            if outcome != 'repair':
                raise RuntimeError('host inspection failed')
            return False, 'A host setting needs repair.'

        monkeypatch.setattr(skill_scheduler, 'autostart', lambda home: None)
        monkeypatch.setattr(serve.managed, 'start', start)
        monkeypatch.setattr(serve, 'write_endpoint', publish)
        monkeypatch.setattr(connect, 'host_report', report)
        args = build_parser().parse_args([
            '--home', str(tmp_path), 'serve', '--name', 'connecting',
            '--connect', str(project), '--workspace', str(project)])
        serving = asyncio.create_task(serve.serve(args))
        try:
            if outcome == 'repair':
                await until(lambda: public_endpoint.exists())
                assert store.snapshot()['state']['checks']['host']['status'] == 'failed'
                endpoint_data = json.loads(public_endpoint.read_text())
                client = Client(endpoint_data['url'], endpoint_data['token'])
                await asyncio.to_thread(client.end)
                await asyncio.wait_for(serving, 3)
            else:
                expected = 'driver shutdown unconfirmed' if outcome == 'shutdown_failure' else 'host inspection failed'
                with pytest.raises((RuntimeError, UnavailableError), match=expected):
                    await serving
            assert order == ['publish', 'report']
            assert stopped == [True]
            assert public_endpoint.exists() == (outcome == 'shutdown_failure')
            if outcome == 'shutdown_failure':
                selected = build_parser().parse_args([
                    '--home', str(tmp_path), 'clean', '--name', 'connecting', '--all'])
                with pytest.raises(UnavailableError, match='files kept'):
                    clean.run(selected)
            retained = SQLiteStore.open_readonly(directory / 'session.sqlite')
            try:
                assert retained.snapshot()['state']['closed'] == (outcome != 'shutdown_failure')
            finally:
                retained.close()
        finally:
            if not serving.done():
                serving.cancel()
            await asyncio.gather(serving, return_exceptions=True)
            await execution.close()
    asyncio.run(run())


@pytest.mark.parametrize("no_open", [True, False])
def test_web_opens_only_local_url_and_explicitly_shows_token(tmp_path, monkeypatch, capsys, no_open):
    from openrua.cli.commands import session
    endpoint(tmp_path)
    opened = []
    monkeypatch.setattr(session.Client, "snapshot", lambda self: {})
    monkeypatch.setattr(session.webbrowser, "open", opened.append)
    argv = ["--home", str(tmp_path), "session", "--name", "managed", "web"]
    if no_open:
        argv.append("--no-open")
    assert session.run(build_parser().parse_args(argv)) == 0
    assert opened == ([] if no_open else ["http://127.0.0.1:1234"])
    output = capsys.readouterr().out
    assert "private" in output and "http://127.0.0.1:1234" in output


@pytest.mark.parametrize('operation', ['status', 'events'])
def test_inspection_falls_back_to_retained_records_when_owner_is_unavailable(tmp_path, monkeypatch, capsys, operation):
    from openrua.sessions.core import Session, initial_state
    from openrua.sessions.store import SQLiteStore
    from openrua.cli.commands import session
    path = endpoint(tmp_path)
    store = SQLiteStore(path.parent / 'conversation.sqlite', initial_state())
    core = Session(store)
    core.enqueue('cli', '1', 'inspect')
    before = store.snapshot()
    events = store.events()
    store.close()
    original = path.read_bytes()
    def unavailable(*args, **kwargs):
        raise RuntimeError('service unreachable')
    monkeypatch.setattr(session.Client, 'snapshot', unavailable)
    monkeypatch.setattr(session.Client, 'events', unavailable)
    monkeypatch.setattr(session.Client, 'command', lambda *a, **kw: pytest.fail('must not execute'))
    selected = build_parser().parse_args(['--home', str(tmp_path), 'session', '--name', 'managed', operation])
    assert session.run(selected) == 0
    captured = capsys.readouterr()
    assert json.loads(captured.out) == (before if operation == 'status' else events)
    assert 'saved session information' in captured.err and 'out of date' in captured.err
    assert path.read_bytes() == original
    store = SQLiteStore.open_readonly(path.parent / 'conversation.sqlite')
    try:
        assert store.snapshot() == before
        assert store.events() == events
    finally:
        store.close()


def test_failed_owner_mutation_never_falls_back_to_local_state(tmp_path, monkeypatch):
    from openrua.cli.commands import session
    from openrua.sessions.core import initial_state
    from openrua.sessions.store import SQLiteStore
    path = endpoint(tmp_path)
    store = SQLiteStore(path.parent / 'conversation.sqlite', initial_state())
    before = store.snapshot()
    store.close()
    def unavailable(*args, **kwargs):
        raise RuntimeError('service unreachable')
    monkeypatch.setattr(session.Client, 'end', unavailable)
    selected = build_parser().parse_args(['--home', str(tmp_path), 'session', '--name', 'managed', 'end'])
    with pytest.raises(UnavailableError, match='unreachable'):
        session.run(selected)
    store = SQLiteStore.open_readonly(path.parent / 'conversation.sqlite')
    try:
        assert store.snapshot() == before
    finally:
        store.close()
    assert path.exists()


@pytest.mark.parametrize('corrupt', ['', 'invalid json', '[]'])
def test_offline_inspection_uses_real_transport_and_preserves_event_cursor(tmp_path, capsys, corrupt):
    import socket
    from openrua.cli.commands import session
    from openrua.sessions.core import Session, initial_state
    from openrua.sessions.store import SQLiteStore
    path = endpoint(tmp_path)
    store = SQLiteStore(path.parent / 'conversation.sqlite', initial_state())
    core = Session(store)
    core.enqueue('cli', '1', 'inspect')
    core.enqueue('cli', '2', 'move')
    expected = store.events(1, 1)
    store.close()
    # Reserve a non-listening port so a different process cannot acquire it.
    with socket.socket() as reserved:
        reserved.bind(('127.0.0.1', 0))
        port = reserved.getsockname()[1]
        path.write_text(corrupt or json.dumps({
            'url': f'http://127.0.0.1:{port}', 'token': 'synthetic'}))
        args = build_parser().parse_args(['--home', str(tmp_path), 'session', '--name',
                                         'managed', 'events', '--after', '1', '--limit', '1'])
        assert session.run(args) == 0
    captured = capsys.readouterr()
    assert json.loads(captured.out) == expected
    assert expected and 'out of date' in captured.err


def test_missing_retained_records_fail_without_creating_a_database(tmp_path):
    from openrua.cli.commands import session
    args = build_parser().parse_args(['--home', str(tmp_path), 'session', '--name', 'missing', 'status'])
    with pytest.raises(UnavailableError, match='cannot read retained records'):
        session.run(args)
    assert not (tmp_path / 'sandboxes/missing').exists()


@pytest.mark.parametrize("options", [[], ["--resume-conversation"], ["--connect", "."]])
def test_shared_owner_checks_native_startup_and_project_before_resources(tmp_path, monkeypatch, options):
    import asyncio
    from openrua.cli.commands import serve
    from openrua.runner import live_state
    from openrua.runner.control import project_start

    project = tmp_path / "work"
    project.mkdir()
    args = build_parser().parse_args(["--home", str(tmp_path), "serve", "--name", "chat",
                                      "--workspace", str(project), *options])
    class Started(Exception):
        pass

    async def reached_owner(*args, **kwargs):
        raise Started

    monkeypatch.setattr(serve.managed, "start", reached_owner)
    with project_start(tmp_path, project), pytest.raises(UnavailableError, match="Another terminal"):
        asyncio.run(serve.serve(args))
    live_state.save("desk", tmp_path, project=str(project), interactive=False)
    with pytest.raises(UnavailableError, match="Native session desk"):
        asyncio.run(serve.serve(args))
    with project_start(tmp_path, project), pytest.raises(UnavailableError, match="Native session desk"):
        asyncio.run(serve.serve(args))
    live_state.stopped("desk", tmp_path)
    broken = tmp_path / "sandboxes/broken"
    broken.mkdir()
    (broken / "control.json").touch()
    live_state.save("other", tmp_path, project=str(tmp_path / "elsewhere"), interactive=False)
    with pytest.raises(Started):
        asyncio.run(serve.serve(args))
