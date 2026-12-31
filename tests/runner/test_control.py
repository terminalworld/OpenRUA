"""Native resource control reuses HTTP without creating an agent conversation."""

import asyncio

import pytest

from openrua.runner.control import serve_control
from openrua.sessions.client import Client


def test_resource_control_retries_shutdown_without_exposing_a_message_queue(tmp_path):
    async def run():
        failed, calls = [True], []
        def stop():
            calls.append("stop")
            if failed[0]:
                raise RuntimeError("driver still running")
        async with serve_control(stop, tmp_path) as (control, server):
            endpoint = tmp_path / "control.json"
            client = Client.from_file(endpoint)
            with pytest.raises(RuntimeError, match="resources only"):
                await asyncio.to_thread(client.command, "enqueue", client_id="a", request_id="b", text="move")
            with pytest.raises(RuntimeError, match="driver still running"):
                await asyncio.to_thread(client.end)
            assert not control.closed and not server.ended.is_set()
            assert endpoint.exists()
            failed[0] = False
            await asyncio.to_thread(client.end)
            await asyncio.wait_for(server.ended.wait(), 2)
            assert (await asyncio.to_thread(client.snapshot))["state"]["closed"]
        assert calls == ["stop", "stop"]
        assert not endpoint.exists()
    asyncio.run(run())


def test_status_reports_an_exited_launcher_but_down_still_works(tmp_path):
    from openrua.runner import service

    async def run():
        async with serve_control(lambda: None, tmp_path, stopped=lambda: 'driver exited') as (control, _):
            path = tmp_path / 'control.json'
            with pytest.raises(RuntimeError, match='driver exited'):
                await asyncio.to_thread(service.connect, path)
            await asyncio.to_thread(Client.from_file(path).end)
            assert control.closed
    asyncio.run(run())


def test_shutdown_in_progress_prevents_attachment():
    import threading

    from openrua.runner.control import ResourceControl

    started, finish = threading.Event(), threading.Event()

    def stop():
        started.set()
        assert finish.wait(5)

    async def run():
        control = ResourceControl(stop)
        task = asyncio.create_task(control.end())
        try:
            assert await asyncio.to_thread(started.wait, 3)
            assert "shutdown" in control.snapshot()["state"]["failure"]
        finally:
            finish.set()
            await task
        assert control.closed

    asyncio.run(run())
