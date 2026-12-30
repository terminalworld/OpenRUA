"""Starting the planner must work in an ordinary project directory."""

from types import SimpleNamespace

import pytest

from openrua.robot.sim.bridge import main


def test_moveit_writes_to_the_exact_project_path_and_services_sensors(tmp_path, monkeypatch):
    log = tmp_path / 'my robot project' / 'moveit.log'
    log.parent.mkdir()
    log.write_text('initialization complete\n')
    proc = SimpleNamespace(poll=lambda: None)

    def start(argv, stdout, stderr):
        assert argv[:2] == ['ros2', 'launch']
        assert argv[2].endswith('/moveit.launch.py')
        assert stdout.name == str(log) and stderr == main.subprocess.STDOUT
        stdout.write('initialization ')
        return proc

    def serve(timeout):
        with log.open('a') as stream:
            stream.write('complete\n')

    monkeypatch.setattr(main.subprocess, 'Popen', start)
    assert main.start_moveit(SimpleNamespace(run_pending=serve), log) is proc
    assert log.read_text() == 'initialization complete\n'


def test_moveit_reports_an_early_exit_without_waiting_for_the_deadline(tmp_path, monkeypatch):
    proc = SimpleNamespace(poll=lambda: 3)
    monkeypatch.setattr(main.subprocess, 'Popen', lambda *a, **kw: proc)
    with pytest.raises(RuntimeError, match=r'status 3.*moveit.log'):
        main.start_moveit(None, tmp_path / 'moveit.log')


def test_shutdown_after_failed_launch_skips_the_dead_pipe(monkeypatch):
    from openrua.robot.sim import client

    stopped = []
    proc = SimpleNamespace(poll=lambda: 3, wait=lambda timeout: 3)
    bridge = client.BridgeClient(proc, 'sim', 'owned-id')
    monkeypatch.setattr(client, 'down', stopped.append)
    monkeypatch.setattr(bridge, 'rpc', lambda *a, **kw: pytest.fail('bridge has exited'))
    bridge.shutdown()
    assert stopped == ['owned-id']
