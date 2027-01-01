"""Run setup, preparation and conversation through one real terminal host."""

import fcntl
import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import termios
import time

import pytest

pytestmark = pytest.mark.skipif(
    not (Path(__file__).resolve().parents[2] / 'ui/terminal/node_modules').exists(),
    reason='terminal integration job installs the pinned npm dependencies',
)


@pytest.mark.parametrize('columns,rows', [(100, 30), (40, 18)])
def test_session_setup_and_resume_choose_resource_retention(tmp_path, columns, rows):
    master, slave = pty.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', rows, columns, 0, 0))
    result = tmp_path / 'result.json'
    child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.session_setup', str(result)],
        cwd=Path(__file__).resolve().parents[2], stdin=slave, stdout=slave, stderr=slave,
        env={**os.environ, 'TERM': 'xterm-256color'})
    os.close(slave)
    output, frame = bytearray(), bytearray()

    def wait(text):
        deadline = time.monotonic() + 12
        while text.encode() not in frame:
            if select.select([master], [], [], .05)[0]:
                try: data = os.read(master, 65536)
                except OSError: break
                output.extend(data); frame.extend(data)
            assert child.poll() is None, output.decode(errors='replace')
            assert time.monotonic() < deadline, output.decode(errors='replace')
        assert text.encode() in frame, output.decode(errors='replace')

    def key(data):
        time.sleep(.2)
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        frame.clear(); os.write(master, data)

    try:
        wait('Welcome to OpenRUA')
        assert '╭'.encode() in frame and b'OpenRUA' in frame
        key(b'Original instruction\r'); wait('Working')
        assert b'Welcome to OpenRUA' not in frame
        key(b'/setup\r'); wait('Review your project')
        assert b'Keep this session running?' not in output
        key(b'\x04'); wait('Welcome back to OpenRUA')
        key(b'/resume\r'); wait('Original conversation'); key(b'\x1b')
        wait('Welcome back to OpenRUA')
        key(b'/quit\r'); wait('Keep this session running?'); key(b'\x1b')
        wait('Welcome back to OpenRUA')
        key(b'/quit\r'); wait('Keep this session running?')
        key(b'\x1b[B'); key(b'\x1b[B'); key(b'\r')
        wait('Welcome back to OpenRUA')
        key(b'/setup\r'); wait('Review your project'); key(b'1')
        wait('Keep this session running?'); key(b'\x1b[B'); key(b'\r')
        wait('Welcome to OpenRUA')
        key(b'New instruction\r'); wait('Working')
        assert b'Welcome to OpenRUA' not in frame
        key(b'/resume\r'); wait('Original conversation'); key(b'\r')
        wait('Keep this session running?'); key(b'\r')
        wait('Welcome back to OpenRUA'); key(b'/quit\r')
        wait('Keep this session running?'); key(b'\r')
        deadline = time.monotonic() + 10
        while child.poll() is None and time.monotonic() < deadline:
            if select.select([master], [], [], .05)[0]:
                try: output.extend(os.read(master, 65536))
                except OSError: break
        assert child.wait(timeout=2) == 0, output.decode(errors='replace')
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        assert json.loads(result.read_text()) == dict(calls=['original', 'original'], saves=1,
            messages=[['Original instruction'], ['New instruction']],
            closed=[True, True], interrupted=[False, False])
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
    finally:
        if child.poll() is None: child.kill()
        child.wait(); os.close(master)


@pytest.mark.parametrize('columns,rows', [(100, 30), (40, 18)])
def test_setup_retry_chat_and_leave_share_one_fullscreen(tmp_path, columns, rows):
    master, slave = pty.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', rows, columns, 0, 0))
    result = tmp_path / 'result.json'
    root = Path(__file__).resolve().parents[2]
    child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.application', str(result)],
                             cwd=root, stdin=slave, stdout=slave, stderr=slave,
                             env={**os.environ, 'TERM': 'xterm-256color'})
    os.close(slave)
    output, frame = bytearray(), bytearray()

    def wait(text):
        target = text.encode()
        deadline = time.monotonic() + 12
        while target not in frame:
            if select.select([master], [], [], .05)[0]:
                try:
                    data = os.read(master, 65536)
                except OSError:
                    break
                output.extend(data); frame.extend(data)
            assert child.poll() is None, output.decode(errors='replace')
            assert time.monotonic() < deadline, output.decode(errors='replace')
        assert target in frame, output.decode(errors='replace')

    def key(value):
        time.sleep(.2)
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        frame.clear()
        os.write(master, value)

    try:
        wait('Choose your environment'); key(b'2')
        wait('Choose a simulation'); key(b'2')
        wait('Choose an environment'); key(b'1')
        wait('Choose your coding agent'); key(b'1')
        wait('Agent settings'); key(b'3')
        wait('Select Model')
        assert b'Native demo-b' in frame
        key(b'1'); wait('Agent settings'); key(b'1')
        wait('Review your project'); key(b'1')
        wait('Fixture build failed'); key(b'1')
        wait('Ready')
        assert b'Welcome to OpenRUA' in frame
        key(b'\x1b')
        key(b'Inspect\r')
        wait('Working'); key(b'/model\r')
        wait('Select Model'); key(b'2')
        wait('Select Reasoning Level'); key(b'\x1b')
        wait('Select Model'); key(b'\r')
        wait('Select Reasoning Level'); key(b'\r')
        wait('Model changed to demo-b'); key(b'/files\r')
        wait('measurement.txt'); key(b'3')
        wait('Recorded measurement'); key(b'\x1b')
        wait('Workspace /'); key(b'\x1b[A'); key(b'\x1b[C')
        wait('Workspace /programs'); key(b'\x1b[B'); key(b'\x1b[B'); key(b'\x1b[C')
        wait('Workspace /programs/nested'); key(b'\x1b[D')
        wait('Workspace /programs'); key(b'\x1b[C')
        wait('Workspace /programs/nested'); key(b'\x1b')
        time.sleep(.1); key(b'\x04')
        wait('Press Ctrl+D again to leave.'); key(b'\x04')
        wait('Keep this session running?'); key(b'\r')
        deadline = time.monotonic() + 10
        while child.poll() is None and time.monotonic() < deadline:
            if select.select([master], [], [], .05)[0]:
                try: output.extend(os.read(master, 65536))
                except OSError: break
        assert child.wait(timeout=2) == 0, output.decode(errors='replace')
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        facts = json.loads(result.read_text())
        assert facts['builds'] == 2 and facts['saves'] == 2
        assert facts['settings']['model'] == 'demo-b'
        assert facts['settings']['effort'] == 'medium'
        assert facts['active_settings']['model'] == 'demo-a'
        assert facts['closed']
        assert not facts['interrupted']
        assert b'INSTALLATION_DETAIL_FOR_LOGS' not in output
        assert b'No active turn.' not in output
        assert b'applies from the next turn.' not in output
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
        assert output.rfind(b'Recorded measurement') < output.rfind(b'\x1b[?1049l')
    finally:
        if child.poll() is None: child.kill()
        child.wait()
        os.close(master)


@pytest.mark.parametrize('keyboard', ['legacy', 'kitty'])
def test_ctrl_c_exit_choice_survives_key_release_and_further_shortcuts(tmp_path, keyboard):
    master, slave = pty.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 24, 100, 0, 0))
    result = tmp_path / 'result.json'
    child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.session_setup', str(result)],
        cwd=Path(__file__).resolve().parents[2], stdin=slave, stdout=slave, stderr=slave,
        env={**os.environ, 'TERM': 'xterm-kitty' if keyboard == 'kitty' else 'xterm-256color'})
    os.close(slave)
    output, frame = bytearray(), bytearray()

    def read_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if select.select([master], [], [], .02)[0]:
                try: data = os.read(master, 65536)
                except OSError: break
                output.extend(data); frame.extend(data)

    def wait(text):
        deadline = time.monotonic() + 12
        while text.encode() not in frame:
            read_for(.02)
            assert child.poll() is None, output.decode(errors='replace')
            assert time.monotonic() < deadline, output.decode(errors='replace')

    def key(data):
        read_for(.05)
        frame.clear(); os.write(master, data)

    press = b'\x1b[99;5:1u' if keyboard == 'kitty' else b'\x03'
    try:
        wait('Welcome to OpenRUA')
        if keyboard == 'kitty':
            key(b'\x1b[?7u\x1b[?1;2c')
        key(press); wait('Press Ctrl+C again to leave.')
        if keyboard == 'kitty':
            key(b'\x1b[99;5:3u'); read_for(.1)
            key(b'\x1b[99;5:2u'); read_for(.1)
            assert b'Keep this session running?' not in output
        key(press); wait('Keep this session running?')
        if keyboard == 'kitty':
            key(b'\x1b[99;5:3u')
            key(b'\x1b[99;5:2u')
        key(press); key(b'\x04'); read_for(.15)
        assert child.poll() is None
        assert b'Welcome to OpenRUA' not in frame
        key(b'\x1b'); wait('Welcome to OpenRUA')
        key(b'/quit\r'); wait('Keep this session running?')
        key(b'\r')
        deadline = time.monotonic() + 12
        while child.poll() is None and time.monotonic() < deadline:
            read_for(.05)
        assert child.wait(timeout=2) == 0, output.decode(errors='replace')
        read_for(.05)
        facts = json.loads(result.read_text())
        assert facts == dict(calls=[], saves=0, messages=[[], []],
                             closed=[True, False], interrupted=[False, False])
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
    finally:
        if child.poll() is None: child.kill()
        child.wait(); os.close(master)


def test_parent_exit_restores_terminal_and_does_not_reopen_an_exit_menu(tmp_path):
    master, slave = pty.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 24, 80, 0, 0))
    child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.application', str(tmp_path / 'result.json')],
        cwd=Path(__file__).resolve().parents[2], stdin=slave, stdout=slave, stderr=slave,
        env={**os.environ, 'TERM': 'xterm-256color'})
    os.close(slave)
    output, frame = bytearray(), bytearray()
    def wait(text):
        deadline = time.monotonic() + 12
        while text.encode() not in frame:
            if select.select([master], [], [], .05)[0]:
                data = os.read(master, 65536); output.extend(data); frame.extend(data)
            assert time.monotonic() < deadline, output.decode(errors='replace')
            assert child.poll() is None, output.decode(errors='replace')
    def key(data):
        time.sleep(.2)
        while select.select([master], [], [], 0)[0]: output.extend(os.read(master, 65536))
        frame.clear(); os.write(master, data)
    try:
        wait('Choose your environment'); key(b'2')
        wait('Choose a simulation'); key(b'2')
        wait('Choose an environment'); key(b'1')
        wait('Choose your coding agent'); key(b'1')
        wait('Agent settings'); key(b'1')
        wait('Review your project'); key(b'1')
        wait('Fixture build failed'); key(b'1')
        wait('Ready')
        child.terminate()
        child.wait(timeout=5)
        deadline = time.monotonic() + 8
        disconnected = False
        while time.monotonic() < deadline:
            if select.select([master], [], [], .05)[0]:
                try: data = os.read(master, 65536)
                except OSError:
                    disconnected = True; break
                if not data:
                    disconnected = True; break
                output.extend(data)
        assert disconnected, 'frontend kept the terminal open after its parent exited'
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
        assert b'Keep session running' not in output
    finally:
        if child.poll() is None: child.kill()
        child.wait()
        os.close(master)


@pytest.mark.parametrize("entry", [[], ["--shared"]])
def test_real_startup_reports_invalid_preferences_then_opens_after_explicit_repair(tmp_path, entry):
    import yaml
    home, project = tmp_path / 'home', tmp_path / 'project'
    home.mkdir(); project.mkdir()
    config = home / 'config.yaml'
    preferences = {'agent': 'codex', 'agents': {'codex': {'model': 'personal-model'}}}
    config.write_text(yaml.safe_dump({**preferences, 'robot': 'panda',
                                    'simulator': 'robosuite', 'benchmark': 'libero_pro'}))
    original = config.read_bytes()

    def run(actions):
        master, slave = pty.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 30, 100, 0, 0))
        child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.startup', *entry,
                                  '--home', str(home), '--workspace', str(project)],
            cwd=Path(__file__).resolve().parents[2], stdin=slave, stdout=slave, stderr=slave,
            env={**os.environ, 'TERM': 'xterm-256color'})
        os.close(slave)
        output, frame = bytearray(), bytearray()
        try:
            for marker, key in actions:
                deadline = time.monotonic() + 15
                while marker.encode() not in frame:
                    if select.select([master], [], [], .05)[0]:
                        try: data = os.read(master, 65536)
                        except OSError as exc:
                            raise AssertionError(output.decode(errors='replace')) from exc
                        output.extend(data); frame.extend(data)
                    assert child.poll() is None, output.decode(errors='replace')
                    assert time.monotonic() < deadline, output.decode(errors='replace')
                time.sleep(.2)
                while select.select([master], [], [], 0)[0]: output.extend(os.read(master, 65536))
                frame.clear(); os.write(master, key() if callable(key) else key)
            deadline = time.monotonic() + 10
            while child.poll() is None and time.monotonic() < deadline:
                if select.select([master], [], [], .05)[0]:
                    try: output.extend(os.read(master, 65536))
                    except OSError: break
            code = child.wait(timeout=2)
            while select.select([master], [], [], 0)[0]:
                try: output.extend(os.read(master, 65536))
                except OSError: break
            assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
            assert not (home / 'sandboxes').exists()
            return code, bytes(output)
        finally:
            if child.poll() is None: child.kill()
            child.wait(); os.close(master)

    code, output = run([('Trust this project directory?', b'\r'), ('Check again', b'\x1b')])
    assert code == 78
    assert b'config schema --user' in output
    assert b'session may still be running' not in output
    assert config.read_bytes() == original

    # The schema stays strict. Repair is explicit and retains personal facts.
    def repair():
        config.write_text(yaml.safe_dump(preferences))
        return b'\r'

    code, output = run([('Check again', repair), ('Personal settings check passed', b'\r')])
    assert code == 0
    assert b'Get a prompt' not in output
    assert b'Choose your environment' not in output
    cleaned = config.read_bytes()
    setup = [
        ('Choose your environment', b'2'), ('Choose a simulation', b'1'),
        ('Choose an environment', b'1'), ('Choose your coding agent', b'2' if entry else b'\r'),
    ]
    if entry:
        setup.extend([('Agent settings', b'1'), ('Review your project', b'3'), ('personal-model', b'\x04')])
    else:
        setup.append(('Save project and start', b'\x04'))
    code, output = run(setup)
    assert code == 0
    assert config.read_bytes() == cleaned
    saved = project / '.openrua/settings.json'
    assert not saved.exists()
    saved.parent.mkdir(exist_ok=True)
    saved.write_text('{"robot":')
    code, output = run([('Get a prompt', b'\x1b[B\r')])
    assert code == 78 and b'config check' in output and b'Ask before editing' in output
    assert saved.read_text() == '{"robot":'

    def fix_json():
        saved.write_text('{"robot":"./missing.yaml"}')
        return b'\r'

    def fix_robot():
        saved.write_text('{"robot":"panda","sim":"robosuite"}')
        return b'\r'

    code, output = run([('Check again', fix_json), ('robot file not found', fix_robot),
                        ('Configuration check passed', b'\r')])
    assert code == 0
    assert b'No robot was started' in output
    assert saved.read_text() == '{"robot":"panda","sim":"robosuite"}'


@pytest.mark.parametrize('columns,rows', [(100, 30), (40, 18)])
def test_startup_update_retry_log_and_continue_share_one_fullscreen(tmp_path, columns, rows):
    home, project = tmp_path / 'home', tmp_path / 'project'
    home.mkdir(); project.mkdir()
    master, slave = pty.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', rows, columns, 0, 0))
    child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.updates',
        '--home', str(home), '--workspace', str(project), '--trust-workspace'],
        cwd=Path(__file__).resolve().parents[2], stdin=slave, stdout=slave, stderr=slave,
        env={**os.environ, 'TERM': 'xterm-256color'})
    os.close(slave)
    output, frame = bytearray(), bytearray()
    def wait(text):
        deadline = time.monotonic() + 15
        while text.encode() not in frame:
            if select.select([master], [], [], .05)[0]:
                try: data = os.read(master, 65536)
                except OSError: break
                output.extend(data); frame.extend(data)
            assert child.poll() is None, output.decode(errors='replace')
            assert time.monotonic() < deadline, output.decode(errors='replace')
        assert text.encode() in frame, output.decode(errors='replace')
    def key(value):
        time.sleep(.2)
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        frame.clear(); os.write(master, value)
    try:
        wait('Update now'); key(b'1')
        wait('Update failed')
        assert b'RAW INSTALLER OUTPUT' not in output
        key(b'3'); wait('RAW INSTALLER OUTPUT')
        key(b'\x1b'); wait('Update failed')
        key(b'2'); wait('Update installed')
        key(b'1')
        child.wait(timeout=5)
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        assert child.returncode == 0, output.decode(errors='replace')
        assert (home / 'continued').is_file()
        assert (home / 'attempts').read_text() == '2'
        logs = list((home / 'updates').glob('*/output.log'))
        assert len(logs) == 2 and all(p.stat().st_mode & 0o777 == 0o600 for p in logs)
        assert not (home / 'sandboxes').exists()
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
    finally:
        if child.poll() is None: child.kill()
        child.wait(); os.close(master)


def test_interrupting_an_update_stops_its_installer_and_restores_the_terminal(tmp_path):
    home, project = tmp_path / 'home', tmp_path / 'project'
    home.mkdir(); project.mkdir()
    master, slave = pty.openpty()
    child = subprocess.Popen([sys.executable, '-m', 'ui.terminal.test.updates', '--slow-fixture',
        '--home', str(home), '--workspace', str(project), '--trust-workspace'],
        cwd=Path(__file__).resolve().parents[2], stdin=slave, stdout=slave, stderr=slave,
        env={**os.environ, 'TERM': 'xterm-256color'})
    os.close(slave)
    output = bytearray(); selected = False; interrupted = False
    try:
        deadline = time.monotonic() + 15
        while child.poll() is None and time.monotonic() < deadline:
            if select.select([master], [], [], .05)[0]:
                try: output.extend(os.read(master, 65536))
                except OSError: break
            if not selected and b'Update now' in output:
                os.write(master, b'1'); selected = True
            if selected and not interrupted and (home / 'installer-pid').exists():
                os.write(master, b'\x03'); interrupted = True
        assert child.wait(timeout=5) == 130, output.decode(errors='replace')
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        assert interrupted
        with pytest.raises(ProcessLookupError):
            os.kill(int((home / 'installer-pid').read_text()), 0)
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
        assert b'Traceback' not in output
    finally:
        if child.poll() is None: child.kill()
        child.wait(); os.close(master)


def test_model_loading_interrupt_returns_to_picker_and_can_retry(tmp_path):
    source = Path(__file__).resolve().parents[2] / 'ui/terminal/src/main.mjs'
    program = tmp_path / 'catalog.py'
    program.write_text('''
import json, sys
from pathlib import Path
from openrua.agents.conversation import Conversation
from openrua.cli.model_catalog import read
from openrua.plugins.agents.claude_conversation import ClaudeConversation
from openrua.terminal.application import Application
from openrua.terminal.launcher import runtime, setup

root, source = Path(sys.argv[1]), Path(sys.argv[2])
values = dict(robot='', sim='', bench='', agent='fixture', model='draft-model',
              name='draft-session', auth_mode='api', api_key_file='/keys/draft.key')
seen, saves = [], []
first = True
with Application(runtime, lambda: source) as application:
    def screen(spec):
        global first
        if first:
            first = False
            return dict(action='models', values=values, intent='connect', agent_step=True)
        return application.screen(spec)
    def discover(incoming, intent):
        seen.append(dict(incoming))
        if len(seen) > 1:
            return [dict(value='native-model', label='Refreshed native model')]
        child = ("import os, sys; from pathlib import Path; "
                 "sys.stdin.readline(); Path(sys.argv[1]).write_text(str(os.getpid())); sys.stdin.read()")
        return read(Conversation([sys.executable, '-u', '-c', child, str(root/'catalog-pid')],
                                 ClaudeConversation('native')))
    setup(values, {}, 'Fixture project', saves.append, None, None, {}, lambda: [], lambda _: None,
          screen=screen, application=application, resolve_models=discover)
(root/'result.json').write_text(json.dumps(dict(seen=seen, saves=saves)))
''')
    master, slave = pty.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 30, 100, 0, 0))
    child = subprocess.Popen([sys.executable, str(program), str(tmp_path), str(source)],
        stdin=slave, stdout=slave, stderr=slave, env={**os.environ, 'TERM': 'xterm-256color'})
    os.close(slave)
    output = bytearray()
    def wait(condition):
        deadline = time.monotonic() + 12
        while not condition():
            if select.select([master], [], [], .05)[0]:
                try: output.extend(os.read(master, 65536))
                except OSError: break
            assert child.poll() is None, output.decode(errors='replace')
            assert time.monotonic() < deadline, output.decode(errors='replace')
        assert condition(), output.decode(errors='replace')
    try:
        wait(lambda: (tmp_path / 'catalog-pid').exists() and b'Loading models' in output)
        os.write(master, b'\x03')
        wait(lambda: b'Model loading canceled.' in output)
        assert b'Select Model' in output and b'Current model: draft-model' in output
        with pytest.raises(ProcessLookupError):
            os.kill(int((tmp_path / 'catalog-pid').read_text()), 0)
        assert b'2. Refresh model list' in output
        os.write(master, b'2')
        wait(lambda: b'Refreshed native model' in output)
        os.write(master, b'\x04')
        assert child.wait(timeout=5) == 0, output.decode(errors='replace')
        while select.select([master], [], [], 0)[0]:
            try: output.extend(os.read(master, 65536))
            except OSError: break
        facts = json.loads((tmp_path / 'result.json').read_text())
        assert facts['saves'] == []
        assert len(facts['seen']) == 2 and facts['seen'][0] == facts['seen'][1]
        assert facts['seen'][1]['api_key_file'] == '/keys/draft.key'
        assert b'Traceback' not in output
        assert output.count(b'\x1b[?1049h') == output.count(b'\x1b[?1049l') == 1
    finally:
        if child.poll() is None: child.kill()
        child.wait(); os.close(master)
