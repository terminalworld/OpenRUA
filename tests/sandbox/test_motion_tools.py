"""Starter commands preserve documented arguments and native action failures."""

import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

from openrua.sandbox import workspace


BOUNDS = dict(interpolates=True, max_delta_rad=1., max_mean_speed_rad_s=.5, goal_tolerance_rad=.02)
ARM = dict(joints=['a', 'b'], port='/trajectory', limits_rad=[[-2, 2], [-1, 1]], single_point=BOUNDS)


def tool(name):
    group = 'gripper' if name == 'gripper_cmd' else 'arm'
    path = workspace.ADDONS / group / 'tools/action' / (name + '.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('options,point,seconds', [
    ([], 'hand', 4.0), (['--at', 'tcp'], 'tcp', 4.0),
    (['2', '--at', 'tcp'], 'tcp', 2.0), (['--at=hand', '3'], 'hand', 3.0),
])
def test_ik_target_options_do_not_become_coordinates(options, point, seconds):
    parsed = tool('ik_move').parse_args(['0.1', '-0.2', '0.3', '0', '1', '0', '0', *options])
    assert (parsed.x, parsed.y, parsed.z) == (.1, -.2, .3)
    assert (parsed.qx, parsed.qy, parsed.qz, parsed.qw) == (0, 1, 0, 0)
    assert parsed.at == point and parsed.seconds == seconds


@pytest.mark.parametrize('options', [['--at', 'unknown'], ['--at'], ['--unknown']])
def test_ik_rejects_invalid_options_before_ros(options):
    with pytest.raises(SystemExit) as error:
        tool('ik_move').main(['0', '0', '0', '0', '0', '0', '1', *options])
    assert error.value.code == 2


@pytest.mark.parametrize('accepted,status,code,expected', [
    (True, 4, 0, 0), (True, 4, -5, 1),
    (True, 6, 0, 1), (True, 5, 0, 1), (False, None, None, 1),
])
@pytest.mark.parametrize('actual', [[.1, -.2], [.7716, -.2], None])
def test_trajectory_exit_reflects_native_result(monkeypatch, capsys, accepted, status, code, expected, actual):
    module = tool('fjt_send')
    calls = []
    outcome = NS(status=status, result=NS(error_code=code, error_string='native diagnostic'))
    class Handle:
        def __init__(self):
            self.accepted = accepted
        def get_result_async(self):
            assert accepted, 'a rejected goal has no result to await'
            return NS(result=lambda: outcome, done=lambda: True)
    class Client:
        def __init__(self, *args):
            pass
        def wait_for_server(self, **kwargs):
            return True
        def send_goal_async(self, goal):
            calls.append(goal)
            return NS(result=Handle)
    node = NS(destroy_node=lambda: calls.append('destroy'))
    states = iter([[0., 0.], actual])
    monkeypatch.setattr(module, 'read_joints', lambda *a, **kw: next(states))
    modules = {
        'rclpy': NS(init=lambda: None, create_node=lambda _: node,
                    spin_until_future_complete=lambda *a, **kw: None,
                    spin_once=lambda *a, **kw: None,
                    shutdown=lambda: calls.append('shutdown')),
        'rclpy.action': NS(ActionClient=Client),
        'action_msgs.msg': NS(GoalStatus=NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)),
        'builtin_interfaces.msg': NS(Duration=NS),
        'control_msgs.action': NS(FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS()))),
        'trajectory_msgs.msg': NS(JointTrajectoryPoint=NS),
        'sensor_msgs.msg': NS(JointState=object),
    }
    for name, value in modules.items():
        monkeypatch.setitem(sys.modules, name, value)
    monkeypatch.setattr(sys, 'argv', ['fjt_send.py', '0.1,-0.2', '2'])
    monkeypatch.setattr(module, 'manifest_entry', lambda arm, machine: ARM)
    assert module.main() == (expected or int(actual != [.1, -.2]))
    assert calls[0].trajectory.joint_names == ['a', 'b']
    assert calls[0].trajectory.points[0].positions == [.1, -.2]
    assert calls[-2:] == ['destroy', 'shutdown']
    output = capsys.readouterr()
    if accepted and actual:
        gap = '0.0000' if actual[0] == .1 else '0.6716'
        assert f'largest gap to target: {gap} rad' in output.out
    elif accepted:
        assert 'arrival unknown' in output.err
    if not accepted:
        assert 'rejected' in output.err
    elif expected:
        assert 'native diagnostic' in output.err
    elif actual == [.1, -.2]:
        assert not output.err
    elif actual:
        assert 'target not reached' in output.err
    if accepted:   # the goal's fate leads: a canceled goal is not "done"
        assert {4: 'controller succeeded', 5: 'canceled', 6: 'aborted'}[status] in output.out


def test_a_position_list_may_start_with_a_negative_number():
    module = tool('fjt_send')
    assert module.positional_last(['-0.5,0.2', '2', '--arm', 'right']) == \
        ['--arm', 'right', '--', '-0.5,0.2', '2']
    assert module.positional_last(['--arm', 'left', '0.1,0', '1']) == \
        ['--arm', 'left', '--', '0.1,0', '1']
    assert module.positional_last(['-h']) == ['-h', '--']


@pytest.mark.parametrize('point,expected_z', [('hand', .3), ('tcp', .2)])
def test_ik_requests_the_manifest_hand_link(monkeypatch, point, expected_z):
    module = tool('ik_move')
    requests = []
    manifest = {'frames': {'hand': 'custom_hand'}, 'hand': {'tcp_offset_m': .1},
                'planning': {'group': 'custom_arm', 'ik_service': '/ik'},
                'actuators': [{'kind': 'joint_trajectory', 'joints': ['joint_a']}]}
    joint_state = NS(name=['joint_a'], position=[.5])
    result = NS(error_code=NS(val=1), solution=NS(joint_state=joint_state))
    class Client:
        def wait_for_service(self, **kwargs):
            return True
        def call_async(self, request):
            requests.append(request)
            return NS(result=lambda: result)
    class Node:
        def create_subscription(self, kind, topic, callback, qos):
            callback(joint_state)
        def get_clock(self):
            return NS(now=lambda: NS(nanoseconds=0))
        def create_client(self, kind, name):
            assert name == '/ik'
            return Client()
    def request():
        pose = NS(position=NS(), orientation=NS())
        return NS(ik_request=NS(ik_link_name='', robot_state=NS(),
                               pose_stamped=NS(header=NS(), pose=pose)))
    monkeypatch.setitem(sys.modules, 'rclpy', NS(
        init=lambda: None, create_node=lambda _: Node(),
        spin_until_future_complete=lambda *a, **kw: None, shutdown=lambda: None))
    monkeypatch.setitem(sys.modules, 'moveit_msgs.srv', NS(GetPositionIK=NS(Request=request)))
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(JointState=lambda: NS(name=[], position=[])))
    monkeypatch.setattr(module, 'manifest', lambda machine: manifest)
    def move(entry, seconds, solve):
        assert solve(Node(), [.5]) == [.5]
        assert requests[0].ik_request.robot_state.joint_state.position == [.5]
        return 0
    monkeypatch.setitem(sys.modules, 'fjt_send', NS(manifest_entry=lambda arm, m: m['actuators'][0], move=move))
    with pytest.raises(SystemExit) as error:
        module.main(['.1', '.2', '.3', '0', '0', '0', '1', '--at', point])
    assert error.value.code == 0
    assert requests[0].ik_request.ik_link_name == 'custom_hand'
    assert requests[0].ik_request.group_name == 'custom_arm'
    assert requests[0].ik_request.pose_stamped.pose.position.z == pytest.approx(expected_z)


def test_ik_without_a_planning_group_stops_before_any_request(monkeypatch):
    module = tool('ik_move')
    manifest = {'frames': {'hand': 'custom_hand'}, 'planning': {'ik_service': '/ik'},
                'actuators': [{'kind': 'joint_trajectory', 'joints': ['joint_a']}]}
    monkeypatch.setitem(sys.modules, 'rclpy', NS(init=lambda: pytest.fail('rclpy used')))
    monkeypatch.setitem(sys.modules, 'moveit_msgs.srv', NS(GetPositionIK=NS()))
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(JointState=NS()))
    monkeypatch.setattr(module, 'manifest', lambda machine: manifest)
    with pytest.raises(SystemExit) as error:
        module.main(['.1', '.2', '.3', '0', '0', '0', '1'])
    assert 'planning group' in str(error.value.code)


def test_ik_at_tcp_refuses_to_guess_the_offset(monkeypatch):
    # Without hand.tcp_offset_m, --at tcp used to aim the hand silently.
    module = tool('ik_move')
    monkeypatch.setattr(module, 'manifest', lambda machine: {
        'frames': {'hand': 'h'}, 'hand': {}, 'planning': {'group': 'arm'},
        'actuators': [{'kind': 'joint_trajectory', 'joints': ['a'], 'port': '/t'}]})
    with pytest.raises(SystemExit, match='tcp_offset_m'):
        module.main(['0', '0', '0', '0', '0', '0', '1', '--at', 'tcp'])


@pytest.mark.parametrize("before_send", [False, True])
def test_an_interruption_prevents_dispatch_or_requests_cancellation(monkeypatch, capsys, before_send):
    import signal as signals
    module = tool('fjt_send')
    handlers, canceled = {}, []
    class Handle:
        accepted = True
        def get_result_async(self):
            return NS(done=lambda: False, result=lambda: None)
        def cancel_goal_async(self):
            canceled.append(True)
            return NS(result=lambda: NS(goals_canceling=['goal']))
    class Client:
        def __init__(self, *args):
            pass
        def wait_for_server(self, **kwargs):
            return True
        def send_goal_async(self, goal):
            assert not before_send
            return NS(result=Handle)
    def spin(*args, **kwargs):
        # the signal arrives while the arm moves
        if signals.SIGINT in handlers and not canceled:
            handlers[signals.SIGINT](signals.SIGINT, None)
    node = NS(destroy_node=lambda: None)
    modules = {
        'rclpy': NS(init=lambda: None, create_node=lambda _: node,
                    spin_until_future_complete=spin, shutdown=lambda: None),
        'rclpy.action': NS(ActionClient=Client),
        'action_msgs.msg': NS(GoalStatus=NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)),
        'builtin_interfaces.msg': NS(Duration=NS),
        'control_msgs.action': NS(FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS()))),
        'trajectory_msgs.msg': NS(JointTrajectoryPoint=NS),
        'sensor_msgs.msg': NS(JointState=object),
    }
    for name, value in modules.items():
        monkeypatch.setitem(sys.modules, name, value)
    monkeypatch.setattr(module.signal, 'signal', lambda sig, handler: handlers.__setitem__(sig, handler))
    monkeypatch.setattr(sys, 'argv', ['fjt_send.py', '0.1,-0.2', '2'])
    monkeypatch.setattr(module, 'manifest_entry', lambda arm, machine: ARM)
    monkeypatch.setattr(module, 'read_joints', lambda *a, **kw: [0., 0.])
    if before_send:
        def output(message, **kwargs):
            if message == "sending trajectory":
                handlers[signals.SIGTERM](signals.SIGTERM, None)
        monkeypatch.setattr(module, "print", output, raising=False)
        assert module.main() == 128 + signals.SIGTERM
        assert not canceled
        return
    assert module.main() == 128 + signals.SIGINT
    assert canceled == [True]
    assert 'cancellation accepted, motion unconfirmed' in capsys.readouterr().err


@pytest.mark.parametrize('status,expected', [(4, 0), (5, 1), (6, 1), (None, 1)])
def test_gripper_exit_reflects_action_status_even_when_stalled(monkeypatch, tmp_path, capsys,
                                                              status, expected):
    result = NS(position=.012, reached_goal=False, stalled=True)
    outcome = NS(status=status, result=result) if status is not None else None
    handle = NS(accepted=True, get_result_async=lambda: NS(done=lambda: True, result=lambda: outcome))
    client = NS(wait_for_server=lambda **kw: True,
                send_goal_async=lambda goal: NS(result=lambda: handle))
    cleanup = []
    node = NS(destroy_node=lambda: cleanup.append('destroy'))
    for name, value in {
        'rclpy': NS(init=lambda: None, create_node=lambda _: node,
                    spin_until_future_complete=lambda *a, **kw: None,
                    shutdown=lambda: cleanup.append('shutdown')),
        'rclpy.action': NS(ActionClient=lambda *a: client),
        'action_msgs.msg': NS(GoalStatus=NS(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)),
        'control_msgs.action': NS(GripperCommand=NS(Goal=lambda: NS(command=NS()))),
    }.items():
        monkeypatch.setitem(sys.modules, name, value)
    module = tool('gripper_cmd')
    monkeypatch.setattr(module.signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sys, 'argv', ['gripper_cmd.py', 'closed'])
    module.__file__ = str(tmp_path / 'tools/action/gripper_cmd.py')
    (tmp_path / 'machine.yaml').write_text(
        'actuators: [{kind: gripper, port: /grip, closed: 0, unit: m, max_effort: 5}]')
    assert module.main() == expected
    assert cleanup == ['destroy', 'shutdown']
    output = capsys.readouterr()
    if status is None:
        assert 'result unavailable' in output.err
    else:
        assert f'position=0.0120 m reached_goal=False stalled=True (status {status})' in output.out
        assert bool(output.err) == bool(expected)


@pytest.mark.parametrize('point,seconds', [([1.8038, 0.], 10), ([.8, 0.], 1),
                                           ([0., 1.1], 5), ([float('nan'), 0.], 1)])
def test_direct_move_rejects_joint_jump_speed_travel_or_bad_number(point, seconds):
    module = tool('fjt_send')
    with pytest.raises(SystemExit, match='no motion sent'):
        module.check_target(ARM, [0., .5], point, seconds)
    module.check_target(ARM, [0., .5], [.9, -.4], 2)


@pytest.mark.parametrize('bounds', [None, {**BOUNDS, 'interpolates': False}])
def test_unverified_or_step_controller_never_receives_an_endpoint(bounds):
    with pytest.raises(SystemExit, match='single_point'):
        tool('fjt_send').move({**ARM, 'single_point': bounds}, 5, [0., -.7])


def test_joint_sample_rejects_stale_partial_and_invalid_data(monkeypatch):
    module = tool('fjt_send')
    def state(sec, names, positions):
        return NS(header=NS(stamp=NS(sec=sec, nanosec=0)), name=names, position=positions)
    samples = iter([state(2, ['a','b'], [5., 5.]), state(3, ['a'], [.1]),
                    state(3, ['b'], [.2]), state(3, ['a','b'], [0., float('nan')]),
                    state(3, ['b','a'], [.4, .3])])
    callbacks = []
    node = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=3_000_000_000)),
              create_subscription=lambda t, n, cb, q: callbacks.append(cb),
              destroy_subscription=lambda sub: callbacks.clear())
    monkeypatch.setitem(sys.modules, 'rclpy', NS(spin_once=lambda *a, **kw: callbacks[0](next(samples))))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', NS(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', NS(JointState=object))
    assert module.read_joints(node, ['a','b'], hardware=True) == [.3, .4]
    assert module.read_joints(node, ['a','b'], hardware=True, timeout=0) is None


def test_project_direct_move_settings_survive_normalization_and_manifest(tmp_path):
    from openrua.config.loader import normalize_arms
    from openrua.config.schema import Arm
    import yaml
    arm = Arm(joints=ARM['joints'], limits_rad=ARM['limits_rad'], single_point=BOUNDS)
    cfg = normalize_arms({'machine': {'arm': arm.model_dump(), 'ports': {'trajectory': '/arm'},
                                      'backend': {'kind': 'real'}, 'cameras': {'list': []}}})
    workspace.write_machine_manifest(cfg, tmp_path / 'machine.yaml')
    m = yaml.safe_load((tmp_path / 'machine.yaml').read_text())
    assert tool('fjt_send').manifest_entry(None, m)['single_point'] == BOUNDS


@pytest.mark.parametrize('value', [True, 0, -1, float('nan'), float('inf')])
def test_single_point_limits_require_positive_finite_numbers(value):
    from openrua.config.schema import SinglePoint
    with pytest.raises(ValueError):
        SinglePoint(**{**BOUNDS, 'max_delta_rad': value})


def test_historical_simulation_cannot_supply_a_project_motion_default(tmp_path):
    import yaml
    sender, ik = tool('fjt_send'), tool('ik_move')
    sender.__file__ = str(tmp_path / 'tools/action/fjt_send.py')
    ik.__file__ = str(tmp_path / 'tools/action/ik_move.py')
    saved = tmp_path / 'machine.yaml'
    entries = [{'kind': 'joint_trajectory', 'port': '/old'}]
    saved.write_text(yaml.safe_dump({'actuators': entries, 'simulation': {'trajectory_goal_tolerance_rad': .1}}))
    assert 'simulation_tolerance' in sender.manifest_entry(None)
    current = tmp_path / '.openrua/runtime/machine.yaml'
    current.parent.mkdir(parents=True)
    (tmp_path / '.openrua/project').touch()
    with pytest.raises(FileNotFoundError):
        sender.manifest_entry(None)
    with pytest.raises(FileNotFoundError):
        ik.manifest()
    entries[0]['port'] = '/current'
    current.write_text(yaml.safe_dump({'actuators': entries}))
    assert sender.manifest_entry(None) == entries[0]
    assert ik.manifest()['actuators'] == entries
    assert sender.positional_last(['-.2,.1', '3', '--machine', 'file']) == [
        '--machine', 'file', '--', '-.2,.1', '3']
