"""A camera probe reports every topic with one wait across all sensors."""

from types import SimpleNamespace
import sys

import pytest

from openrua.runner import check_cameras, preflight


def test_streams_are_subscribed_before_waiting_and_share_one_budget(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(check_cameras, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    subscriptions = {}
    seen = []

    def subscribe(kind, topic, callback, qos, raw):
        assert raw and qos == 'sensor'
        assert kind == ('intrinsics' if topic.endswith('/info') else 'image')
        assert topic not in subscriptions
        subscriptions[topic] = callback
        return topic

    def spin_once(node, timeout_sec):
        seen.append(set(subscriptions))
        assert timeout_sec == pytest.approx(1 - clock.now)
        if '/shared' in subscriptions:
            clock.now += .25
            subscriptions['/shared'](b'frame')
        else:
            clock.now += timeout_sec

    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(spin_once=spin_once))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(qos_profile_sensor_data='sensor'))
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', SimpleNamespace(Image='image', CameraInfo='intrinsics'))
    node = SimpleNamespace(create_subscription=subscribe, destroy_subscription=subscriptions.pop)
    result = check_cameras.observe(node, {'left': {'color': '/shared', 'info': '/left/info'},
                                          'right': {'color': '/shared', 'depth': '/right/depth'}}, 1)
    assert seen == [{'/shared', '/left/info', '/right/depth'}, {'/left/info', '/right/depth'}]
    assert clock.now == 1
    assert result == {'left': {'/shared': .25, '/left/info': None},
                      'right': {'/shared': .25, '/right/depth': None}}


def test_preflight_uses_one_process_for_two_cameras():
    agent = SimpleNamespace(credentials_check=lambda: None, sandbox_cli_check=lambda: None)
    cameras = {'list': ['left', 'right'], 'types': {'openrua-sim': {
        'topics': {'color': '/{name}/color', 'info': '/{name}/info'}}}}
    commands = preflight.build_checks({'machine': {'cameras': cameras}}, agent)
    groups = [(names, cmd) for names, cmd in commands if isinstance(names, tuple)]
    assert len(groups) == 1
    names, command = groups[0]
    assert names == ('camera_flow_left', 'camera_flow_right')
    assert '/left/color' in command and '/right/info' in command
    assert 'timeout -k' in command and '--report' in command
    cameras['list'] = ['left', 'left']
    with pytest.raises(ValueError, match='Duplicate camera'):
        preflight.build_checks({'machine': {'cameras': cameras}}, agent)


def test_scene_uses_one_camera_after_delayed_discovery(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(check_cameras, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    def spin(node, timeout_sec):
        clock.now += timeout_sec

    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(spin_once=spin))
    topics = {k: '/{name}/' + k for k in ('color', 'depth', 'info')}
    graph = [('/a/color', ['std_msgs/msg/String']), ('/b/color', ['sensor_msgs/msg/Image'])]
    node = SimpleNamespace(get_topic_names_and_types=lambda: graph if clock.now >= .2 else [])
    with pytest.raises(TimeoutError, match='No camera'):
        check_cameras.scene_streams(node, topics, .1)
    assert clock.now == .1
    assert check_cameras.scene_streams(node, topics, 1) == {
        'camera_frame_flow': {'color': '/b/color'},
        'camera_depth_intrinsics_flow': {'depth': '/b/depth', 'info': '/b/info'}}
    assert clock.now == .2
