"""Depth measurements follow native ROS image layouts and REP 118 units."""
import importlib.util
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as NS

import pytest

from openrua.sandbox import workspace


@pytest.fixture
def tool(monkeypatch):
    for name, value in {
        'rclpy': NS(), 'rclpy.qos': NS(qos_profile_sensor_data=object()),
        'sensor_msgs.msg': NS(CameraInfo=object(), Image=object()),
        'tf2_ros': NS(Buffer=NS, TransformListener=NS),
    }.items():
        monkeypatch.setitem(sys.modules, name, value)
    path = Path(workspace.__file__).parent / 'workspace/tools/perception/px2world.py'
    spec = importlib.util.spec_from_file_location('px2world', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('kind', ['Image', 'CameraInfo'])
def test_grab_uses_sensor_qos(tool, kind):
    message = object()
    def subscribe(msg_type, topic, receive, qos):
        assert qos is sys.modules['rclpy.qos'].qos_profile_sensor_data
        receive(message)
    node = NS(create_subscription=subscribe, destroy_subscription=lambda sub: None,
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=0)))
    assert tool._grab(node, '/camera', getattr(tool, kind)) is message


def message(encoding='32FC1', big=False, padding=b''):
    code, factor = ('f', 1) if encoding == '32FC1' else ('H', 1000)
    order = '>' if big else '<'
    rows = [struct.pack(order + code * 2, factor * a, factor * b) + padding
            for a, b in [(1, 2), (3, 4)]]
    return NS(width=2, height=2, step=len(rows[0]), encoding=encoding,
              is_bigendian=int(big), data=b''.join(rows))


@pytest.mark.parametrize('encoding', ['32FC1', '16UC1'])
@pytest.mark.parametrize('big', [False, True])
@pytest.mark.parametrize('padding', [b'', b'\xff' * 4])
def test_pixel_uses_native_layout_and_returns_meters(tool, encoding, big, padding):
    image = message(encoding, big, padding)
    assert tool.depth_meters(image, 0, 1) == 3.0
    assert tool.depth_meters(image, 1, 1) == 4.0


@pytest.mark.parametrize('value', [0., -1., float('nan'), float('inf'), -float('inf')])
def test_invalid_float_depth_does_not_produce_coordinates(tool, value):
    image = message()
    image.data = struct.pack('<f', value) + image.data[4:]
    with pytest.raises(ValueError, match='no valid depth'):
        tool.depth_meters(image, 0, 0)


def test_zero_raw_depth_is_invalid(tool):
    image = message('16UC1')
    image.data = b'\x00\x00' + image.data[2:]
    with pytest.raises(ValueError, match='no valid depth'):
        tool.depth_meters(image, 0, 0)


@pytest.mark.parametrize('u,v', [(-1, 0), (2, 0), (0, -1), (0, 2)])
def test_pixel_outside_image_fails(tool, u, v):
    with pytest.raises(ValueError, match='outside'):
        tool.depth_meters(message(), u, v)


@pytest.mark.parametrize('change', [{'encoding': 'mono16'}, {'step': 1}, {'data': b'\x00'}])
def test_unsupported_or_broken_message_fails(tool, change):
    image = message()
    image.__dict__.update(change)
    with pytest.raises(ValueError):
        tool.depth_meters(image, 0, 0)


def test_px2world_rejects_uncalibrated_camera_info(tool, monkeypatch, capsys):
    import sys

    class Node:
        def get_clock(self):
            return NS(now=lambda: NS(nanoseconds=1_000_000_000))

    class Transform:
        transform = NS(
            rotation=NS(x=0, y=0, z=0, w=1),
            translation=NS(x=0, y=0, z=0),
        )

    class Buffer:
        def can_transform(self, *_):
            return True

        def lookup_transform(self, *_):
            return Transform()

    node = Node()
    tool.rclpy = NS(
        init=lambda: None,
        create_node=lambda _: node,
        spin_once=lambda *_args, **_kwargs: None,
        shutdown=lambda: None,
        time=NS(Time=lambda: None),
    )
    monkeypatch.setattr(tool, "camera_entry", lambda _: ({"depth": "/depth", "info": "/info"}, "world"))
    monkeypatch.setattr(tool, "_grab", lambda _node, topic, *_args: (
        message() if topic == "/depth" else
        NS(k=[0, 0, 0, 0, 0, 0, 0, 0, 0], header=NS(frame_id="camera"))
    ))
    monkeypatch.setattr(tool, "Buffer", Buffer)
    monkeypatch.setattr(tool, "TransformListener", lambda *_: None)
    monkeypatch.setattr(sys, "argv", ["px2world.py", "camera", "0", "0"])

    with pytest.raises(SystemExit, match="uncalibrated"):
        tool.main()
    assert capsys.readouterr().out == ""
