"""Drive discovery and incoming messages independently of a real ROS installation."""

import sys
from types import SimpleNamespace

import pytest

from openrua.runner import check_motion


@pytest.fixture
def ros(monkeypatch):
    clock = SimpleNamespace(t=0.0)
    servers = set()
    messages = []
    node = SimpleNamespace()

    def subscribe(kind, topic, callback, qos):
        assert topic == "/joint_states" and qos == "sensor"
        node.receive = callback

    def spin_once(node, timeout_sec):
        assert 0 < timeout_sec <= .05
        clock.t += timeout_sec
        if messages:
            endpoints, names, positions = messages.pop(0)
            servers.clear()
            servers.update(endpoints)
            if names:
                node.receive(SimpleNamespace(name=names, position=positions))

    def client(node, kind, port):
        return SimpleNamespace(server_is_ready=lambda: (kind, port) in servers)

    node.create_subscription = subscribe
    modules = {"rclpy": SimpleNamespace(spin_once=spin_once),
               "rclpy.action": SimpleNamespace(ActionClient=client),
               "rclpy.qos": SimpleNamespace(qos_profile_sensor_data="sensor"),
               "control_msgs.action": SimpleNamespace(FollowJointTrajectory=Arm, GripperCommand=Hand),
               "sensor_msgs.msg": SimpleNamespace(JointState=object)}
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.setattr(check_motion, "time", SimpleNamespace(monotonic=lambda: clock.t))
    return node, clock, messages


class Arm:
    pass


class Hand:
    pass


ACTIONS = {"move": ["trajectory", "/arm"], "grip": ["gripper", "/hand"]}
GROUPS = {"flow": [], "arm": ["j1", "j2"], "gripper": ["finger"]}
READY = {(Arm, "/arm"), (Hand, "/hand")}


def test_late_servers_and_separate_groups_finish_early(ros):
    node, clock, messages = ros
    messages.extend([
        (set(), ["j1", "j2", "finger"], [0, 0, 0]),
        (READY, [], []),
        (READY, ["j10", "j2"], [1, 2]),
        (READY, ["finger"], [0]),
        (READY, ["j2", "j1"], [1, 2]),
    ])
    result = check_motion.observe(node, GROUPS, ACTIONS, 5)
    assert result == dict.fromkeys([*GROUPS, *ACTIONS])
    assert clock.t == pytest.approx(.25)


@pytest.mark.parametrize("endpoints", [set(), {(Arm, "/arm"), (Arm, "/hand")}])
def test_type_and_current_server_availability_matter(ros, endpoints):
    node, clock, messages = ros
    messages.extend([(READY, [], []), (endpoints, ["finger", "j1", "j2"], [0, 0, 0])])
    result = check_motion.observe(node, GROUPS, ACTIONS, .23)
    assert "/hand" in result["grip"]
    assert bool(result["move"]) == (not endpoints)
    assert result["arm"] is None
    assert clock.t == pytest.approx(.23)


def test_early_sample_does_not_survive_server_loss_and_recovery(ros):
    node, clock, messages = ros
    messages.extend([(READY, [], []), (READY, ["j1", "j2"], [0, 0]),
                     (set(), [], []), (READY, [], []), (READY, ["finger"], [0])])
    result = check_motion.observe(node, GROUPS, ACTIONS, .41)
    assert "No new" in result["arm"]
    assert result["gripper"] is None
    assert clock.t == pytest.approx(.41)


def test_one_complete_frame_per_group(ros):
    node, _, messages = ros
    messages.extend([(set(), ["j1"], [0]), (set(), ["j2"], [0]),
                     (set(), ["j10", "j2"], [1, 2]), (set(), ["j1", "j2"], [1]),
                     (set(), ["j1", "j2"], [float("nan"), 2]),
                     (set(), ["j1", "j2", "j1"], [1, 2, 3])])
    result = check_motion.observe(node, GROUPS, {}, .5)
    assert result["flow"] is None and "j1" in result["arm"] and "finger" in result["gripper"]


def test_missing_topic_and_actions_share_one_deadline(ros):
    node, clock, _ = ros
    result = check_motion.observe(node, GROUPS, ACTIONS, .17)
    assert clock.t == pytest.approx(.17)
    assert all(result.values()) and "No messages" in result["flow"]


def test_actions_without_joints_need_no_subscription(ros):
    node, _, messages = ros
    messages.append((READY, [], []))
    assert check_motion.observe(node, {}, ACTIONS, .2) == dict.fromkeys(ACTIONS)
    assert not hasattr(node, "receive")


def test_sample_before_discovery_needs_a_replacement(ros):
    node, clock, messages = ros
    messages.extend([(set(), ["j1", "j2", "finger"], [0, 0, 0]),
                     (READY, [], []), (READY, ["finger"], [0])])
    result = check_motion.observe(node, GROUPS, ACTIONS, .25)
    assert "No new" in result["arm"] and result["gripper"] is None
    assert clock.t == pytest.approx(.25)
