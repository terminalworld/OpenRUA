"""Check declared ROS action servers and joint state messages in one sandbox node."""

import json
import math
import os
import sys
import time


def observe(node, groups, actions, timeout):
    """Return a reason for each unmet check and None for each satisfied check."""
    import rclpy
    from control_msgs.action import FollowJointTrajectory, GripperCommand
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    deadline = time.monotonic() + timeout
    types = {"trajectory": FollowJointTrajectory, "gripper": GripperCommand}
    clients = {name: ActionClient(node, types[kind], port)
               for name, (kind, port) in actions.items()}
    observed = set()
    missing_joints = {name: set(joints) for name, joints in groups.items()}
    confirmed = set()

    def receive(msg):
        # Different arms and grippers may publish separately. One arm's
        # positions must all come from the same message.
        valid = set()
        if len(msg.name) == len(msg.position) and len(set(msg.name)) == len(msg.name):
            valid = {j for j, value in zip(msg.name, msg.position) if math.isfinite(value)}
        for name, joints in groups.items():
            missing_joints[name].difference_update(valid)
            if valid.issuperset(joints):
                observed.add(name)
                confirmed.add(name)

    if groups:
        node.create_subscription(JointState, "/joint_states", receive, qos_profile_sensor_data)

    ready = False
    while True:
        missing = {name for name, client in clients.items() if not client.server_is_ready()}
        # Require another observation after the last server appears, even
        # when an earlier message arrived during discovery.
        if not ready or missing:
            confirmed.clear()
        ready = not missing
        remaining = deadline - time.monotonic()
        if remaining <= 0 or (ready and len(confirmed) == len(groups)):
            break
        rclpy.spin_once(node, timeout_sec=min(0.05, remaining))

    results = {}
    for name, joints in groups.items():
        if name in (observed if missing else confirmed):
            results[name] = None
        elif name in observed:
            target = " for " + ", ".join(joints) if joints and confirmed else ""
            results[name] = f"No new /joint_states data{target} after the action servers became ready"
        elif not observed:
            results[name] = "No messages received on /joint_states"
        elif missing_joints[name]:
            results[name] = "Missing positions on /joint_states for " + ", ".join(sorted(missing_joints[name]))
        else:
            results[name] = "No single /joint_states message covered " + ", ".join(joints)
    for name, (kind, port) in actions.items():
        results[name] = f"No {types[kind].__name__} server ready at {port}" if name in missing else None
    return results


if __name__ == "__main__":
    # Native diagnostics can write directly to stdout during ROS startup.
    output = os.fdopen(os.dup(sys.stdout.fileno()), "w")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node("openrua_preflight")
    try:
        results = observe(node, **json.loads(sys.argv[1]))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    with output:
        print(json.dumps(results), file=output)
