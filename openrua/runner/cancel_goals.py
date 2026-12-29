"""Run inside the sandbox. Request cancellation on every declared motion port."""

import json
import sys
import time


def cancel(node, actions, timeout):
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from action_msgs.srv import CancelGoal
    from rclpy.qos import QoSProfile, DurabilityPolicy

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    states = {}
    clients = {}
    replies = dict.fromkeys(actions, "unknown")
    pending = dict.fromkeys(actions)
    targets = {}

    def observe(action, msg):
        for item in msg.status_list:
            states[action, bytes(item.goal_info.goal_id.uuid)] = item.status

    deadline = time.monotonic() + timeout
    for action in actions:
        try:
            node.create_subscription(GoalStatusArray, action + "/_action/status",
                                     lambda msg, a=action: observe(a, msg), qos)
            clients[action] = node.create_client(CancelGoal, action + "/_action/cancel_goal")
        except Exception:
            del pending[action]
    while (pending or targets) and time.monotonic() < deadline:
        for action, future in list(pending.items()):
            try:
                if future is None:
                    if clients[action].service_is_ready():
                        pending[action] = clients[action].call_async(CancelGoal.Request())
                elif future.done():
                    response = future.result()
                    del pending[action]
                    if response.return_code != CancelGoal.Response.ERROR_NONE:
                        replies[action] = f"refused (code {response.return_code})"
                    elif response.goals_canceling:
                        replies[action] = "accepted"
                        targets[action] = [bytes(g.goal_id.uuid) for g in response.goals_canceling]
                    else:
                        replies[action] = "no matching goals"
            except Exception:
                pending.pop(action, None)
        for action, ids in list(targets.items()):
            statuses = [states.get((action, key)) for key in ids]
            if all(s == GoalStatus.STATUS_CANCELED for s in statuses):
                replies[action] = "canceled"
                del targets[action]
        if pending or targets:
            rclpy.spin_once(node, timeout_sec=.05)
    return replies


if __name__ == "__main__":
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node("openrua_cancel")
    print(json.dumps(cancel(node, sys.argv[2:], float(sys.argv[1]))))
    node.destroy_node()
    rclpy.shutdown()
