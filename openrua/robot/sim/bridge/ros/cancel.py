"""Cancel motion on the bridge's live ROS graph from the control thread."""

from __future__ import annotations

import time

from action_msgs.srv import CancelGoal


class MotionCanceler:
    def __init__(self, node):
        self._node = node
        self._clients = {}

    def __call__(self, request: dict) -> dict:
        # Only the control thread uses these clients. ROS spins separately.
        # A sim-thread job here would wait behind the move we need to stop.
        waiting = dict.fromkeys(request["actions"])
        answered = dict.fromkeys(waiting, False)
        deadline = time.monotonic() + 10
        while waiting and time.monotonic() < deadline:
            for action, future in list(waiting.items()):
                try:
                    if action not in self._clients:
                        self._clients[action] = self._node.create_client(
                            CancelGoal, action + "/_action/cancel_goal")
                    client = self._clients[action]
                    if future is None:
                        if client.service_is_ready():
                            waiting[action] = client.call_async(CancelGoal.Request())
                    elif future.done():
                        answered[action] = future.result() is not None
                        del waiting[action]
                except Exception:  # noqa: BLE001; one unavailable port must not stop the rest
                    del waiting[action]
            if waiting:
                time.sleep(0.01)
        for future in waiting.values():
            if future is not None:
                future.cancel()
        return {"answered": answered}
