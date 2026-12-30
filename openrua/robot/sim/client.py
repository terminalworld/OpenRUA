"""The host end of the bridge's control line: one question, one answer.

The bridge process runs in the container with stdin/stdout piped to the
host. The runner asks on stdin (one JSON object per line) and reads the
answer on stdout; stderr streams into the trial's bridge.log. The pipe
is held by the parent alone: no network endpoint exists for the agent to
find, and when the parent exits the bridge sees EOF and shuts itself
down.
"""

from __future__ import annotations

import json
import os
import select
import subprocess
import sys
import threading
import time
import uuid

from openrua.robot.base import Handle
from openrua.robot.sim.down import down


class BridgeClient(Handle):
    def __init__(self, proc: subprocess.Popen, name: str, container_id: str):
        self.container_id = container_id
        self.name = name
        self.proc = proc
        # The watchdog probe thread and the main thread share one pipe;
        # write+read must be atomic or a stale probe could take the
        # final verdict.
        self._rpc_lock = threading.RLock()
        self._rx = b""
        self._cancelled = False

    def _read_line(self, deadline: float, note: str, cancelled=None) -> str:
        """One line via raw-fd reads (a TextIO buffer would hide bytes
        from select and fake a timeout)."""
        fd = self.proc.stdout.fileno()
        while b"\n" not in self._rx:
            if cancelled is not None and cancelled():
                raise InterruptedError('robot startup cancelled')
            remaining = deadline - time.time()
            if remaining <= 0:
                raise RuntimeError(f"bridge rpc timeout {note}")
            ready, _, _ = select.select([fd], [], [], min(.1, remaining) if cancelled else remaining)
            if not ready:
                continue
            chunk = os.read(fd, 65536)
            if not chunk:
                raise RuntimeError(f"bridge died mid-rpc {note}")
            self._rx += chunk
        line, _, self._rx = self._rx.partition(b"\n")
        return line.decode()

    def rpc(self, obj: dict, timeout_note: str = "", timeout_s: float = 900.0, *, cancelled=None) -> dict:
        """One request/response, serialized, bounded, id-matched: a late
        answer to an abandoned (timed-out) request is discarded instead
        of being taken for the next reply."""
        assert self.proc.stdin and self.proc.stdout
        rid = uuid.uuid4().hex[:12]
        deadline = time.time() + timeout_s
        note = f"{obj.get('cmd')} {timeout_note}"
        with self._rpc_lock:
            try:
                if cancelled is not None and cancelled():
                    raise InterruptedError('robot startup cancelled')
                self.proc.stdin.write(json.dumps({**obj, "id": rid}) + "\n")
                self.proc.stdin.flush()
                while True:
                    resp = json.loads(self._read_line(deadline, note, cancelled))
                    if resp.get("id") in (rid, None):
                        return resp
                    print(f"[rpc] drained stale answer (id {resp.get('id')}) "
                          f"while waiting for {note}", file=sys.stderr, flush=True)
            except InterruptedError:
                self._cancelled = True
                raise

    def try_cancel_motion(self, actions: list[str]) -> dict[str, bool] | None:
        # Never queue a stop behind e.g. a reset waiting on the sim thread.
        if not self._rpc_lock.acquire(blocking=False):
            return None
        try:
            reply = self.rpc({"cmd": "cancel_motion", "actions": actions}, timeout_s=12)
        except (RuntimeError, OSError, ValueError):
            # A request may already have reached the robot. Don't replay it
            # against a later goal after a lost answer.
            return dict.fromkeys(actions, False)
        finally:
            self._rpc_lock.release()
        if reply.get("error") == "KeyError: 'cancel_motion'":
            return None  # older images have no cancel_motion handler
        answered = reply.get("answered", {})
        return {action: answered.get(action, False) for action in actions}

    def wait_ready(self, timeout_s: float = 1800.0, *, cancelled=None) -> None:
        """The control line answers once the whole robot is up (env,
        graph and MoveIt). The bound is generous: concurrent software
        renders legitimately take minutes; it turns a dead boot into a
        clean error, not a speed limit."""
        try:
            if self.rpc({"cmd": "success"}, "boot", timeout_s=timeout_s, cancelled=cancelled).get("ok"):
                return
        except (RuntimeError, json.JSONDecodeError) as e:
            raise TimeoutError(f"bridge not ready: {e}") from e
        raise TimeoutError("bridge not ready: control line answered not-ok")

    def stopped(self) -> str | None:
        code = self.proc.poll()
        return None if code is None else f"the simulator exited with {code}"

    def shutdown(self) -> None:
        """Ask the bridge to stop; if it does not answer in seconds,
        remove the container."""
        if self._cancelled or self.proc.poll() is not None:
            # A booting bridge cannot answer shutdown until initialization ends.
            down(self.container_id)
            self.proc.wait(timeout=30)
            return
        try:
            self.rpc({"cmd": "shutdown"}, timeout_s=15.0)
            self.proc.wait(timeout=30)
        except Exception:  # noqa: BLE001
            down(self.container_id)
            self.proc.wait(timeout=30)
