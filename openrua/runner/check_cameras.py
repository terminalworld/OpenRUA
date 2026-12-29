"""Check every named camera stream on a running ROS 2 graph without saving images."""

import argparse
from functools import partial
import json
import math
import os
from pathlib import Path
import sys
import time


def observe(node, cameras, timeout):
    """Wait for one new message per topic under one monotonic deadline."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    started = time.monotonic()
    waiting = {(kind == 'info', topic) for streams in cameras.values()
               for kind, topic in streams.items()}
    received = {}

    def arrive(key, message):
        elapsed = time.monotonic() - started
        if elapsed > timeout:
            return
        received[key] = elapsed
        waiting.discard(key)

    subscriptions = {}
    for info, topic in sorted(waiting):
        key = info, topic
        subscriptions[key] = node.create_subscription(
            CameraInfo if info else Image, topic, partial(arrive, key),
            qos_profile_sensor_data, raw=True)
    while waiting:
        remaining = timeout - (time.monotonic() - started)
        if remaining <= 0:
            break
        rclpy.spin_once(node, timeout_sec=remaining)
        for key in received.keys() & subscriptions.keys():
            node.destroy_subscription(subscriptions.pop(key))
    return {name: {topic: received.get((kind == 'info', topic))
                   for kind, topic in streams.items()}
            for name, streams in cameras.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--machine', type=Path, help='path to the machine manifest')
    parser.add_argument('--timeout', type=float, default=10, help='seconds shared by all streams')
    parser.add_argument('--report', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be positive and finite')
    if args.report:
        cameras = json.loads(args.report)
        # Keep native middleware messages out of the single JSON line.
        output = os.fdopen(os.dup(sys.stdout.fileno()), 'w')
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    else:
        import yaml
        path = args.machine or Path(__file__).resolve().parents[2] / 'machine.yaml'
        sensors = yaml.safe_load(path.read_text())['sensors']
        cameras = {s['name']: {k: s[k] for k in ('color', 'depth', 'info') if s.get(k)}
                   for s in sensors if s['kind'] == 'camera'}
    if not cameras or not all(cameras.values()):
        parser.error('Expected named camera topics. For scene cameras use ros2 topic list --no-daemon.')
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node('camera_check')
    try:
        result = observe(node, cameras, args.timeout)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    failed = {}
    for name, topics in result.items():
        missing = [topic for topic, elapsed in topics.items() if elapsed is None]
        failed[name] = (f"{name} received no data within {args.timeout:g}s on " + ', '.join(missing)
                        if missing else None)
    if args.report:
        with output:
            print(json.dumps(failed), file=output)
        return 0
    for name, topics in result.items():
        print(name)
        for topic, elapsed in topics.items():
            status = f'received in {elapsed:.2f}s' if elapsed is not None else f'timed out after {args.timeout:g}s'
            print(f'  {topic}  {status}')
    return int(any(failed.values()))


if __name__ == '__main__':
    raise SystemExit(main())
