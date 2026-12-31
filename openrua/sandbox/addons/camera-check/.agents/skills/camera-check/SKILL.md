---
name: camera-check
description: Check which configured ROS 2 camera streams are delivering data, diagnose missing streams, or capture a requested view.
---

# Check the cameras

Work from the project root in a shell connected to the robot. Read the
project's camera notes and check the local programs before using them.
Leave drivers running as you found them.

1. Choose the manifest for this connection. In a managed session use
   `.openrua/runtime/machine.yaml`. In a separate ROS shell verify the
   saved topics in `.openrua/cameras.yaml` or the portable project's
   `machine.yaml` against `ros2 topic list --no-daemon`.
2. For named cameras, check all streams together. In a managed session run
   `python3 tools/perception/check_cameras.py --machine .openrua/runtime/machine.yaml --timeout 10`.
   In another shell substitute the verified file. If the scene supplies
   camera names at runtime, use the live topic list. A listed topic alone
   only confirms discovery. Report whether you actually received a message.
3. Report which topics delivered a message and which timed out. A stream
   check alone cannot tell you whether the picture is usable. Save an
   image only when the task calls for one. Inspect it before describing it.

For a missing stream or a requested picture, see the
[examples and troubleshooting guide](references/cameras.md).
