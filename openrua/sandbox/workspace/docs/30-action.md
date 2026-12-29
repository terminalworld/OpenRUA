# 30. Action

Ways to move, coarse to fine, keyed by actuator `kind` in `machine.yaml`
(`actuators` list; a dual-arm machine simply has two `joint_trajectory`
entries; check what THIS machine has). Every section: what → port →
CLI → rclpy → tool → notes.

## A. Joint trajectory (kind `joint_trajectory` (the workhorse))

- **What**: track a joint-space trajectory; the primary way to move.
- **Port**: `machine.yaml → actuators[kind=joint_trajectory]` gives the
  action name, the joint names (in order) and their limits.
- **Tool**: `python3 tools/action/fjt_send.py <p1,...,pN> <seconds> [--arm LABEL]`
  sends one timed endpoint. Exit zero requires controller success and a
  fresh joint measurement within the declared tolerance. If the result is
  uncertain, check current state before trying again.
- **Hardware**: use the project's verified motion program. Direct endpoints
  require `single_point` on the selected arm in robot.yaml. A controller
  with interpolation disabled can hold still until the deadline and then
  jump to the endpoint. Never enable this tool by guessing settings.
  Endpoint and mean speed checks cannot establish peak speed, acceleration,
  clearance or collision freedom.
- **rclpy**: `ActionClient` (`control_msgs/action/FollowJointTrajectory`)
  sending a trajectory whose points have `positions` (one per joint,
  manifest order) and `time_from_start`. The controller determines how
  motion between points is generated.
- **CLI**: possible via `ros2 action send_goal`, but the YAML is
  unwieldy; prefer the tool/rclpy.
- **Notes**:
  - give large moves several seconds; a too-short duration can
    overshoot or trip the robot's own limits (machine.yaml notes say
    what this machine needs);
  - action result returning ≠ target reached exactly; re-read the
    joint state and compare;
  - nonzero `error_code` = tracking problem (see 40-patterns.md).

## B. Cartesian servo (kind `cartesian_twist`)

- **What**: stream end-effector velocities for small precise motion.
- **Port**: `machine.yaml → actuators[kind=cartesian_twist]`; topic,
  and the `frame` to stamp commands with (linear is m/s).
- **CLI**: `ros2 topic pub --rate 20 <port> geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: <frame>}, twist: {linear: {z: -0.05}}}"`;
  Ctrl-C to stop the stream.
- **rclpy** (publish in a loop, then re-check sensors):
  ```python
  import rclpy, yaml
  from geometry_msgs.msg import TwistStamped
  tw = next(a for a in yaml.safe_load(open("machine.yaml"))["actuators"]
            if a["kind"] == "cartesian_twist")
  rclpy.init(); node = rclpy.create_node("nudge")
  pub = node.create_publisher(TwistStamped, tw["port"], 10)
  msg = TwistStamped(); msg.header.frame_id = tw["frame"]
  msg.twist.linear.z = -0.05                 # 5 cm/s downward
  for _ in range(20):                        # ~1 s of motion
      pub.publish(msg); rclpy.spin_once(node, timeout_sec=0.05)
  ```
- **Notes**: burst → sense → correct beats one long blind stream.

## C. Gripper (kind `gripper`)

- **What**: open/close the fingers. The manifest entry carries this
  gripper's facts (`unit`, `open`, `closed`, `max_effort`,
  `holds_partway`, `effort_honoured`, and the reporting `joint` when
  declared), each with its definition written on the line.
- **Port**: `machine.yaml → actuators[kind=gripper]`
  (`control_msgs/action/GripperCommand`).
- **Tool**: `python3 tools/action/gripper_cmd.py <open|closed|position> [--arm LABEL]`
  exits nonzero if the action is canceled, aborted or has no result.
  A stall alone does not change the exit status.
- **CLI** (fill `<port>`, a position between `open` and `closed`, and
  `max_effort` from the manifest entry):
  `ros2 action send_goal <port> control_msgs/action/GripperCommand \
  "{command: {position: <p>, max_effort: <n>}}"`
- **Notes**: the gripper may close in either direction: which way is
  closed follows from the entry's `open` and `closed`, never from the
  sign of a number. After closing on something, the reported position
  stops short of `closed`; that gap is your grasp evidence. A controller
  that stops on an object may report the goal as stalled, or even as
  aborted, while it holds the object: read the position and look before
  calling it a failure.

## D. Mobile base (kind `base_twist` (only on mobile machines))

- **What**: drive the base with body-frame velocities. Absent from the
  manifest = this machine's base is fixed; skip this section.
- **Port**: `machine.yaml → actuators[kind=base_twist]`; plain
  `geometry_msgs/msg/Twist` (`/cmd_vel` convention): `linear.x` forward,
  `linear.y` left (holonomic bases only; check `type`), `angular.z`
  counter-clockwise yaw.
- **Tool**: `python3 tools/action/base_goto.py <x> <y> [yaw]`;
  closed-loop on odometry; exits with the last pose as fact on
  stall.
- **CLI**: `ros2 topic pub --rate 10 <port> geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}}"`; Ctrl-C to stop.
- **Semantics**: how long one message drives the base, and what
  happens to messages that arrive faster than it applies them, is this
  machine's fact (`simulation.base_command` on a simulated machine,
  otherwise its notes). Pace yourself by odometry feedback, not by
  message count or wall time.
- **Notes**:
  - closed-loop is the only reliable pattern: publish a short burst →
    read odometry (20-perception A4) → correct → repeat;
  - drive and arm motion are separate commands; position the base
    first, then work the arm;
  - operational norm for go-to/docking jobs: park the base directly in
    front of the target, within arm's reach (close enough to work on it
    without re-driving), squarely facing it. "Near" is not parked.

## E. Planning (MoveIt): `machine.yaml → planning`

- **What**: collision-aware planning and IK when raw trajectories are
  not enough (present when `planning.moveit` is true).
- **Ports**: `planning.move_action` (plan+execute,
  `moveit_msgs/action/MoveGroup`, group `planning.group`);
  `planning.ik_service` (`moveit_msgs/srv/GetPositionIK`); Cartesian
  pose → joint positions.
- **Tool**: `python3 tools/action/ik_move.py <x> <y> <z> <qx> <qy> <qz>
  <qw> [seconds] [--at tcp]`; IK then trajectory, loud on failure.
- **Pattern**: IK for the target pose, then A (trajectory) to go there;
  or `move_action` end-to-end when obstacles matter.
- **Notes**: check the returned `error_code` (1 = success); see
  "Planning facts" below.

## Actuation facts

- What a gripper does with a commanded position is its own fact, not
  a general rule: read `holds_partway` and `effort_honoured` on the
  manifest's gripper entry.
- A goal that fails tells you the controller gave up, not why: read
  the joint state, and the machine's notes, before sending it again.

## Planning facts (MoveIt)

- IK and FK work in `planning.planning_frame`: give poses in that frame.
- The planning scene starts empty: no world collision objects exist
  until you publish them, so MoveIt does not know about the table or
  anything on it.
- IK can fail silently (no error, no motion) and non-monotonically
  (nearby poses flip feasibility). Seed requests with the current
  configuration. The solution can still be far from that seed. Inspect
  the joint change and plan a path when direct execution is unsuitable.
- This machine's own planner observations are under `notes.planning`
  in machine.yaml.
