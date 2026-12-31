---
summary: Hand the simulated Panda's coding agent a task, as a recorded run or in its own terminal, and watch what it does
read_when:
  - You have installed OpenRUA and want to see it work once
  - You want to know what the agent actually sees and types
---

# First task in simulation

This walkthrough gives a simulated Franka Panda's coding agent a task in two
ways: with `openrua exec`, where the agent works on its own and the run is
recorded, and in the agent's original terminal (`openrua up`, then
`openrua agent`). For OpenRUA's own TUI or browser, follow
[Your first shared robot session](shared-session.md) instead.

[Install](../docs/install.md) first; prepare the LIBERO-PRO simulator, the
sandbox for your selected agent and, for `exec`, the proxy
(`openrua build proxy`). Check them with
`openrua doctor panda --bench libero_pro`. Initial image builds take additional
time and download the simulator dependencies and assets.

Check `openrua agents` for the modes your agent offers. **Batch tasks**
runs the recorded example below. **Native terminal** lets you work in
the agent’s own interface. You can use either mode independently.

## 1. One command

```bash
openrua exec panda --bench libero_pro
```

The robot container boots its scene and MoveIt (about a minute), the
sandbox mounts your current project at `/workspace`, and the agent gets the
scene's task, "open the bottom drawer of the cabinet", the way `codex exec`
or `claude -p` take one: it works on its own until it is done or its wall
clock (`--wall-clock-min`) ends, and then the robot powers off. The
benchmark's own predicate judges success. The agent reaches only its model
service unless `--internet open` says otherwise. The run is recorded under
`.openrua/runs/exec-<UTC time>/trials/libero_goal_task-0/seed0/`: the
transcript, `commands.sh`, `result.json` and `provenance.json`. Project files
remain in your directory. First use asks you to trust it; unattended first use
requires `--trust-workspace` ([robot projects](../docs/projects.md)).

The rest of this page opens the agent's original terminal on the same scene.

## 1a. The agent's own terminal

```bash
openrua agent "open the bottom drawer of the cabinet" --robot panda --sim robosuite --bench libero_pro
```

With no robot up, this starts one first (the saved robot, or the one
`--robot`, `--sim` and `--bench` name), showing its progress, then opens the
agent: Claude Code by default, `openrua agent codex` for Codex. When the agent
exits it asks whether to turn the robot off; kept running, `openrua agent`
opens the agent on it again, and `openrua down --name <name>` turns it off
later. When starting a new session, use `--task-suite` and `--task-id` to
pick a different scene. If no benchmark is selected on the command line or in
saved defaults, robosuite loads its native `Lift` scene, a table and a cube.

To continue in another agent, exit the first terminal and keep the session
running. For example, after Claude Code saves a program, you can
[open the same scene in Codex](../docs/projects.md#switch-agents-without-restarting-the-robot)
with `openrua agent --switch codex`.

To keep the robot up under your own control across several agent visits,
bring it up in one terminal:

```bash
openrua up panda --sim robosuite --bench libero_pro
```

The command stays in the foreground:

```
[up] robot     panda: Franka Emika Panda, simulated by robosuite (ROS 2 jazzy)
[up] scene     libero_pro / libero_goal_task #0: "open the bottom drawer of the cabinet"
[up] agent     claude-code (claude-opus-5)
[up] sandbox   openrua-sandbox, on the robot's ROS 2 graph

     openrua agent --name openrua            # your coding agent, on the robot
     docker exec -it -u robot -w /workspace openrua-sandbox bash   # or you

     Ctrl-C here powers the robot off and keeps the workspace.
```

`--task-suite` and `--task-id` pick another scene from the benchmark;
`--init-state` another initial layout of the same scene. Then run
`openrua agent` in a second terminal: it opens on the robot that is up.

## 1b. What the agent gets

`openrua agent` opens the agent inside the sandbox, as user `robot` in
`/workspace`. Enter the task sentence in the terminal. If the CLI accepts
an opening message, you can also pass one to `openrua agent`. The agent reaches the
internet as it does on your machine; `openrua up --internet model-only`
limits it to its model service, through the proxy image `openrua build proxy`
makes ([what the agent can reach](../docs/install.md#what-the-agent-can-reach)).
This is the agent's own interface, so its Esc stops the agent only: a motion
it already sent runs on. OpenRUA's terminal and browser also cancel the arm's
motion on Esc; on a real robot, keep the emergency stop at hand here.

Once connected, the agent can use ROS 2 directly in its sandbox shell.
For example, it can inspect the graph and run a project program.

```sh
ros2 topic list
python3 tools/perception/check_cameras.py
```

The second command assumes the project has the camera tools and named
cameras. Check the project copy's `--help`. For a program that takes a
machine file, pass `--machine .openrua/runtime/machine.yaml` to select this
connection. If you want an agent on the host to organize several experiments,
see [Run independent trials](isolated-trials/README.md).

## 2. What the agent sees

`exec`, `openrua`, `up` and `agent` mount your persistent project at
`/workspace`, with current robot materials mounted read-only under
`.openrua/runtime/`. Existing code and instructions are kept. A benchmark trial instead starts
with a fresh workspace containing the robot materials:

```
/workspace
  AGENTS.md            points any agent at README.md and machine.yaml
  README.md            start here: the map of the docs, a 30-second start
  machine.yaml         this robot's facts: joints, limits, frames, ports, cameras
  docs/
    10-machine.md      the robot and its ROS 2 graph
    20-perception.md   cameras, depth, pixel to world
    30-action.md       trajectories, the gripper, MoveIt, servoing
    40-patterns.md     how a task usually goes
  tools/
    perception/        cam_snap.py, px2world.py
    action/            fjt_send.py, gripper_cmd.py, ik_move.py, base_goto.py
```

`machine.yaml` is generated from the resolved robot configuration. The agent
can inspect the live graph to discover available interfaces. Recorded runs
(`exec`, `bench`) also run preflight checks before the agent starts; `up` does
not perform that trial-level validation. The tools are ordinary `rclpy` scripts the agent may read, copy or
ignore.

In a project, start with its README and programs in `tools/`. Read
`.openrua/runtime/machine.yaml` for the current connection. See
[workspace addons](../docs/projects.md#personalize-your-workspace).

## 3. What a session looks like

These commands come from a recorded Codex run with the fresh workspace
shown above. Its `machine.yaml` lives at the workspace root.

```bash
sed -n '1,240p' README.md && sed -n '1,260p' machine.yaml
sed -n '1,260p' docs/10-machine.md && sed -n '1,320p' docs/20-perception.md
ros2 topic list && ros2 action list && ros2 service list && ros2 node list
timeout 12s ros2 topic echo /joint_states --once
python3 tools/perception/cam_snap.py agentview /workspace/agentview.png
python3 tools/perception/cam_snap.py robot0_eye_in_hand /workspace/robot0_eye_in_hand.png
```

From there it is ROS 2: a pixel-to-world lookup, an IK move or a
`FollowJointTrajectory` goal, a `GripperCommand`, another snapshot to
check. To watch from the outside while the robot is up, open a shell in the
same sandbox:

```bash
docker exec -it -u robot -w /workspace openrua-sandbox bash
ros2 topic echo /joint_states --once
```

## 4. Stop

An `exec` run stops by itself; its record stays under `.openrua/runs/` and
its project files remain in the working directory.

A robot `openrua agent` started goes off when you answer yes as the agent
exits (or later with `openrua down --name <name>`); `Ctrl-C` in the terminal
of `up` powers its robot off. Either way both containers are removed, and the
project directory retains the agent's code, snapshots and notes. Conversation
records and native profiles remain under `~/.openrua/sandboxes/<name>/`.

## Next

- [your-own-robot.md](../docs/your-own-robot.md): the same flow on your
  robot, from a profile drafted off its live graph.
- [running-experiments.md](../docs/running-experiments.md): what a recorded
  run holds, and `openrua bench`, which runs a benchmark's task set, one
  trial per task and seed, with the benchmark's own predicate deciding
  success.
