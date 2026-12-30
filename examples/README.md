# What would you like to do with your robot?

**[See the same cube through two cameras](first-view.md)**

Find the red cube in both pictures. In the wrist view, the gripper is
right in front of you. Capture both images yourself, then open the project
in your favorite coding agent. You can take the pictures without a robot,
a model login or a copy of this repository.

| Table camera | Wrist camera |
|:---:|:---:|
| [![A red cube on the table in front of the Panda](../docs/media/panda-table.png)](first-view.md) | [![The same cube between the fingertips in the wrist camera's field of view](../docs/media/panda-wrist.png)](first-view.md) |

## Start with a robot

* [Talk to a robot in simulation](shared-session.md). Ask what it sees, inspect
  saved images in the browser and reconnect to the same conversation.
* [Connect your own robot](../docs/connect.md). Work with your agent to identify
  hardware, prepare drivers and save startup checks. If your ROS 2 drivers
  are already running, [start from the live graph](real-robot.md).
  Verify the setup on your hardware before requesting motion.

## Work with your coding agent

* [Use ROS 2 directly in the sandbox](first-task.md#1b-what-the-agent-gets).
  Your agent can run `ros2 topic list` and project programs in its own shell.
* [Stay in your editor](first-view.md). Open the
  simulation folder in your current agent and ask it to capture a new view.
* [Open your agent's own terminal](first-task.md#1a-the-agents-own-terminal).
  Use `openrua agent` to start a terminal in a prepared sandbox. Keep the
  scene running if you want to come back to it.

## Grow your project

* [Give the next agent a camera check](panda-observation/README.md).
  Measure depth near the center of one image. Reuse the same program on
  the wrist camera in a fresh conversation.
* [Keep a method as a skill](../docs/skills.md). Save the steps and the
  evidence that tell a future agent when to use your program.
* [Share camera tools with a teammate](../docs/projects.md#take-camera-tools-to-another-computer).
  Give them a folder they can run in their own ROS 2 environment.

## Run experiments

* [Record one task](first-task.md#1-one-command). Ask an agent to open a
  drawer in simulation with `openrua exec`. Inspect the commands and the
  benchmark's verdict.
* [Ask your coding agent to run independent trials](isolated-trials/README.md).
  Have Claude Code or Codex on the host use the experiment script to give
  each task a fresh directory, then compare results and check cleanup.
* [Test a camera program from the host](managed-programs.md). Run a script
  in a simulation sandbox when your host shell lacks its ROS 2 environment.
* [Make a video](../docs/running-experiments.md#making-a-demo-video).
  Replay the terminal alongside the camera recording.

[Installation](../docs/install.md) · [All guides and references](../docs/README.md)
