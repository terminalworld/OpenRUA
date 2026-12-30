# Test a camera program from the host

Your host shell can see the project files, but it may lack the ROS 2
installation or network settings of the simulation. In that case,
`openrua run` lets a host script execute a program inside a running sandbox.

Already [working inside the connected sandbox](first-task.md#1b-what-the-agent-gets)?
Run `ros2 topic list` or your Python program directly there. To have a
host agent organize experiments, see [Run independent trials](isolated-trials/README.md).

## Prepare a project

Use the [development checkout](../CONTRIBUTING.md) for these commands
until the next release. Follow the [Docker setup](../docs/install.md).
From a directory where `panda` does not exist, run

```sh
openrua init panda --robot panda --sim robosuite
cd panda
openrua build
```

The first build can take several minutes. It prepares the standard
images, which may include a coding agent CLI. You can skip model sign-in.

## Start once

Run these commands from the `panda` folder on the host. Confirm that you
trust the project when prompted.

```sh
openrua up --no-agent --detach --name desk
openrua ps --name desk --json
```

Look for `"status": "running"` and `"programs_only": true`. Use a fresh
name for each new session. Keep using that name for every command below.
The sandbox runs your programs without mounting a coding agent profile.

## Check the cameras and save a frame

From the same host directory, run the two project programs in the sandbox.

```sh
openrua run --name desk python3 tools/perception/check_cameras.py
openrua run --name desk python3 tools/perception/cam_snap.py agentview observations/table.png
```

Open `observations/table.png` in your editor. Try changing `agentview`
to `robot0_eye_in_hand` and the output to `observations/wrist.png`.
Both pictures stay in your project. To measure the point at the center
of the table image, [add the depth program](../docs/projects.md#add-programs-to-your-project)
before you stop the scene.

Here `python3` runs inside the sandbox in `/workspace`. The command
returns the program's output and exit status. Use `openrua exec` when you
want OpenRUA to launch a coding agent for a task instead.

## Finish

Closing your host terminal leaves the simulation running. Interrupting a terminal
command can also leave its program running. When you finish, release the
session and check that its status is `stopped`.

```sh
openrua down --name desk
openrua ps --name desk
```
