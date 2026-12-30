# Take a picture from your editor

Keep your current conversation in Cursor or any coding agent that can run
terminal commands on the Docker host. Ask it to take a picture, open the
image in your editor, then change the program and try again in the same
scene. OpenRUA manages the simulation and ROS 2 environment. You keep
using the model you've already chosen in your editor.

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

Open the `panda` folder in your editor. Run these commands in its terminal
and confirm that you trust the project when prompted.

```sh
openrua up --no-agent --detach --name desk
openrua ps --name desk --json
```

Look for `"status": "running"` and `"programs_only": true`. Use a fresh
name for each new session. Keep using that name for every command below.
The sandbox runs your programs without mounting a coding agent profile.

## Ask your agent

> Use my running OpenRUA simulation named desk. Run the camera check
> below, then take a picture from agentview. Save it in observations.
> Leave the simulation running so we can try the wrist camera next.

Give your agent these commands or run them yourself from the project root.

```sh
openrua run --name desk -- python3 tools/perception/check_cameras.py --machine .openrua/runtime/machine.yaml
openrua run --name desk -- python3 tools/perception/cam_snap.py agentview observations/table.png --machine .openrua/runtime/machine.yaml
```

Open `observations/table.png` in your editor. Try changing `agentview`
to `robot0_eye_in_hand` and the output to `observations/wrist.png`.
Both pictures stay in your project. To measure the point at the center
of the table image, [add the depth program](../docs/projects.md#add-programs-to-your-project)
before you stop the scene.

Everything after `--` runs inside the sandbox in `/workspace`. The command
returns the program's output and exit status. Use `openrua exec` when you
want OpenRUA to launch a coding agent for a task instead.

## Finish

Closing your editor leaves the simulation running. Interrupting a terminal
command can also leave its program running. When you finish, release the
session and check that its status is `stopped`.

```sh
openrua down --name desk
openrua ps --name desk
```
