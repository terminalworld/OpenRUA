# See the same cube through two cameras

A simulated Panda is looking at a red cube. Can you see what changes when
you switch from the table camera to the camera on its wrist?

| Table camera | Wrist camera |
|:---:|:---:|
| ![Table, cube and robot base](../docs/media/panda-table.png) | ![Closer view of the cube with the gripper at the bottom](../docs/media/panda-wrist.png) |

Take the first picture in a terminal. For the second picture, you can
use the same command with a different camera or ask your coding agent.

## Start the simulation

Use Linux, Python 3.10 or newer and Docker Compose v2 with `up --wait`.
Allow at least 15 GB for images plus space for the build cache. See
[installation](../docs/install.md) for Docker setup. You can skip agent
sign-in for this walkthrough.

With [OpenRUA installed](../docs/install.md#the-package) (0.37.0 or later),
start in a directory where `panda` does not already exist.

```sh
openrua init panda --robot panda --sim robosuite --include-simulator
cd panda
python3 sim.py build
python3 sim.py up
```

The first build downloads ROS 2 and the simulator and can take several
minutes. The project now contains the simulator recipe, a launcher called
`sim.py` and two camera tools. The scene stays up even if you close the
terminal. [Stop it](#stop-the-simulation) when you finish.

## Take the first picture

```sh
python3 sim.py run python3 tools/perception/check_cameras.py
python3 sim.py run python3 tools/perception/cam_snap.py agentview observations/table.png
```

The check lists `agentview` and `robot0_eye_in_hand`. Look for a delivery
time beside each color, depth and camera info topic. Open
`observations/table.png` in your editor. You should see the table, the cube
and part of the robot. The cube's position can vary.

If a stream times out, run `python3 sim.py status` and `python3 sim.py logs`
in this folder. Once the simulator is healthy, repeat the check. If you
leave the walkthrough here, stop the simulation below.

## Take the wrist picture

Choose one of the following ways to save `observations/wrist.png`.

**With your current coding agent.** Open the same `panda` folder in your
editor or terminal. If your agent can run Docker on this machine, try
this in your existing conversation with Codex or Claude Code.

> Look at observations/table.png. Use the running simulation and the camera
> tools in this project to save a fresh wrist view as observations/wrist.png.
> Compare the two images. What can you see from the wrist that you couldn't
> see from the table? Leave the arm still and the simulation running.

Your agent can read the generated `README.md` and run project commands
through `sim.py`. This uses the simulator you started above.

**From your terminal.** Run this command in `panda/`.

```sh
python3 sim.py run python3 tools/perception/cam_snap.py robot0_eye_in_hand observations/wrist.png
```

Compare the two files in `observations/`. Look for the tips of the gripper
at the bottom of the wrist view. The camera changed while the arm stayed
still. Use a fresh filename if you take another picture.

## Stop the simulation

```sh
python3 sim.py down
python3 sim.py status
```

The simulator should disappear from the status list. The images and tools
stay in `panda/`. Next time, `python3 sim.py up` starts a fresh scene.

## Keep building

* [Measure depth and hand the program to another agent](panda-observation/README.md).
  You can use the folder you just created.
* [Start a shared conversation](shared-session.md) if you want OpenRUA to
  manage the session and show the camera in your browser.
* [Browse all examples](README.md).
