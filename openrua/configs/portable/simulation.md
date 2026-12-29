# Panda in simulation

Open this directory on a Linux host with Python 3 and Docker Compose v2
with support for `up --wait`. You can use your own coding agent here.
The first build downloads ROS, robosuite and Python dependencies. Allow
several minutes and at least 15 GB of free disk space for the images.
Build caches may need additional space.

```sh
python3 sim.py build
python3 sim.py up
python3 sim.py run python3 tools/perception/check_cameras.py
python3 sim.py run python3 tools/perception/cam_snap.py agentview observations/first/color.png
python3 sim.py down
```

Open observations/first/color.png to see the table. You can also use
`robot0_eye_in_hand` for the wrist view. Choose a new file for each capture.

The simulator starts the Lift scene using simulation/scene.yaml. The camera
container shares its isolated network and mounts this directory at /project.
Use `python3 sim.py run` before any ROS command in this environment.
The ROS shell instructions below apply inside the container.

The scene stays up when you close your terminal. Check it with
`python3 sim.py status` and read startup errors with `python3 sim.py logs`.
Run `python3 sim.py down` before moving this folder or starting a fresh
scene. Rebuild after changing the bridge or dependencies.

If startup was interrupted, check status first. Use `up` again to wait for
the same simulator or `down` to remove a failed container. The project
name comes from the full directory path. If Docker reports a different
working directory or an unexpected service under that name, sim.py stops
and prints an inspection command. Leave other projects running.
