# Connecting this robot to OpenRUA

This folder becomes the robot's adaptation: the files OpenRUA brings the
robot up from and describes it to an agent with. A person is at the
robot. They do what only a person can (power, brakes, the vendor's web
interface, the emergency stop, cables, `sudo` on this computer).
Command approval follows the agent's permission settings. Ask the person
for the specific physical or host-side action you need them to take.

## What this terminal reaches

- The coding project at `/workspace`, also mounted at its host path for driver builds.
  `docker run -v` takes host paths, so a mount names that one.
- The host's docker: images built and containers run here are the
  host's. Drivers run in containers, on the host network, so the robot's
  controller and its ROS 2 graph are reachable from here.
- The host's devices, read-only, under `/host/dev` (serial adapters under
  `/host/dev/serial/by-id`, cameras as `/host/dev/video*`); a driver
  container is given the device it needs with `--device`.
- No `sudo` on the host. A change there (a group, a real-time limit, a
  network setting) is a command for the person to run, followed by a new
  login where the change needs one.

Reference: `/openrua-connect/robot-schema.json` is the schema of
`robot.yaml` (every key with its meaning); `/openrua-connect/examples/`
holds robot types OpenRUA ships, for the facts an arm's entry carries.

## The files

| File | Holds |
|---|---|
| `robot.yaml` | how the drivers start and stop (`backend`), and what the machine is: arms, joints, ports, frames, gripper, cameras, notes |
| `driver/` | the drivers' Dockerfiles and the launch script `backend.launch` runs |
| `cameras/` | one camera type per camera model; `robot.yaml` names them by path |

`robot.draft.yaml` (written by `check.py probe`) is the live graph read
into the same format: a starting point for `robot.yaml`'s machine facts.

## Start with the existing project

Read the project's adaptation files and connection notes first. Reuse the
existing driver images, launch scripts and startup checks where they match
the current robot. Inspect any supplied adaptation before replacing files
or choosing new drivers. Use Git or native archive tools when moving files
so executable permissions are preserved.

Check what is available on this computer and what has changed since the
recorded setup. Continue the work you can do independently. Ask the person
only for facts you cannot establish and need for the next step, or for a
specific action such as connecting power or enabling controller access.

## Steps

Each step is done when its check passes: `python3 /openrua-connect/check.py <step>`.
OpenRUA runs the check on the host and prints the result; the full output
is in the project's `.openrua/connect/<session>/<step>.log`.

1. **This computer** (`host`): docker, disk space, the real-time limit,
   the devices present. What fails comes with the command that fixes it.
2. **What the robot is**: the arm's make, model and controller or
   firmware version, the gripper, the cameras and their serial numbers.
   Read these from the existing project, accessible controller information
   and attached devices. The firmware version decides which driver release
   talks to it; resolve missing or conflicting facts before relying on them.
3. **Drivers** (`drivers`): reuse the project's drivers when they match
   the identified hardware and firmware. For a missing or incompatible
   driver, use the vendor's or community's ROS 2 driver in a matching
   version, built as an image from `driver/` and named under
   `backend.build`. For newly added or changed components, start each part
   on its own and only read its data (joint states, images, the gripper's
   state) before combining them.
   Build names resolve to content-addressed tags. Pass the resolved image
   into a host launch script explicitly, for example
   `launch: python3 driver/up.py --image {images[driver]}` with
   `build: {driver: driver}`; let the script accept `--image` rather than
   hard-code the build name. If `backend.image` names a build, OpenRUA
   resolves it to the same tag.
4. **Together** (`probe`, then `config`): one command (`backend.launch`)
   starts every driver and stops them all on SIGINT, releasing the arm
   first if its driver needs that; names that collide between drivers are
   namespaced apart. For script-owned containers that can be stopped
   after the launcher exits, pass `--label {run_label}` to the script
   and forward it to each owned `docker run`. This lets a user recover
   them after a crash. Never label shared services. Set the driver's ROS distro, discovery settings and
   sandbox dependencies in `backend` first. With the robot up, `probe`
   reads that connection using its sandbox image into `robot.draft.yaml`.
   Other robot facts and camera files may still be incomplete. A successful
   probe means a draft was saved, not that the intended robot was verified.
   Review the observed model and interfaces before `robot.yaml` takes its facts from there,
   plus what the graph cannot say (which end of the gripper's travel is
   open, what each camera is and where it is mounted, notes on how the
   robot behaves), and `backend.startup_checks`: what has to be true
   before the robot can start (its controller answers, each device is
   plugged in), each a command run on this computer with what a person
   does when it fails. OpenRUA runs them before every start. `config`
   passes when it loads with no TODO left.

   Record how the controller treats one timed position endpoint. For a
   verified interpolating controller, set `single_point` under `machine.arm`
   or each applicable `machine.arms` entry. Verify `interpolates`,
   `max_delta_rad`, `max_mean_speed_rad_s` and `goal_tolerance_rad` against
   the actual controller and project limits. If unknown or unsuitable,
   leave the block out and document the project's native motion program.
   Recheck these facts when the controller changes.
5. **The robot from its config** (`robot`): OpenRUA builds what is
   missing, starts the robot from `robot.yaml` twice, stopping it in
   between, and checks the live graph against what `robot.yaml`
   declares. Starting it twice is what shows that stopping leaves the
   robot ready to start again. The robot moves during this check only if
   the launch command moves it.
6. **First motion** (`done`, then in the robot's own terminal): `done`
   passes when every check above has passed; the session then moves to
   the robot's own terminal (no docker there) and the conversation goes
   on. With the person's word that the emergency stop is at hand, the
   gripper opens and closes once and one joint moves a few degrees.

Only robots with a ROS 2 driver are in scope.
