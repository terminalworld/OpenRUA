---
summary: Simulator files, the simulator images openrua build makes from them, GPU rendering
read_when:
  - openrua doctor says a robot image is missing or stale
  - You want to know what a simulator image holds, or how big it is
  - You want GPU rendering or a simulator of your own
---

# Simulators

For a maintained project, start with `openrua config set --robot panda --sim
robosuite`, then `openrua build`. Project copies of the selected declarations
and their build inputs live in `.openrua/configs/`. Edit those files for your own
scene and environment; their paths are saved in project settings. A local
simulator image name includes its build-input identity, so different project
recipes do not replace one another. After an upgrade, automatic session
setup can reuse a local build when the project inputs, bridge and ROS base
recipe still match. The original tag stays available. To prepare the new
version explicitly before running `up` or `exec`, use `openrua build`.


Three kinds of file describe a simulated robot, and they depend in one
direction only: a benchmark names a simulator, a simulator embodies
robots, a robot knows neither.

- `simulators/<engine>.yaml` (`openrua simulators`): the engine, its
  install (what its image is made of, and the ROS distro that goes
  with its Python), the native scene a session loads with no benchmark
  (`openrua --robot <robot> --sim <engine>`), and `robots:`, how the engine
  drives each robot type it embodies (controller, gains, joint-name
  map). The bundled `robosuite` embodies `panda` and loads its `Lift`
  scene; `maniskill` (SAPIEN 3, PhysX on the CPU, Vulkan rendering
  through lavapipe when there is no GPU) embodies `panda` and `widowx`
  and loads `PickCube-v1`; `robotwin` (RoboTwin's own harness on SAPIEN
  3) embodies its dual-arm `aloha-agilex` and has no native scene;
  `calvin` (calvin_env on PyBullet, CPU rendering) embodies `panda` for
  the CALVIN benchmark; `vlabench` (dm_control on MuJoCo) embodies
  `panda` as VLABench's `franka`.
- `benchmarks/<name>.yaml`: names its `robot:` and `simulator:` and
  brings its own world: `install:` (its own image contents and distro,
  over the simulator's) and `scenes:` (scene cameras, a default suite,
  and robot embodiments its assets add or adjust). LIBERO-PRO ships
  LIBERO's fork of robosuite 1.4 under Jazzy; CaP-Bench and RoboCasa365
  run on robosuite 1.5 under Humble; RoboCasa's assets bring the
  `panda-omron` body robosuite's own lack.

A simulated arm accepts a trajectory for any subset of its joints. Name
each joint once. Supply at least one point, with one finite position per
named joint in each point. The bridge aborts invalid goals before stepping
the simulator. Repeated timestamps from MoveIt are supported.

The robot type says how its gripper is addressed (`unit`, `open`,
`closed`, `max_effort`); the embodiment says what the bridge does with a
goal (`holds_partway`, `effort_honoured`): every bundled bridge reads a
goal as open or closed, whichever is nearer, and sets no force limit.
The gripper setting changes when the simulator runs the goal. Moves
already ahead of it in the queue use the previous setting.

Canceling a queued trajectory or gripper goal leaves the simulation
unchanged. For a running goal the bridge finishes the current control
tick, skips the remaining ticks and publishes the state it reached.
A gripper that has already started keeps its last open or closed
setting on later ticks. It cannot hold a partial opening.

Cameras named by a bare name are the bridge's own type, `openrua-sim`
(`configs/cameras/openrua-sim.yaml`), which says where their streams
are. A simulated machine's `machine.yaml` carries a `simulation:`
section (clock, camera rendering, trajectory tolerance, base command
policy) and the `notes:` the simulator, the embodiment and the benchmark
write about what the agent will meet; observations that hold only in
simulation go there, not into the generic workspace docs.

## Check the simulated gripper

For the robosuite Panda, the `GripperCommand` result reports the position
of one finger in metres. Compare it with `panda_right_finger_joint1` on
`/joint_states`. For example, an open request of 0.04 m might finish
at 0.0387 m. The bridge samples the joint when that command finishes.
A successful command alone cannot tell you whether the hand holds an object.

Other simulations need a `gripper.joint` that maps to a published joint
to report a position. Without one, the ROS message retains its default
zero. Use the joint states to check what moved.

For a managed project, run `openrua build` with the updated package and
start a new session. Standalone exports contain their own bridge code.
Export a fresh folder with `openrua init new-panda --robot panda --sim
robosuite --include-simulator` and compare `simulation/bridge/` before
bringing changes into an edited project. Rebuild with `python3 sim.py build`
while the simulation is down.

## The image

A simulated robot runs in one image that holds its whole environment:
the ROS 2 base (ROS, MoveIt, software rendering), the simulator
checkouts at their pinned commits with their patches applied, the
assets, a Python venv with the requirements lock and the checkouts
installed, and the ROS 2 bridge. What goes in is declared in the simulator
file (and a benchmark's `install:` over it, key by key): repositories
at pinned commits (`checkouts`, with submodules and a patch), the
`python` the image runs (3.12 goes with Jazzy, 3.10 with Humble), a
`requirements` lock, checkouts installed `editable`, and a `shell` tail
for what those cannot say (asset downloads). `openrua build` renders
that into a Dockerfile over the base image and builds it:

```bash
openrua build --bench libero_pro     # openrua-sim-libero_pro; --sim robosuite: the engine's own image
openrua build --all                  # every bundled benchmark
```

An image is named after the declaration it came from,
`openrua-sim-<name>`. A benchmark that writes no install key of its
own runs in its simulator's image (`capbench` in `openrua-sim-robosuite`,
`calvin` in `openrua-sim-calvin`); one that brings anything, a fork or
an asset download, gets its own. LIBERO, LIBERO-PRO, LIBERO-Plus
and LIBERO-Mem each install their fork as the `libero` package, so each
has an image of its own, and one loader serves them all
(`entry_point: libero`); RoboCerebra, also on a LIBERO fork, has a loader
of its own.

Inside the image the checkouts live under `/opt/openrua/simulators/`
(`{root}` in a shell tail) and the venv beside them at
`/opt/openrua/simulators/.venv` (`{venv}`); a file the shell needs from the declaration's own
directory, `<name>/` next to `<name>.yaml`, is copied in as `{here}`.
OpenRUA copies the targets of symbolic links under `{here}`, including
directories outside the project. Check what the links point to before
building or sharing the image. The copy skips `__pycache__`, `.venv*`
and `*.pyc`. Repair missing targets and directory loops before building.

Both managed images and standalone exports copy the bridge from the
OpenRUA installation that runs the build or export. This also works for
a local wheel containing changes that have yet to reach PyPI. Managed
images keep the `openrua-bridge` command. Run the main `openrua` CLI on
the host. Only the trial directory with its configuration, logs and
frames is mounted into the simulator.

Builds are large: the LIBERO family and ManiSkill a few GB each,
RoboTwin about 12 GB, VLABench about 9 GB, RoboCasa365 about 25 GB
with its kitchens. Docker's layer cache keeps a rebuild cheap when the
declaration has not changed, and the requirements layer is cached
across images (`uv`'s cache mount), so the second LIBERO fork builds
faster than the first. A download that breaks mid-way fails the build
loudly; rerun it.

Each image carries a label with the fingerprint of the Dockerfile and
files it was rendered from (`openrua.install_sha256`), the package
version and, from a checkout, the commit. `openrua doctor <robot>
--bench <benchmark>` renders the declaration again and compares: a
changed bridge, lock, patch or shell tail is reported as a stale image with
the build command that refreshes it. A trial's `provenance.json`
records the image's name and digest, which pins the simulator, its
patches and its assets in one number.

## Rendering

MuJoCo (robosuite, VLABench) renders through EGL; with no GPU it falls
back to llvmpipe (slow but correct, and what the reported runs used).
SAPIEN (ManiSkill, RoboTwin) renders through Vulkan, lavapipe without a
GPU, and CALVIN on the CPU. `install.gpus: true` (in the
simulator file or a benchmark's `install:`) injects the NVIDIA driver
when the host has nvidia-container-toolkit (under podman the same flag
resolves through CDI: `nvidia-ctk cdi generate` once, see
docs/podman.md).

## A simulator or benchmark of your own

A new benchmark on an existing engine is a benchmark file plus the
loader its `entry_point` names (how its scenes are built, reset and
scored, and what tasks each suite holds: a module exposing `LOADER`
with `create`, `init_state`, `reset`, `success`, `task_info` and
`tasks`, see [architecture.md](architecture.md); the test suite fails a
loader with a name missing, and `openrua benchmarks <name>` prints
what `tasks` returns). Bundled, the two live under
`openrua/configs/benchmarks/` and `openrua/robot/sim/bridge/environments/`;
yours sit side by side (`entry_point: ./my_bench.py`) and are passed
with `--bench ./my-bench.yaml`, and `openrua build --bench
./my-bench.yaml` makes `openrua-sim-my-bench` from its `install:`
(its lock, patches and `my-bench/` directory next to the yaml). A new
engine is a simulator file plus the engine module its `entry_point`
names: a module exposing `ENGINE`, a callable `ENGINE(env, cfg)` whose
result answers every name in `ENGINE_INTERFACE`
(`openrua/robot/sim/bridge/engines/__init__.py` lists them with their
units and conventions: joint addressing, poses, camera renders and
intrinsics, action assembly, FK). Bundled engines live under
`openrua/robot/sim/bridge/engines/` (`robosuite`, `maniskill`, `robotwin`,
`calvin`, `vlabench`); yours sits next to
your simulator file (`entry_point: ./my_engine.py`) and is passed with
`--sim ./my-sim.yaml`. A robot the engine's own assets lack is
declared under the benchmark's `scenes.robots`, as RoboCasa365 does
for `panda-omron`.
