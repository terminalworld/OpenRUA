---
summary: Every key of the robot profiles, benchmark configs, agent manifests and the defaults file
read_when:
  - You are writing a robot profile, a benchmark config or an agent manifest
  - A config error names a key and you want its meaning and allowed values
---

# Configuration

Generated from the schema by `scripts/render_docs.py`; edit the
`Field(description=...)` in `openrua/config/schema.py`, not this page.
Unknown keys are errors everywhere. `openrua config schema` prints the
same information as JSON Schema.

## Files

| file | schema |
|---|---|
| `robots/<type>.yaml (bundled, or a file of your own by its path): a robot type` | [RobotType](#robottype) |
| `a particular robot, type: + machine: (openrua connect writes robot.yaml in the project)` | [RobotInstance](#robotinstance) |
| `simulators/<engine>.yaml (bundled, or a file of your own by its path)` | [SimulatorProfile](#simulatorprofile) |
| `benchmarks/<name>.yaml (bundled, or a file of your own by its path)` | [Benchmark](#benchmark) |
| `~/.openrua/config.yaml and the package's configs/config.yaml` | [UserConfig](#userconfig) |
| `agents/<name>.yaml (bundled, or a file of your own by its path)` | [AgentManifest](#agentmanifest) |
| `<trial>/config.yaml, the resolved view every party reads` | [ResolvedConfig](#resolvedconfig) |

## RobotType

A robots/<type>.yaml: what is true of this robot wherever it runs. No cameras, no backend, no scene: those come from the simulator or the benchmark that embodies it.

| key | type | default | meaning |
|---|---|---|---|
| `robot` | [RobotFacts](#robotfacts) | **required** | model and description |
| `frames` | [Frames](#frames) \| null | None | world, base and hand frames |
| `arm` | [Arm](#arm) \| null | None | the arm (single-arm robots) |
| `arms` | list[[ArmSpec](#armspec)] \| null | None | the arms (multi-arm robots); replaces arm, gripper and ports |
| `gripper` | [GripperPart](#gripperpart) \| null | None | the gripper's interface; null = none |
| `hand` | [Hand](#hand) \| null | None | hand geometry |
| `ports` | [Ports](#ports) |  | the ROS 2 names the robot serves (single arm) |
| `planning` | [Planning](#planning) \| null | None | the MoveIt planner |
| `base` | [Base](#base) \| null | None | the mobile base; null = fixed |
| `workspace_template` | str \| null | 'workspace' | project reference documents and full benchmark workspace template; null = none |
| `notes` | dict['timing' \| 'joint_state' \| 'joint_trajectory' \| 'cartesian_twist' \| 'gripper' \| 'base_twist' \| 'odometry' \| 'wrench' \| 'camera' \| 'planning', list[str]] \| null | None | observations no field can say, by the manifest kind they concern: timing, joint_state, joint_trajectory, cartesian_twist, gripper, base_twist, odometry, wrench, camera, planning |

## RobotFacts

What the agent is told the robot is.

| key | type | default | meaning |
|---|---|---|---|
| `model` | str | **required** | the model as a person would name it |
| `description` | str | '' | one line: arm, gripper, base |

## Frames

The TF frames the workspace docs refer to.

| key | type | default | meaning |
|---|---|---|---|
| `world` | str | **required** | the fixed frame the robot plans in |
| `base` | str \| null | **required** | the arm's root link |
| `hand` | str \| null | None | the hand frame that twist commands and IK targets refer to; null = none |

## Arm

| key | type | default | meaning |
|---|---|---|---|
| `single_point` | [SinglePoint](#singlepoint) \| null | None | verified settings for fjt_send and ik_move on hardware. Omit when a project planner is required |
| `joints` | list[str] | **required** | joint names in the order the trajectory port expects them |
| `limits_rad` | list[list[float]] | **required** | travel per joint as [min, max], radians |

## SinglePoint

Verified bounds for one timed joint endpoint on this arm.

| key | type | default | meaning |
|---|---|---|---|
| `interpolates` | bool | **required** | the controller interpolates from the current state to one timed position target |
| `max_delta_rad` | float | **required** | largest permitted joint change in one direct move, radians |
| `max_mean_speed_rad_s` | float | **required** | largest permitted joint displacement divided by duration |
| `goal_tolerance_rad` | float | **required** | maximum measured joint error for the tool to confirm arrival |

## ArmSpec

One arm of a multi-arm machine (machine.arms); single-arm profiles are normalised into this shape by the loader.

| key | type | default | meaning |
|---|---|---|---|
| `label` | str | '' | how the docs name this arm (left, right); empty on a single arm |
| `single_point` | [SinglePoint](#singlepoint) \| null | None | verified settings for fjt_send and ik_move on hardware. Omit when a project planner is required |
| `joints` | list[str] | [] | joint names in the order the trajectory port expects them |
| `limits_rad` | list[list[float]] | [] | travel per joint as [min, max], radians |
| `gripper` | [Gripper](#gripper) \| null | None | this arm's gripper; null = a tool with no gripper |
| `ports` | [Ports](#ports) |  | this arm's ports |
| `hand_body` | str \| null | None | simulator body the hand frame is read from; required in simulation |
| `tf_base_body` | str \| null | None | simulator body the base frame is read from; required in simulation |
| `base_frame` | str | **required** | the arm's root link |
| `hand_frame` | str \| null | None | the hand frame; null = none |

## Gripper

A resolved gripper: interface and behaviour both declared.

| key | type | default | meaning |
|---|---|---|---|
| `joint` | str \| null | None | the joint whose /joint_states position reports the gripper's; null = not declared |
| `unit` | 'm' \| 'rad' | **required** | unit of the GripperCommand position and of the reporting joint |
| `open` | float | **required** | the position that opens the gripper fully |
| `closed` | float | **required** | the position that closes it fully; which way closes follows from the two |
| `max_effort` | float | **required** | the GripperCommand max_effort a goal asks for unless told otherwise |
| `holds_partway` | bool | **required** | true: a position between open and closed is held; false: it is read as open or closed, whichever is nearer |
| `effort_honoured` | bool | **required** | true: max_effort limits the grip; false: it is ignored |

## Ports

ROS 2 names the machine exposes; null = this machine has no such port.

| key | type | default | meaning |
|---|---|---|---|
| `twist` | str \| null | None | TwistStamped topic for Cartesian servoing of the hand |
| `trajectory` | str \| null | None | FollowJointTrajectory action |
| `gripper` | str \| null | None | GripperCommand action |
| `wrench` | str \| null | None | WrenchStamped topic of the wrist force-torque sensor |
| `base_twist` | str \| null | None | Twist topic driving a mobile base |
| `odom` | str \| null | None | Odometry topic of a mobile base |

## GripperPart

Gripper keys as one file writes them: a robot type the interface, a simulator's embodiment or a real robot's instance the behaviour. The resolved machine needs them all (``Gripper``).

| key | type | default | meaning |
|---|---|---|---|
| `joint` | str \| null | None | the joint whose /joint_states position reports the gripper's; null = not declared |
| `unit` | 'm' \| 'rad' \| null | None | unit of the GripperCommand position and of that joint |
| `open` | float \| null | None | the position that opens the gripper fully |
| `closed` | float \| null | None | the position that closes it fully; which way closes follows from the two |
| `max_effort` | float \| null | None | the GripperCommand max_effort a goal asks for unless told otherwise |
| `holds_partway` | bool \| null | None | true: a position between open and closed is held; false: it is read as open or closed, whichever is nearer |
| `effort_honoured` | bool \| null | None | true: max_effort limits the grip; false: it is ignored |

## Hand

| key | type | default | meaning |
|---|---|---|---|
| `tcp_offset_m` | float | **required** | hand frame -> fingertip grasp point |

## Planning

The MoveIt planner, when the graph runs one.

| key | type | default | meaning |
|---|---|---|---|
| `moveit` | bool | False | whether a MoveIt planner runs on this robot |
| `move_action` | str | '/move_action' | MoveIt's plan-and-execute action |
| `ik_service` | str | '/compute_ik' | inverse-kinematics service |
| `group` | str \| null | None | the MoveIt planning group covering the arm |
| `planning_frame` | str \| null | None | the frame MoveIt plans in |

## Base

A mobile base, when the machine has one.

| key | type | default | meaning |
|---|---|---|---|
| `type` | str \| null | None | the base as a person would name it (omnidirectional, differential) |
| `body` | str \| null | None | simulator body odometry is read from |
| `frame` | str | 'base_footprint' | the base's TF frame |
| `effective_speed_note` | str \| null | None | one line for the agent on how commanded speed maps to motion |
| `cmd_vel` | str \| null | None | Twist topic driving the base |
| `odom` | str \| null | None | Odometry topic |

## RobotInstance

A robots/<name>.yaml describing one particular robot, usually a real one: its ``machine:`` (backend and facts), optionally over a robot type's facts (``type:``).

| key | type | default | meaning |
|---|---|---|---|
| `type` | str \| null | None | robot type this is an instance of; its facts come first, machine: writes over them |
| `machine` | [Machine](#machine) | **required** | backend (kind: real \| sim) and facts |

## Machine

| key | type | default | meaning |
|---|---|---|---|
| `backend` | [SimBackend](#simbackend) \| [RealBackend](#realbackend) | **required** | how the robot is provided: kind: sim \| real |
| `workspace_template` | str \| null | 'workspace' | project reference documents and full benchmark workspace template; null = none |
| `engine_model` | str \| null | None | the robot's name inside the simulator (robosuite: Panda, PandaOmron) |
| `controller` | str | 'JOINT_POSITION' | robosuite controller |
| `controller_config` | str \| null | None | controller json: a bundled name under robots/controllers/ or a path relative to the file naming it |
| `controller_kp_scale` | float | 10.0 | multiplier on the simulator's joint position gains |
| `cameras` | [Cameras](#cameras) |  | the cameras the graph publishes |
| `control` | [Control](#control) |  | how goals are executed and judged |
| `ports` | [Ports](#ports) |  | the ROS 2 names the robot serves (single arm) |
| `joint_name_map` | dict[str, str] | {} | simulator joint prefix -> published prefix |
| `robot` | [RobotFacts](#robotfacts) \| null | None | model and description |
| `frames` | [Frames](#frames) \| null | None | world, base and hand frames |
| `arm` | [Arm](#arm) \| null | None | the arm (single-arm profiles) |
| `arms` | list[[ArmSpec](#armspec)] \| null | None | the arms (multi-arm profiles); replaces arm, gripper and ports |
| `gripper` | [Gripper](#gripper) \| null | None | the gripper; null = none |
| `hand` | [Hand](#hand) \| null | None | hand geometry |
| `planning` | [Planning](#planning) \| null | None | the MoveIt planner |
| `tf` | [Tf](#tf) \| null | None | what the bridge publishes on TF |
| `base` | [Base](#base) \| null | None | the mobile base; null = fixed |
| `notes` | dict['timing' \| 'joint_state' \| 'joint_trajectory' \| 'cartesian_twist' \| 'gripper' \| 'base_twist' \| 'odometry' \| 'wrench' \| 'camera' \| 'planning', list[str]] \| null | None | observations no field can say, by the manifest kind they concern: timing, joint_state, joint_trajectory, cartesian_twist, gripper, base_twist, odometry, wrench, camera, planning |

## RealBackend

A real robot: its ROS 2 graph is already there or a launch command starts it.

| key | type | default | meaning |
|---|---|---|---|
| `kind` | 'real' | **required** | a real robot |
| `ros_distro` | 'jazzy' \| 'humble' | 'jazzy' | the ROS 2 distro the robot runs; the sandbox image is named after it |
| `launch` | str \| null | None | command that brings the robot's ROS 2 graph up. Use {run_label} for the Docker label of owned containers. Omit launch for external services |
| `image` | str \| null | None | docker image the launch command runs in, on the host network (a vendor driver pinned to its own ROS release); null = run it on the host |
| `discovery` | [Discovery](#discovery) | **required** | how the sandbox reaches the graph |
| `build` | dict[str, str] | {} | images the launch command uses that are built from a directory here: image name -> directory holding its Dockerfile, relative to this file (as docker compose's build:). A missing one is built before a session starts; openrua build driver --robot <this file> rebuilds them |
| `images` | dict[str, str] | {} | resolved build name to content-addressed image; generated from backend.build. Pass an image explicitly in launch with {images[name]} |
| `startup_checks` | list[[StartupCheck](#startupcheck)] | [] | what has to be true before the robot starts (its controller answers, its devices are plugged in), checked before every session; one that fails stops the start and says its fix |
| `cwd` | str \| null | None | directory the launch command runs in on the host; default: the directory of the file declaring it, so the command may name its files relative to it |
| `stop_timeout_s` | float | 30.0 | seconds shutdown waits after SIGINT, and again after SIGTERM, before SIGKILL: time for a driver to release the robot |
| `sandbox_install` | str \| null | None | one-line shell chain, run as root when the sandbox image is built, installing what the agent needs to speak this robot's interfaces (vendor message definitions, a controller CLI); a ROS workspace built under /opt/openrua/overlays/<name> is sourced in every shell. No double quotes. Build it with openrua build sandbox --robot <this file> |
| `sandbox_image` | str \| null | None | agent terminal image; default: openrua-sandbox-<ros_distro>, with a hash of sandbox_install when there is one |

## Discovery

How the sandbox reaches a real robot's ROS 2 graph; exactly one key.

| key | type | default | meaning |
|---|---|---|---|
| `network` | 'host' \| null | None | host: the sandbox joins the host network |
| `static_peers` | list[str] \| null | None | peer addresses for ROS_STATIC_PEERS |
| `discovery_server` | str \| null | None | host:port of a Fast DDS discovery server |

## StartupCheck

One thing that has to be true before a real robot starts.

| key | type | default | meaning |
|---|---|---|---|
| `name` | str | **required** | what is checked, in a person's words |
| `run` | str | **required** | shell command on this computer, run in the robot file's directory; exit 0 means it holds |
| `fix` | str | **required** | what a person does when it does not |

## SimBackend

A simulated robot: a container running the bridge in the image its declaration was built into.

| key | type | default | meaning |
|---|---|---|---|
| `kind` | 'sim' | **required** | a simulated robot |
| `ros_distro` | 'jazzy' \| 'humble' | 'jazzy' | the ROS 2 distro the robot runs; the sandbox image is named after it |
| `image` | str | **required** | the simulated robot image, openrua-sim-<name> for the simulator or benchmark whose install: it was built from |
| `sandbox_image` | str \| null | None | agent terminal image; default: openrua-sandbox-<ros_distro> |
| `gpus` | bool | False | render on the GPU (needs nvidia toolkit) |
| `resources` | dict[str, Any] \| null | None | render_threads: int \| off \| auto |
| `simulator` | [Simulator](#simulator) | **required** | the bridge engine |

## Simulator

| key | type | default | meaning |
|---|---|---|---|
| `engine` | str \| null | None | the bridge engine module (resolved from the simulator's entry_point: a module path, or an absolute .py file copied next to the config) |

## Cameras

| key | type | default | meaning |
|---|---|---|---|
| `resolution` | list[int] | (640, 480) | width, height in pixels for every camera |
| `list` | list[str \| [CameraEntry](#cameraentry)] \| null | None | the cameras: a name is a camera of the simulation bridge (type openrua-sim); a real robot names each camera's type ({name, type, mount}); [] = none; null = every camera the scene defines (simulation only) |
| `types` | dict[str, [CameraType](#cameratype)] \| null | None | filled in by openrua: the camera types the list names, read from their files, so every consumer reads the same topics |
| `rate_hz` | float | 2.0 | wall-clock publish rate |
| `render_mode` | 'on_demand' \| 'always' | 'on_demand' | render a camera only while subscribed, or always |
| `record` | list[str] \| null | None | the cameras `openrua bench --record` captures when none are named: the first is a demo's main view, the second its inset |

## CameraEntry

One camera on a machine: its name there, its type, where it sits.

| key | type | default | meaning |
|---|---|---|---|
| `name` | str | **required** | the camera's name on this machine ({name} in its type's topics) |
| `type` | str | **required** | camera type: a bundled name (openrua-sim) or a path, relative to the file naming it |
| `mount` | 'wrist' \| 'fixed' \| null | None | on the arm's wrist, or fixed in the scene |
| `topics` | [CameraTopics](#cameratopics) \| null | None | this camera's topics where they differ from its type's |

## CameraTopics

Where one camera's streams are, ``{name}`` standing for the camera's name on this machine.

| key | type | default | meaning |
|---|---|---|---|
| `color` | str | **required** | sensor_msgs/Image topic of the color stream |
| `info` | str | **required** | sensor_msgs/CameraInfo of the color stream |
| `depth` | str \| null | None | sensor_msgs/Image depth topic; null = this camera has no depth |

## CameraType

A cameras/<type>.yaml: what is true of one kind of camera with one driver, wherever it is mounted. OpenRUA bundles only its simulation bridge's type; a real camera's file lives with the robot that uses it and is named by path.

| key | type | default | meaning |
|---|---|---|---|
| `model` | str | **required** | the camera as a person would name it |
| `driver` | str \| null | None | the driver and how it is launched, as a person would repeat it |
| `topics` | [CameraTopics](#cameratopics) | **required** | where its streams are |
| `depth` | [DepthFacts](#depthfacts) \| null | None | its depth stream; null = no depth |

## DepthFacts

| key | type | default | meaning |
|---|---|---|---|
| `encoding` | '32FC1' \| '16UC1' | **required** | depth image encoding; by ROS REP 118, 32FC1 is metres and 16UC1 millimetres |
| `aligned_to_color` | bool | **required** | whether depth pixels line up with the color image (one set of intrinsics serves both) |

## Control

Graph-side actuation behaviour (the facts below feed machine.yaml).

| key | type | default | meaning |
|---|---|---|---|
| `gripper` | [GripperControl](#grippercontrol) |  | how a GripperCommand goal is executed |
| `trajectory` | [TrajectoryControl](#trajectorycontrol) |  | how a FollowJointTrajectory goal is judged |

## GripperControl

| key | type | default | meaning |
|---|---|---|---|
| `settle_steps` | int | 10 | control ticks a gripper goal advances |

## TrajectoryControl

| key | type | default | meaning |
|---|---|---|---|
| `goal_tolerance_rad` | float | 0.05 | a FollowJointTrajectory goal succeeds when every joint is within this of its last point, radians |
| `settle_steps` | int | 20 | control ticks the arm keeps tracking after the last point before the result is judged |

## Tf

| key | type | default | meaning |
|---|---|---|---|
| `hand` | bool | False | bridge publishes hand frames (MoveIt-less runs) |
| `base_body` | str \| null | None | simulator body the base frame is read from |
| `hand_body` | str \| null | None | simulator body the hand frame is read from (and FK targets) |

## SimulatorProfile

A simulators/<engine>.yaml: the engine, its install, its native scene, and how it drives each robot type it embodies.

| key | type | default | meaning |
|---|---|---|---|
| `engine` | str | **required** | the engine, as a person would name it (robosuite 1.5 on MuJoCo) |
| `entry_point` | str | **required** | the bridge engine: a bundled name (robosuite) or a path to a module of your own, relative to this file |
| `install` | [Install](#install) | **required** | what its image is made of, and the ROS distro |
| `native` | [NativeScene](#nativescene) \| null | None | scene loaded with no benchmark; null = a benchmark is required |
| `robots` | dict[str, [Embodiment](#embodiment)] | {} | robot type name -> how this engine drives it |
| `notes` | dict['timing' \| 'joint_state' \| 'joint_trajectory' \| 'cartesian_twist' \| 'gripper' \| 'base_twist' \| 'odometry' \| 'wrench' \| 'camera' \| 'planning', list[str]] \| null | None | observations no field can say, by the manifest kind they concern: timing, joint_state, joint_trajectory, cartesian_twist, gripper, base_twist, odometry, wrench, camera, planning; for every robot this engine drives |

## Install

What a simulator image is made of: the ROS distro (which base image), the Python that goes with it, and the recipe ``openrua build`` renders into the image's layers.

| key | type | default | meaning |
|---|---|---|---|
| `ros_distro` | 'jazzy' \| 'humble' | 'jazzy' | the ROS 2 distro the robot runs; the base image and the sandbox image are named after it |
| `python` | str \| null | None | the image's Python (3.12 goes with Jazzy, 3.10 with Humble); required to build |
| `checkouts` | list[[Checkout](#checkout)] | [] | repositories cloned at pinned commits |
| `requirements` | str \| null | None | a pip requirements lock installed into the image's venv, relative to the file naming it |
| `editable` | list[str] | [] | checkouts installed editable with --no-deps (the lock has their dependencies), relative to the simulators directory |
| `shell` | str \| null | None | shell run last, as an image layer, for what the fields above cannot say (asset downloads); {root} = the simulators directory, {venv} = the venv, {here} = the declaration's own files, the <name>/ directory next to <name>.yaml, copied into the image |
| `gpus` | bool | False | render on the GPU (needs nvidia toolkit) |
| `resources` | dict[str, Any] \| null | None | render_threads: int \| off \| auto |

## Checkout

One repository the image clones at a pinned commit.

| key | type | default | meaning |
|---|---|---|---|
| `path` | str | **required** | where it lands, relative to the image's simulators directory ({root} in shell) |
| `repo` | str | **required** | git URL |
| `commit` | str | **required** | the commit checked out (a full hash) |
| `submodules` | list[str] | [] | submodule paths to initialise, relative to the checkout |
| `patch` | str \| null | None | a patch applied to the checkout, relative to the file naming it; already-applied is fine |

## NativeScene

What a session on ``<robot> --sim <engine>`` loads with no benchmark.

| key | type | default | meaning |
|---|---|---|---|
| `entry_point` | str | **required** | the bridge loader for the engine's own scenes: a bundled name (robosuite) or a path to a module of your own, relative to this file |
| `scene` | str | **required** | the engine's own scene / env name (robosuite: Lift) |
| `cameras` | [Cameras](#cameras) |  | the scene's cameras |

## Embodiment

How an engine drives one robot type: the keys that depend on the simulator, merged over the robot type. Written under a simulator's ``robots:`` (the engine's own robots) or a benchmark's ``scenes.robots:`` (robots the benchmark's assets add or adjust). Only the keys written are merged in.

| key | type | default | meaning |
|---|---|---|---|
| `engine_model` | str \| null | None | the robot's name inside the engine (robosuite: Panda, PandaOmron) |
| `controller` | str \| null | None | the engine's controller type (robosuite: JOINT_POSITION; ManiSkill: pd_joint_pos) |
| `controller_config` | str \| null | None | controller json: a bundled name under robots/controllers/ or a path relative to the file naming it |
| `controller_kp_scale` | float \| null | None | multiplier on the engine's joint position gains |
| `joint_name_map` | dict[str, str] \| null | None | engine joint prefix -> published prefix |
| `control` | [Control](#control) \| null | None | how goals are executed and judged |
| `gripper` | [GripperPart](#gripperpart) \| null | None | gripper keys the engine decides: the joint it publishes and what it does with a goal (holds_partway, effort_honoured) |
| `tf` | [Tf](#tf) \| null | None | what the bridge publishes on TF |
| `planning` | [EmbodiedPlanning](#embodiedplanning) \| null | None | planner keys this world changes |
| `base` | [Base](#base) \| null | None | mobile-base keys the engine decides (body, effective speed) |
| `cameras` | [Cameras](#cameras) \| null | None | robot-mounted cameras this embodiment adds |
| `notes` | dict['timing' \| 'joint_state' \| 'joint_trajectory' \| 'cartesian_twist' \| 'gripper' \| 'base_twist' \| 'odometry' \| 'wrench' \| 'camera' \| 'planning', list[str]] \| null | None | observations no field can say, by the manifest kind they concern: timing, joint_state, joint_trajectory, cartesian_twist, gripper, base_twist, odometry, wrench, camera, planning |

## EmbodiedPlanning

The planner keys a simulator or a benchmark's world can change. Fields default to None so only the keys written are merged in.

| key | type | default | meaning |
|---|---|---|---|
| `planning_frame` | str \| null | None | the frame MoveIt plans in, where this world differs from the robot type's |

## Benchmark

A benchmarks/<name>.yaml as written.

| key | type | default | meaning |
|---|---|---|---|
| `entry_point` | str | **required** | the bridge loader building, resetting and scoring this benchmark's scenes: a bundled name (libero, capbench, robocasa) or a path to a module of your own, relative to this file; the module exposes LOADER |
| `task` | [Task](#task) | **required** | what is run |
| `protocol` | [Protocol](#protocol) |  | budgets and clock |
| `agent` | [AgentConfig](#agentconfig) |  | which agent, over the defaults files |
| `robot` | str \| null | None | robot type (or instance) name or path; --robot overrides it |
| `simulator` | str \| null | None | simulator name or path; --sim overrides it; null with a real-robot instance |
| `install` | [InstallOverrides](#installoverrides) \| null | None | this benchmark's own image contents and distro, over the simulator's |
| `scenes` | [Scenes](#scenes) |  | what the benchmark brings into the world |
| `machine` | [Machine](#machine) \| null | None | a robot written inline instead of assembled |
| `suite_overrides` | dict[str, dict[str, Any]] | {} | per-suite deep merge into the config; null deletes a key |

## Task

| key | type | default | meaning |
|---|---|---|---|
| `benchmark` | str | **required** | the benchmark's name as records carry it: libero_pro \| capbench \| robocasa365 \| the engine's name for a native scene |
| `loader` | str \| null | None | the loader the bridge imports, resolved by openrua from the benchmark's (or native scene's) entry_point: a module path or an absolute file path; not written by hand |
| `suites` | list[str] | **required** | task suites this benchmark runs; openrua bench picks one with --task-suite |
| `init_states` | str \| null | None | how episodes start (documentation of the loader's behaviour): benchmark-files (seed N is episode N of the benchmark's fixed initial states) \| seeded-reset (seed N seeds the benchmark's own reset, so the episode is reproducible from N) \| random-reset (the benchmark's reset draws fresh randomness every time; seed N only numbers the episode) |
| `split` | str | 'target' | robocasa: object/layout split (robocasa365: target \| pretrain \| all; robocasa: eval \| train \| all) |
| `dataset_root` | str \| null | None | a benchmark dataset kept outside its checkout (robocerebra: the RoboCerebra_Bench directory); default: next to the checkout |
| `task_language` | dict[str, str] | {} | capbench: task name -> instruction |

## Protocol

| key | type | default | meaning |
|---|---|---|---|
| `trials_per_task` | int | 10 | episodes per task |
| `max_turns` | int | 500 | agent turns before the trial stops |
| `active_wall_clock_minutes` | float | 240 | active (not suspended) wall-clock cap per trial |
| `resume_on_quota_wall` | bool | False | in simulation, wait for a known quota reset and resume the same session. Otherwise a quota rejection ends the trial. |
| `max_quota_wait_minutes` | float | 360 | longest wait at a quota wall before giving up |
| `max_suspensions` | int | 4 | quota-wall suspensions per trial |
| `clock` | [Clock](#clock) |  | how simulated time advances |
| `horizon` | int | 1000000000 | simulator step cap (libero) |
| `base_cmd_policy` | 'queue' \| 'latest' | 'queue' | mobile base: queue every twist (one message = one tick) or let a new one replace the pending setpoint |
| `base_cmd_queue` | int | 4 | mobile base, policy queue: the most ticks that may wait; a message beyond is dropped |
| `stall_probe_timeout_s` | float | 600 | seconds a simulator job may run before the trial is declared wedged |
| `limits` | [Limits](#limits) |  | what the agent may reach during a trial (openrua bench), over the trial defaults (model-only, no web search, no account connectors); free sessions take none of these |

## Clock

| key | type | default | meaning |
|---|---|---|---|
| `mode` | 'paused' \| 'free_running' | 'paused' | paused: the world only advances with commands; free_running is the sub-experiment switch |

## Limits

What the agent may reach beyond the robot. The defaults are a free session's (openrua, agent, up): nothing is limited, and the agent CLI behaves as its user has it set up.

| key | type | default | meaning |
|---|---|---|---|
| `internet` | 'open' \| 'model-only' | 'open' | open: the sandbox reaches the internet; model-only: only the agent's model service and login, through a whitelist proxy |
| `web_search` | bool | True | the agent CLI's own web search and web fetch tools |
| `account_connectors` | bool | True | what the user's account brings beyond the CLI: its connectors or apps, and the skills and plugins it syncs |

## AgentConfig

| key | type | default | meaning |
|---|---|---|---|
| `auth` | [Authentication](#authentication) |  | explicit authentication source; never selected from available keys |
| `name` | str \| null | None | agent name (openrua agents lists them); the package default lives in configs/config.yaml |
| `model` | str \| null | None | model id; default: the adapter's |
| `version` | str \| null | None | pin the agent CLI version: the sandbox image must carry it and preflight checks it; default: whatever the image has |
| `credentials_dir` | str \| null | None | login profile directory; default: native login discovery, with ~/.openrua/credentials/<agent name> as its alias |
| `options` | dict[str, Any] | {} | adapter-specific knobs passed through as given, over the adapter's default_options |

## Authentication

| key | type | default | meaning |
|---|---|---|---|
| `mode` | 'native' \| 'api' | 'native' | native login by default; API use must be selected explicitly |
| `key_file` | str \| null | None | file containing the API key only; required for API authentication |

## InstallOverrides

A benchmark's install section: same keys as Install, none required; only what is written replaces the simulator's, key by key. A benchmark with an image of its own writes the whole recipe.

| key | type | default | meaning |
|---|---|---|---|
| `ros_distro` | 'jazzy' \| 'humble' \| null | None | see Install |
| `python` | str \| null | None | see Install |
| `checkouts` | list[[Checkout](#checkout)] \| null | None | see Install |
| `requirements` | str \| null | None | see Install |
| `editable` | list[str] \| null | None | see Install |
| `shell` | str \| null | None | see Install |
| `gpus` | bool \| null | None | see Install |
| `resources` | dict[str, Any] \| null | None | see Install |

## Scenes

What a benchmark brings into the simulator's world.

| key | type | default | meaning |
|---|---|---|---|
| `default_suite` | str \| null | None | the suite a session loads when none is named; default: the first in task.suites |
| `cameras` | [Cameras](#cameras) \| null | None | the scene cameras (over the simulator's native ones) |
| `robots` | dict[str, [Embodiment](#embodiment)] | {} | robot type name -> embodiment this benchmark's assets add or adjust (merged over the simulator's) |
| `notes` | dict['timing' \| 'joint_state' \| 'joint_trajectory' \| 'cartesian_twist' \| 'gripper' \| 'base_twist' \| 'odometry' \| 'wrench' \| 'camera' \| 'planning', list[str]] \| null | None | observations no field can say, by the manifest kind they concern: timing, joint_state, joint_trajectory, cartesian_twist, gripper, base_twist, odometry, wrench, camera, planning; for this benchmark's scenes |

## UserConfig

Personal agent preferences and sandbox settings on this computer.

| key | type | default | meaning |
|---|---|---|---|
| `agent` | str \| null | None | agent when a command names none (openrua agents lists them) |
| `agents` | dict[str, [AgentFacts](#agentfacts)] | {} | agent name -> this machine's facts about it (model, version, credentials_dir, options) |
| `sandbox` | [SandboxConfig](#sandboxconfig) |  | how this machine starts the sandbox |

## AgentFacts

What a machine knows about one agent (``agents.<name>`` in a defaults file): the model it runs, a CLI version pin, where its login lives, its default knobs. No defaults: only what is written is layered in.

| key | type | default | meaning |
|---|---|---|---|
| `auth` | [Authentication](#authentication) \| null | None | authentication source for this agent |
| `model` | str \| null | None | model id this agent runs by default on this machine |
| `version` | str \| null | None | pin the agent CLI version |
| `credentials_dir` | str \| null | None | login profile directory; null enables native login discovery |
| `options` | dict[str, Any] \| null | None | merged key by key with the layers above |

## SandboxConfig

How this machine starts the sandbox container. A machine fact, so it lives in the defaults files, never in a benchmark config.

| key | type | default | meaning |
|---|---|---|---|
| `run_args` | list[str] | [] | flags appended to the sandbox's docker run, verbatim (rootless podman needs --userns=keep-id; see docs/podman.md) |

## AgentManifest

configs/agents/<name>.yaml: the facts about one coding agent, no code. The module named by ``entry_point`` supplies the behaviour.

| key | type | default | meaning |
|---|---|---|---|
| `name` | str | **required** | the name configs use under agent.name |
| `default_model` | str | **required** | model when the config names none |
| `title` | str \| null | None | the agent's name as people write it, for what a person reads (default: name) |
| `binary` | str \| null | None | executable name inside the sandbox |
| `version` | str \| null | None | a CLI version this manifest pins; usually null: pins come from name@version at build time or agent.version in a config |
| `prepare` | str | '' | shell that prepares the agent's runtime dependencies |
| `prepare_check` | str | '' | shell that exits zero when those dependencies are compatible |
| `install` | str | '' | shell that installs only the agent CLI; {version} selects its release |
| `whitelist` | list[str] | [] | regexes of the hosts the proxy lets the agent reach |
| `credentials` | [Credentials](#credentials) \| null | None | profile-directory login; null = token only |
| `token_env` | str \| null | None | environment variable carrying an auth token |
| `version_argv` | list[str] \| null | None | command printing the agent's version |
| `min_version` | str \| null | None | the oldest CLI release that accepts every flag this adapter passes; a sandbox with an older one is refused before the agent starts |
| `latest_release` | str \| null | None | URL whose JSON body names the newest release as `version` (an npm registry's /latest); openrua offers an update when the sandbox's CLI is older |
| `default_options` | dict[str, Any] | {} | knobs a config may override under agent.options |
| `entry_point` | str \| null | None | the module behind this manifest, exposing HOOKS (an Agent subclass): a bundled name under plugins/agents/ or a path to a module of your own, relative to this file |

## Credentials

Where an agent keeps its login and how the sandbox is told about it.

| key | type | default | meaning |
|---|---|---|---|
| `dirname` | str | **required** | profile directory name under ~/.openrua/credentials/ |
| `filename` | str | **required** | the credentials file inside that directory |
| `config_env` | str | **required** | environment variable naming the profile directory |
| `mount_point` | str | **required** | where the profile is mounted inside the sandbox |
| `native_dir` | str \| null | None | native profile directory relative to the host user home |
| `login` | list[str] \| null | None | the CLI's own sign-in command, run in the sandbox image by openrua login |

## ResolvedConfig

The resolved config every party reads (``<trial>/config.yaml``).

| key | type | default | meaning |
|---|---|---|---|
| `task` | [Task](#task) \| null | None | the benchmark task or native simulation scene; absent for a real robot used freely |
| `protocol` | [Protocol](#protocol) |  | budgets and clock |
| `agent` | [AgentConfig](#agentconfig) |  | the agent, layered over the defaults files |
| `machine` | [Machine](#machine) | **required** | the robot |
| `sandbox` | [SandboxConfig](#sandboxconfig) |  | from the defaults files |
| `suite_overrides` | dict[str, dict[str, Any]] | {} | as written; applied for the suite that runs |
