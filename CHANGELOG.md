# Changelog

Versions are 0.b.c until the config format, the commands and the agent
plugin contract are declared stable, at 1.0.0. A release that asks you
to change something (a config key removed or renamed, a command flag
removed, a default that changes what a run does, an incompatible plugin
contract) raises b; any other release raises c. Changes collect under
Unreleased until a release is cut, and the release decides its number.

## Unreleased

* LIBERO-Mem trials no longer count watchdog probes or the final score
  request as extra steps. Reset also clears a previous trial's overshoot.
  Rebuild with `openrua build --bench libero_mem`; project files and past
  results are unchanged. Tested paused trials and resets offline, without
  a simulator image.

## 0.43.1

**OpenRUA now supports seven more coding agents in their native terminals (preview).**

* Choose DeepSeek Harness, GitHub Copilot CLI, Grok Build, MiniMax Code, OpenCode,
  Pi or Qwen Code in a new project, or run [`openrua agent qwen`](https://github.com/terminalworld/OpenRUA/blob/v0.43.1/docs/install.md#sign-in-inside-the-sandbox)
  to try one directly. Sign in through the agent in the sandbox. If you
  choose DeepSeek Harness or MiniMax Code, type your first message in its terminal.
  DeepSeek Harness pairs the official CLI with the community dsh-pi-tui frontend.
  Save work in your project before stopping or switching.
  Sandbox-only logins and chats disappear with the container. Shared chat,
  recorded tasks and named history keep their existing agent lists.
  We opened all seven terminals offline on ROS 2 Jazzy and Humble. Online
  sign-in and model calls remain unverified.
* If you selected Gemini CLI in a development build, run `openrua agents`
  to see the available choices. Replace the project default with
  `openrua config set --agent deepseek` and verify it with `openrua config check`.
  For a personal default, use `openrua config set --user --agent deepseek`.
  [Google Antigravity](https://github.com/terminalworld/OpenRUA/blob/v0.43.1/docs/agents/agy.md) still accepts a Gemini API key.
* In lists with ten or more choices, type the number and press Enter.
  You can also use the arrow keys and Enter.

* The camera addon now accepts the output path after options on Python
  3.10 and 3.12, as in `cam_snap.py wrist --depth frame.png`. In existing
  project copies, put the output path before the options or check the
  addon update with `openrua addons check`. Your files stay in place.
  New benchmark trials include the updated camera script and record a
  new workspace template hash.

* Project simulator images now track files reached through directory links
  in `{here}`. Changes to those files invalidate the cached image. Projects
  using `{here}`, including LIBERO-PRO, may need to build once after upgrading.
  Other simulator recipes and driver images keep their existing cache rules.

## 0.43.0

**Open your coding agent's own terminal by default.** In new and existing
projects, `openrua` now works like `openrua agent`. It checks for an
existing native session before starting the environment. Your agent
handles model selection, permissions, questions and conversation history.

* Run `openrua --shared` for the previous OpenRUA chat. Shared sessions
  and saved conversations stay in place. Use `openrua --resume` to
  continue one or `openrua history` to read it without starting the robot.
* Existing `--name`, `--setup`, `--gui`, `--tui pi`, `--permissions` and
  `--port` launches still select shared chat. Use `openrua agent --name NAME`
  for a named native session, or `openrua agent --resume` for its picker.
* To connect a new robot, use `openrua connect`. The native terminal
  opens a configured robot or simulation. Interrupting an agent can
  leave an earlier robot command in progress.
* Before reopening a native terminal or switching agents, OpenRUA checks
  that the sandbox still points to your project. If you moved the project
  and put a different folder at the same path, inspect the old session
  with `openrua ps --name NAME`. Stop it with `openrua down --name NAME`
  when ready. This check applies to sessions started after the upgrade.
* Checked first launch, cancellation, reopening a project and cleanup in
  Panda simulation. The `exec` and `bench` entry points are unchanged.

[See how to continue a project](https://github.com/terminalworld/OpenRUA/blob/v0.43.0/docs/projects.md#continue-your-work).

**Open the Google Antigravity terminal in your robot project (preview).**
Use `openrua agent agy` with an explicitly configured Gemini API key.
Model requests can incur charges. Tested offline startup on Linux x64
in Jazzy and Humble with a synthetic key. Online login and model calls
remain unverified. [Set up the preview](https://github.com/terminalworld/OpenRUA/blob/v0.43.0/docs/agents/agy.md).

## 0.42.0

**Open a robot project in Mistral Vibe (preview).** Configure a Mistral
API key, then run `openrua agent vibe`. Pick a simulation, choose a model
inside Vibe and ask it to read the joint states.
[Try the native terminal](https://github.com/terminalworld/OpenRUA/blob/v0.42.0/docs/agents/vibe.md).
The preview covers the native terminal. It requires an API key and model
calls can incur charges.

**Check a benchmark or replay a script without a model login.**
`openrua bench --operator none` and `--operator script` keep robot and
CLI version checks while leaving agent profiles and credentials out
of the sandbox. Use `--operator agent` for a trial that uses your login.

### Upgrade notes

* Keep your OpenRUA home outside the project. If you set `--home` or
  `OPENRUA_HOME` to a directory inside the project, choose a private
  directory outside it before starting a session. A symlink that puts
  sandbox profiles inside the project also needs to change. Existing
  files stay in place. Check for private files before sharing old projects.
* Pin the full agent version when using a prerelease. An installed
  `0.4.0-rc.2` matches that exact pin and no longer passes a check for
  `0.4.0`. Kimi and ZCode share the same check. Old records are unchanged.
* When a native history belongs to another project or agent, choose
  another name or omit `--history` for a fresh session. OpenRUA checks
  the selection before copying templates or preparing the environment.

### Fixes and verification

* Automatic setup can reuse a local simulator across upgrades when the
  project inputs, bridge and ROS base recipe match. Explicit builds still
  use Docker. Checked a fresh project and a second launch with a local
  image built by an earlier release.
* The simulation uses IP addresses in Fast DDS discovery profiles on
  Jazzy and Humble. This avoids address errors in ROS output when Docker
  names are long. Startup reports an early simulator exit while waiting
  for an address.
* Checked startup and command replay in LIBERO-PRO with an empty login
  directory. After switching between Codex and Claude Code in Panda
  simulation, each new sandbox read the same robot's nine joint names.
* Verified Vibe installation on Jazzy and Humble. With a synthetic key,
  opened the CLI and read the Panda joint states from its sandbox.
  Online authentication, model calls and chat recovery remain unverified.

## 0.41.0

**Switch coding agents without losing your robot scene.** Save a camera
check in your project with Codex. Close its terminal, keep the session
running and open Claude Code with `openrua agent --switch claude-code`.
The robot stays connected. Claude Code opens its own sandbox and sees
the program you saved. Each agent keeps its own login and conversations.
[Try switching agents](https://github.com/terminalworld/OpenRUA/blob/v0.41.0/docs/projects.md#switch-agents-without-restarting-the-robot).

* Start with `openrua agent` in a new directory. Choose an environment
  and a native terminal, then save both choices in the project. Naming
  an agent on the command line still skips the picker for that launch.
* Run `openrua ps --sessions` in a project to find native sessions.
  Check the owner, containers and recorded agent with
  `openrua ps --name NAME` before reconnecting.
* Use `openrua history` to read saved shared conversations locally
  without starting the robot. Use `openrua history --all` to include
  records whose original project is missing.

### Upgrade notes

* If you used `openrua agent claude-code` to join a Codex session, add
  `--switch` to change agents. Close the active terminal first. A session
  created before this release or a change to a custom plugin requires a
  fresh session. A version pin must match the recorded agent version.
* The default `openrua` command still opens shared chat. If its session
  may own the robot, automatic native startup pauses. Conversely, if a
  native session may own the robot, resuming an ended shared conversation
  opens the saved messages for reading. Check and release the current
  owner's resources before starting the other kind of session.
  [Review session ownership](https://github.com/terminalworld/OpenRUA/blob/v0.41.0/docs/projects.md#start-directly-in-your-coding-agents-terminal).

### Verification

Verified switching in both directions between Codex and Claude Code
in Panda simulation with temporary logins. Tests cover simultaneous
automatic starts, startup failures, cleanup, keyboard navigation, setup,
project scope and reading saved or active conversations. No physical
robot or online model call was involved.

## 0.40.0

**Open a new robot project in your agent's own terminal.** Run
`openrua agent codex` in an empty folder. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite**. Review the environment
and start Codex. Ask it to read `/joint_states`. Run the same command
next time to reuse your project.
[Try the native terminal](https://github.com/terminalworld/OpenRUA/blob/v0.40.0/docs/projects.md#start-directly-in-your-coding-agents-terminal).

### Upgrade notes

* Check scripts with access flags before `agent`, `up`, `serve`, `exec` or
  `bench`. Older versions could ignore those flags. Both restrictions and
  explicit requests to enable access now take effect. The native terminal
  launch also forwards the selected task suite, scene and initial state.
* Use `openrua ps --name NAME` to check a session's recorded settings.
  Omit startup options when joining a running session. Set command permissions
  in the native terminal. The `--permissions` flag is for shared chat.
* Kimi and ZCode native terminals reject requests to disable web tools
  or account features they cannot control. Connecting new hardware requires
  host access and rejects sandbox limits. On real robots, only clients
  that honor the proxy settings use the allowlist.
  [Review access settings](https://github.com/terminalworld/OpenRUA/blob/v0.40.0/docs/install.md).
* The default `openrua` command still opens shared chat. Use `openrua init`
  to prepare files without starting a session.

### Startup

A slow registry can delay an optional update check by up to 0.75 seconds
per service. After a failed check, subsequent starts reuse the last known
release for 15 minutes. Local minimum version checks still apply.

### Verification

A native terminal plugin opened a new Panda simulation, read ROS topics,
released both containers and reopened the same project from an installed
wheel. Tests cover cancellation, access flags in both positions, damaged
update caches and a simulation selection that resolves to a real robot.

## 0.39.0

**Pick up a robot project in your agent's own terminal.** Open a
configured project and run `openrua agent codex --history calibration`.
After releasing the environment, use the same command next time and
choose a conversation with `/resume` in Codex. Claude Code also supports
[named history](https://github.com/terminalworld/OpenRUA/blob/v0.39.0/docs/projects.md#keep-native-history-across-sandbox-rebuilds).

### Native terminals and experiments

* In a running native session, `openrua agent --resume` opens the agent's
  own conversation picker. Use `--name` to choose among running sessions.
  OpenRUA sends no message and starts no drivers. For shared chats, keep
  using `openrua --resume`.
* New environments have separate histories by default. Choosing
  `--history NAME` on `agent` or `up` gives the current login access to
  that history. Choose a different name for each project, agent and account.
  The agent controls retention. `openrua clean` leaves named histories in place.
* Try `openrua exec --no-personal-skills "Inspect the table."` to omit personal skills for
  one task. The isolated trials example accepts the same flag. Project
  files and skills remain available. Experiments never mount named histories.
* `openrua agents` lists each plugin's supported modes. Plugin authors
  can implement the native terminal, batch tasks and shared chat independently.

### Setup and runtime

* New projects and `openrua --setup` open the environment picker without
  waiting for update servers. Start and Connect check local CLI requirements.
  Configured projects keep their update prompts. Version checks use local
  images without pulling replacements.
* `openrua agent` checks the terminal command before starting the robot.
  If the terminal cannot open, OpenRUA requests cleanup from the owner it
  started. Automatic starts coordinate across terminals in the same project
  and OpenRUA home.

### Upgrade notes

* The default `openrua` command still opens shared chat. Project files
  and existing conversations stay in place.
* Scripts that start a new environment with `openrua agent` now receive
  the terminal's exit status. When opening a different plugin in an
  existing environment, use `--model` to override that plugin's own default.
* Check older native sessions with `openrua ps --name NAME`. If OpenRUA
  cannot verify their owner or containers, inspect the original terminal.
  Release any remaining resources before starting a fresh environment.
  A new simulation starts with a fresh scene.

### Verification

Panda simulation covered native terminal startup, concurrent launches,
a lost terminal, simulator failure and cleanup. Codex and Claude Code
displayed synthetic conversations after rebuilding the environment. A
separate batch plugin read the same project and saved camera data.
Installation tests covered the setup menus, updates and archived chats.

## 0.38.0

**Add a camera check to a project you already use.** Run
`openrua addons add camera-check` in the project directory to get camera
tools, a skill your agent can reuse and a troubleshooting guide.
[Try the camera check](https://github.com/terminalworld/OpenRUA/blob/v0.38.0/docs/projects.md#add-a-camera-check-your-agent-can-reuse)
without running `init` again.

### Upgrade notes

- Project sessions now use your own programs. If scripts or instructions
  refer to `/robot/tools/`, [switch to the copies in your project](https://github.com/terminalworld/OpenRUA/blob/v0.38.0/docs/projects.md#run-your-project-programs).
  Run `git grep -n -F /robot/tools/` to find tracked references.
  Use `openrua addons add camera` for missing camera programs.
- Move any files you keep in `.openrua/runtime/` before starting a session.
  Each sandbox mounts its current machine description there as
  `.openrua/runtime/machine.yaml`. The old `/robot/machine.yaml` path still works.
- Codex now uses the sandbox CLI's default model for your account when
  you have no model selected. Saved and explicit selections take precedence.
  Clear a stale project choice with `openrua config set --model null`.
  Pin a model with `--model` for repeatable comparisons.
- Changes to the bundled programs change the trial template hash.
  Use the original release to reproduce earlier trials.

### Working in your project

- [Personalize your workspace](https://github.com/terminalworld/OpenRUA/blob/v0.38.0/docs/projects.md#personalize-your-workspace)
  with `openrua addons list` or preview the files with `/addons` in terminal
  chat. For camera and depth programs alone, run `openrua addons add camera depth`.
  The default camera setup stays the same. Review updates with
  `openrua addons check`. Your edits stay in place.
- [Browse examples by task](https://github.com/terminalworld/OpenRUA/blob/v0.38.0/examples/README.md).
  The [camera walkthrough](https://github.com/terminalworld/OpenRUA/blob/v0.38.0/examples/first-view.md)
  shows how to capture table and wrist images in simulation without a model
  login, then reuse the same project to measure depth.
- Depth and motion programs accept `--machine`. Project motion tools read
  the current machine description by default. The base example now parses
  tolerances separately from its pose.
- Check a session started with `openrua up` from another terminal with
  `openrua ps --name NAME`. Use `openrua down --name NAME` to release it.
- Setup shows the configured default separately from your project choice.
  The chat status line shows one startup indicator while the robot connects.
- If Codex rejects an unavailable model, `openrua exec` explains how to
  change it. Run summaries and the isolated trials example label the scene
  score when you give the agent a different task. Codex summaries include
  the model reported in the native turn context when available.

### Validation

Checked both camera views in separate Panda simulation runs, direct ROS 2
topic discovery, depth projection and resource cleanup after `exec` and `down`.
Verified that Codex and Claude Code could read each other's camera programs
in simulation. Checked model selection and exit in an 80 by 24 terminal.
Tested adding files in a plain directory and a customized 0.37.0 project,
and previewing and adding files in 40 and 92 column terminals.

## 0.37.0

**Take a picture with a simulated Panda, then hand the same project to
another agent.** The [camera example](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/examples/panda-observation/README.md)
saves color, depth and a measurement without a model login.

### Upgrade notes

Run `openrua config check` in your project after installing the update.
If you run experiments from a script, check the exit status and
`result.json` before starting the next task. For a custom robot sandbox,
use `openrua build sandbox --robot FILE`. To pick up simulation fixes,
rebuild the simulator image from the project.

### Running experiments

- `openrua exec` exits with status 1 when an unresolved quota rejection
  stops the agent or the containers needed to resume cannot be verified.
  Scripts that continue after a failed attempt should check
  [the recorded termination reason](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/running-experiments.md#budgets-and-quota-walls).
  Quota waits apply only to simulations. A successful retry within a turn
  can still finish normally.
- `openrua exec` now exits with status 1 for a failed agent launcher,
  even if it printed progress. Scripts that check the exit status can
  inspect the [trial logs](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/running-experiments.md) before continuing.
  Custom simulation tasks now label the scene score separately.
- After a simulated `openrua exec` crashes, use [`openrua ps --run DIR`
  and `openrua down --run DIR`](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/running-experiments.md#if-an-exec-process-disappears)
  to find and release its sandbox and simulator. This works for new runs.
  Keep `--home` outside the writable project so the run record stays private.
  Run names can include spaces. The Ctrl-C hint now describes stopping the
  task without promising power off.

### Projects and setup

- [Check a saved project after upgrading](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/projects.md#check-a-project-after-upgrading)
  with `openrua config check`. Use `--user` for personal settings alone.
  At terminal startup, fix an invalid file and check again without starting
  a session. Older personal robot defaults, `--replace`, duplicate arm labels
  and removed chat commands now have specific guidance. Tested with archived
  robot configurations, bundled benchmarks and terminal sessions.
- When your saved plugin only runs tasks, `openrua --setup` lets you
  switch to a chat agent. Press Esc to keep your plugin. Review shows
  project files relative to the folder named at the top.
- In setup, Esc returns to the previous choice or closes the project review.
  Canceling an environment change restores the saved project. Narrow terminals
  show the selected option in full. Existing benchmark files can supply the
  robot and simulator when you choose a project configuration.

- Keep a [local agent plugin](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/examples/panda-observation/README.md#run-the-same-program-through-openrua)
  with a project when moving it or connecting a robot. Parent directory
  names can contain `@`. Personal agent defaults now preserve CLI pins.
  If your settings show a directory before a bundled name such as
  `codex@0.163.0`, save it again with `openrua config set --user --agent codex@0.163.0`.

- Project instructions now explain how to check which camera options an
  existing script supports. See the [upgrade guide](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/projects.md#use-the-same-camera-programs-inside-and-outside-openrua)
  for snapshots exported with 0.35.1.

### Environment and simulation

- OpenRUA now checks Docker network routing before reserving a session
  name. If Docker cannot confirm which ROS domains are in use, startup
  stops. Check the reported network with `docker network inspect NAME`
  before retrying. Existing networks are left intact.
- When a sandbox image is missing, `openrua exec` shows the build command
  for the selected project. An explicit `openrua build sandbox --distro`
  builds a shared sandbox. Use `--robot FILE` for a robot's custom packages.
  A missing local proxy image no longer triggers a registry download.
- [Simulator builds](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/simulation.md#the-image) copy the ROS 2 bridge
  from the OpenRUA installation running the build. This keeps local fixes
  in the image even when PyPI has a different build with the same version.
  Rebuild existing images to pick up changes. Run the main CLI on the host.
  Managed images still provide `openrua-bridge`.
- When a generated simulator image is missing, `openrua exec` shows the
  project build command. OpenRUA no longer tries to pull that local name
  from a registry.
- MoveIt starts in project paths containing spaces and reports early exits
  promptly. Simulation camera checks wait for discovery and read color,
  depth and intrinsics from the same camera. Wrench and odometry checks
  allow time for their topics to appear.
- Simulated grippers with a mapped finger joint now return its measured
  position in the ROS 2 action result. Verified against `/joint_states`
  on a standalone Panda through open, close and reopen. [Update the
  simulation](https://github.com/terminalworld/OpenRUA/blob/v0.37.0/docs/simulation.md#check-the-simulated-gripper) to use the fix.

## 0.36.0

**Your coding project is your robot workspace.** Keep robot setup, programs
and experiments together, from the first camera check to the next agent's
improvements. [Try a project](https://github.com/terminalworld/OpenRUA/blob/v0.36.0/docs/projects.md).

- Prepare the current project with `openrua init` or choose a folder with
  `openrua init DIR`. This saves files without opening a session or starting
  drivers. You can still start directly with `openrua`.
- Keep [camera programs](https://github.com/terminalworld/OpenRUA/blob/v0.36.0/docs/projects.md#use-the-same-camera-programs-inside-and-outside-openrua)
  in your project. Run `openrua init` in an existing configured project to
  add them. The snapshot tool now accepts `--machine`, which changes the
  workspace template hash. Tested with separate session descriptions and
  synthetic ROS 2 streams, including a missing depth stream.
- Share project instructions between Codex and Claude Code on first setup.
  Existing Claude instructions are preserved. Use the same camera checks
  with the current session's named cameras or the project's topic snapshot.
- See who manages the robot service in session status and trial records.
  External drivers keep running. Container name conflicts leave the existing
  container alone. Remove `--replace` from sandbox run arguments if present.
  For older sessions without a live owner or recorded IDs,
  inspect the original resources before cleaning up.
- Run [isolated trials](https://github.com/terminalworld/OpenRUA/blob/v0.36.0/examples/isolated-trials/README.md) from a host script
  or a project skill. Tested in simulation and with synthetic ROS 2 publishers,
  including interruption and video export. Physical hardware checks are pending.

Known issue in the standalone Panda simulation: the gripper action can report
zero even when the hand is open. Read `panda_right_finger_joint1` on
`/joint_states` for the measured position.

## 0.35.1

- Include a Panda simulation with `openrua init DIR --robot panda --sim robosuite --include-simulator`.
  The folder can build, run and stop a scene on another Docker host.
  Check interrupted runs with `python3 sim.py status`. The project checks
  container ownership before acting, even when two folders share a name.

- Preview `openrua init DIR --robot ./robot.yaml` to take a camera workspace
  to an existing ROS 2 environment without a running OpenRUA session.
  Use `--include-discovery` for a private handoff with ROS network settings.

- Check all named camera streams together and identify missing topics.
  Startup failures now show the exit status or timeout and a short tail
  of standard error. Keep secrets out of startup check diagnostics.

- Guide new conversations to existing project programs and checks during
  connection, maintenance and ordinary work. Keep current instructions
  separate from old observations without reorganizing user files.

The preview was tested with a Docker Compose build of the Panda Lift scene,
two concurrent projects, interrupted startup and synthetic ROS 2 camera
messages. Live hardware handoff still needs field testing.

## 0.35.0

- **Multi-arm upgrade**. Give each arm a distinct label before running
  connection checks, `exec` or `bench`. Check that each arm publishes all
  its configured joint positions together in one message.
- Stop real robot camera capture when task execution ends, including on
  interruption. Skip automatic export when preflight prevents recording.
  Report long gaps between samples separately from MP4 export failures.
- Fix Codex experiment resumes that failed because the CLI rejected `-C`.
  A failed launch with no new output now preserves earlier trial totals
  without counting a restored session as new work.
- Check arm and gripper action servers and joint states together during robot
  connection checks, `exec` and `bench`. Late discovery and partial first
  messages now have time to resolve. Failures identify the missing server or
  joint data. Each arm must report all its configured positions in one
  message. Different arms and grippers can publish separately.
- Tests cover simulated discovery delays, recorded sample intervals and
  offline Codex resumes. Live hardware validation is still pending.

## 0.34.0

- Require measured joint arrival for `fjt_send.py` and `ik_move.py`.
  **Hardware upgrade**: verify the selected arm's [single point settings](https://github.com/terminalworld/OpenRUA/blob/v0.34.0/docs/your-own-robot.md#direct-joint-moves)
  and reconnect, or use the project's motion program. Without verified
  settings these two tools decline direct moves on real robots.
- Inspect and release a crashed real `exec` run with `ps --run DIR` and
  `down --run DIR`. New runs record ownership on the host. For multi-container
  launchers, pass the [run label](https://github.com/terminalworld/OpenRUA/blob/v0.34.0/docs/your-own-robot.md#bringing-it-up) to
  owned containers. Existing drivers without labels need separate checks.
- Report motion cancellation responses separately from physical motion.
  Interrupted hardware runs skip the verdict prompt and proceed to cleanup.
  Tests cover simulated controller responses and local process loss with
  a simulated Docker inventory. Hardware validation remains outstanding.
- [Why a coding project?](https://github.com/terminalworld/OpenRUA/blob/v0.34.0/docs/philosophy.md) explains Vibe Roboting and
  Workspace as Harness through a camera project you can try in two conversations.

## 0.33.4

- Honor ROS 2 cancellation of simulated trajectories and gripper goals.
  Queued goals no longer run after cancellation, and running goals stop
  advancing the simulation after the current control tick.
- Send interactive simulation interrupts through the bridge's running
  ROS node. Starting a new ROS command for each port could take longer
  than the motion. Older bridges still use the sandbox commands.
- Keep simulated gripper commands in order with queued motion. A close or
  open goal could take effect during an earlier move, closing the fingers
  before reaching an object or releasing it during a lift.
- Reject malformed joint trajectories before the simulator steps. A single
  position could previously move every named joint.
- Let `cam_snap.py` and `px2world.py` receive images and camera info from
  best-effort publishers as well as reliable ones.
- Report uncalibrated camera intrinsics clearly when converting a depth pixel
  to world coordinates.
- Make `gripper_cmd.py` exit nonzero for canceled, aborted or unavailable
  action results. A successful grasp can still report a stall.
- Keep usable camera footage when a recorded `index.jsonl` line contains
  invalid UTF-8 bytes during video export.
- Serialize updates to `SUMMARY.md` when trials share a run directory.
  Concurrent updates could omit completed trials or fail while replacing
  the summary.
- Keep status checks from blocking a review scheduler restart. A check
  could briefly hold the owner lock and make the new process exit.
- Report a missing `docker` command as a sandbox error before creating the
  workspace. The missing image test now runs without Docker installed.
- Use unbuffered output in the installer cancellation test so an interrupt
  during startup cannot hide the cleanup error it checks.

## 0.33.3

- Update README and `docs/news.md` with recent release milestones and links to the project website (`https://openrua.sh`), Quickstart, Paper, and Blog, and archive releases via Zenodo DOI.

## 0.33.2

- Point package homepage and README badge to `https://openrua.sh`, and add documentation, paper links, and keywords to package metadata.

## 0.33.1

- Add `--record-fps` to select the target sampling rate per real robot camera,
  such as `--record-fps 10`. The default remains two frames per second.
  Record the effective target rate in trial results and provenance while
  retaining original frames, timestamps and automatic MP4 export.
- Add a Star History chart to the README with light and dark themes.

## 0.33.0

- Export one MP4 per recorded camera after each recorded trial has released
  its robot and agent resources. Videos follow recording timestamps; original
  images and indexes remain in place. Use `--no-video` to keep frames without
  encoding, or `openrua demo <trial> --camera-only` to export them later.
  Export failures and cancellation preserve the task outcome and are recorded
  separately in `result.json`. The edited terminal and camera demo is unchanged.
- Add optional `--record-wait SECONDS` for real robot tasks. It waits for a
  complete saved frame from every selected camera before starting the agent;
  timeout or capture failure stops the attempt and releases its resources.
  The default still starts without waiting. This checks recording startup,
  not continuous coverage throughout the task.
- Let Kimi API manifests declare the native provider type, model context size
  and capabilities, including OpenAI Chat Completions routes such as Bedrock.
  Custom Kimi manifests must now set `provider_type`, `max_context_size` and
  `capabilities` in `default_options`; copy the bundled defaults and adjust
  them for the selected model. ZCode manifests can supply native model rules
  and options, allowing services such as Mistral-hosted GLM to use their own
  supported reasoning parameters. These settings stay in the native CLI's
  configuration instead of being rewritten by the transport.
- Include the camera-video encoder in the standard installation. The `demo`
  extra remains necessary for edited terminal and camera videos.
- Validate Kimi Code with Bedrock Kimi K3 and ZCode with Mistral GLM 5.3
  Flash using bounded image/function API checks and actual native file-tool
  roundtrips. These checks do not include robot tasks.

## 0.32.0

- Record real robot cameras during task execution, starting after preflight
  and stopping before the human verdict prompt. New recordings no longer
  include setup or scoring waits. Existing recorded frames are preserved.
- Save the effective model, agent options, time budget and network limits
  before execution. Keep the resolved input alongside them in existing
  provenance files, and record the selected ROS domain, CLI version and
  container identities before the agent runs. Preserve custom agent manifests
  and version pins when launching the task.
- Use the sandbox's ROS setup for camera discovery and capture. Retain camera
  diagnostics, reject incomplete image payloads, and report missing frames
  separately from task results. Keep cleanup retryable when process shutdown
  cannot be confirmed.
- Make ZCode's native clarification questions answerable through the shared
  terminal and browser controls, including multiple choices and free text.
  Repeated native reminders preserve the current selection and draft.

## 0.31.4

- Load native model choices without preparing ROS or robot dependencies. Reuse
  a compatible installed CLI image, or prepare a small agent-only image from
  the same installation declaration. Sign-in uses that selected environment.
- Cancel model loading back to its menu with draft choices intact. Stop owned
  installation processes and temporary containers, retaining logs and reporting
  any unconfirmed cleanup.

## 0.31.3

- Show the actual startup stage in the compact terminal progress view,
  including Docker checks, container startup and the agent connection.
  Keep detailed output behind **L** and retain phase timings in the service log.
- Guide robot connection from the project's existing adaptation and startup
  scripts. Ask only for missing facts or actions the user needs to take, while
  keeping native command permissions and first-motion confirmation.
- Distinguish chat readiness from unfinished robot setup in both clients.
  Show pending questions without implying that ongoing agent work has stopped.

## 0.31.2

- Probe real robots using the project's discovery settings, ROS distribution
  and sandbox image. Query the selected ROS graph directly instead of reusing
  another connection's CLI daemon, including during startup checks. Keep a
  generated profile draft distinct from verified robot readiness.
- Make Codex asynchronous questions answerable in the terminal and browser,
  with native choices, custom answers and multiple questions. Keep the agent
  working while users answer, preserve unfinished input when a question closes,
  and display readable replies in the conversation.
- Read large native JSON responses without a fixed message-size cutoff.
  Reopening a conversation can reconnect a lost native process in its existing
  sandbox. Unconfirmed actions remain unknown and are never automatically replayed.
- Save experiment execution results before human scoring and resource cleanup,
  then update them atomically. Keep unknown outcomes as `null`, record cleanup
  errors separately, attempt the remaining cleanup steps, and report failures
  without replacing the task result.
- Validate these paths with native ROS discovery fixtures on Humble and Jazzy,
  terminal and browser interaction tests, large-output and reconnecting process
  fixtures, and interrupted-result persistence tests. These checks do not replace
  a physical robot experiment.

## 0.31.1

- Give the terminal a consistent OpenRUA palette, with lime brand accents,
  quiet local surfaces and distinct status colors. Adapt to light and dark
  terminals while preserving the terminal's overall background and supporting
  limited-color and no-color displays.
- Introduce the project workflow film in the README's inline player. Keep the
  original robot task video directly playable in the detailed demo guide.

## 0.31.0

- Remove the duplicate plain text chat interface, including `--cli` and the
  `chat` command. Use `openrua` for terminal chat, `openrua --gui` for the
  browser, or `openrua --name NAME` to reconnect. Scripts can submit messages
  and inspect results with `session send`, `session status` and `session events`.
  Keep the shared session service, history, native agent and `exec` paths.

- Restore the README's product positioning, inline demo and visible agent,
  robot, simulator and benchmark coverage. Keep quick start focused on a first
  task, illustrate the native ROS 2 workflow and link paper results from the
  benchmark section. Select major news while keeping the full history linked.
- Align setup labels, project settings and exit instructions in the user guides
  with the current terminal, including No as the default resource choice.

## 0.30.5

- Restore information omitted during the wording update: conversation recovery
  and viewing limits, waiting-message behavior, robot request results and IDs,
  connection errors, environment update reasons and skill validation limits.
- Keep the clearer English while preserving supported input routes, permission
  boundaries, file-preview limitations and the scope of recurring reviews.

## 0.30.4

- Use plain English across setup, history, chat, robot controls, files, skills,
  scheduled reviews, updates and the browser. Explain what happened and what
  to do next. Keep each agent's permission names and behavior.
- Simplify the resume page and explain saved conversations when they open.
- Record separate shutdown times for pending robot work, the agent and resource
  cleanup in the service log, so a slow stop can be traced to the right step.

## 0.30.3

- Cancel robot readiness and scene initialization when ending a session during
  startup, then join the existing owner's cleanup. Stop no longer waits for
  the robot to finish starting before releasing it.
- Cancel only the owned readiness probes or simulation resources. Existing
  robot services and configured real-driver shutdown grace remain unchanged.

## 0.30.2

- Count physical presses for the double exit shortcut. Key releases and held
  Ctrl+C/Ctrl+D repeats no longer trigger exit shortcuts with Kitty input.
- Keep the resource choice open after further Ctrl+C or Ctrl+D input. Use Back
  or Escape to return, or Enter to confirm the selected option.

## 0.30.1

- Keep short service liveness checks separate from normal command timeouts,
  so resource shutdown can finish before leaving or switching conversations.
- Confirm a lost shutdown reply from explicitly closed retained records,
  without repeating the shutdown request or returning to a dead connection.
  Unconfirmed shutdown failures still block departure.

## 0.30.0

- Give Ctrl+C Claude Code's interrupt priority: stop a running response while
  keeping the input draft; when idle, clear input or open the leave choice.
  Keep Claude Code's double press before the No/Yes leave choice, with a visible
  hint and a Back option to cancel leaving.
- Explain that No stops the agent, frees memory and stops any simulator or
  drivers OpenRUA started. Retain files and chat history.
- Remove dash punctuation from the maintained workspace guide.

## 0.29.1

- Use plain language when asking whether to keep a session running in the
  background. State that files and chat history are saved, and describe the
  choices as stopping the session or keeping it running.

## 0.29.0

- Ask whether to keep execution resources when leaving a terminal conversation
  or switching through history or setup. Default to No: stop owned execution
  resources while retaining project files and history. Yes keeps execution in
  the background. Cancelling selection or setup leaves the current session
  unchanged; an unconfirmed shutdown prevents the switch.

- Keep one stable model field in the conversation status. Show a response's
  different model only when the native agent confirms that new settings apply
  after it finishes; retain the start snapshot in history without displaying it
  on every active response.

## 0.28.0

- Keep generated project declarations and build inputs in `.openrua/configs/`.
  Retain explicitly saved configuration paths and the user's directory layout.
- Make file browsing use Left for the parent directory and Right or Enter to
  open an entry. Escape closes the current browser or preview; returning keeps
  the selection. Retain focus during reads and discard results after closing.
- Keep initial and repeated setting synchronization quiet. Confirm a user's
  model and effort selection once, retaining native rejection and pending states.
- Treat idle Escape as a normal key, show interrupt progress from execution
  state, and keep empty menus dismissible with a useful explanation.

## 0.27.3

- Use "Turn your robot into a coding project." in the welcome card.
- Keep the welcome footer focused on help and interrupt controls.
- Show preparation time beside the current stage, removing the separate
  elapsed-time label.

## 0.27.2

- Add `/setup` to configure and open a new conversation inside the current
  terminal. Keep the previous conversation running and available in `/resume`;
  cancelling setup returns to it.
- Show an OpenRUA welcome card with project, environment and agent context on
  entry. Collapse it after the first message so the conversation has room.

## 0.27.1

- Keep native model catalogs scoped to the selected agent. Clear cached choices
  when switching agents and keep fixed-model previews free of another agent's
  models, including after discovery in the same setup.
- Include the native permission defaults, model discovery, account labels,
  compact preparation and project welcome described in 0.27.0.

## 0.27.0

- Use each agent's native permission identifiers and supported modes. Claude
  Code defaults to `auto`; Codex defaults to its native automatic reviewer.
  Keep old saved modes meaningful instead of reinterpreting a recorded bypass.
- Read model choices from native CLI metadata in setup and shared chat, including
  Codex reasoning levels. Surface discovery failures and plugin limitations.
- Let plugins declare selectable settings. Remove client-side permission presets
  that could invent unsupported behavior for another agent.
- Name existing agent sign-ins as accounts and identify API billing separately.
  Keep setup preparation compact, retain detailed logs and restore a short welcome.

## 0.26.0

- Separate agent runtime preparation from CLI installation in plugin manifests.
  `prepare` and `prepare_check` describe dependencies; `install` changes only the
  CLI. Keep stable preparation layers outside CLI cache invalidation.
- Update an explicit `agent@version` in an existing image with `openrua update`.
  Retain compatible runtimes, machine tools and other agents; verify a candidate
  before promoting it. Existing sessions keep their original environment.
- Retain an installed agent version when extending its environment. Record the
  installation recipe independently from the selected release.
- Keep startup updates inside the fullscreen terminal, with compact stages,
  elapsed time, live log toggling, private retained logs and explicit retry.
  Keep existing optional/required update policies and native sign-in handoffs.
- Allow installed local wheels to use their package installer's update route.
  Stop interrupted update subprocesses and return the standard interrupt code.

## 0.25.1

- Refresh OpenRUA's package metadata when installing a release into a simulator
  image, so a cached index from before publication does not hide the new version.
- Retain interactive-project facts in chat and show compact environment names.
  Welcome text describes the project without claiming an unverified connection.
- Show a single compact robot failure with a log shortcut. Keep full build
  output in logs and operation details, and avoid echoing initial native settings.
- Keep native ROS diagnostics on stderr so camera discovery and frame streams
  remain parseable. Report failed discovery commands with their actual errors.

## 0.25.0

- Make coding-agent selection an explicit setup step after the environment.
  Review the selected agent's model and authentication before saving the project.
- Include Kimi Code 2.1.1 and ZCode 0.16.9 as preview choices alongside Claude Code,
  Codex and custom manifests. Keep native profiles and API billing separate.
- Wait for Kimi's local HTTP server to become ready after its instance file
  appears, without replaying prompt submissions.

## 0.24.2

- Preserve configuration and missing-file errors during startup, including
  their repair hints and exit codes, instead of describing them as session
  failures. Give malformed project settings the configuration error code.
- Point invalid personal preferences to their actual file and user schema.
  Make `openrua config schema --user` describe personal preferences even when
  the current configuration is invalid.
- Resolve agent manifests and API-key paths entered in setup against the
  selected project, including when it differs from the launch directory.

## 0.24.1

- Align the README, setup, installation and session guides with the fullscreen
  environment hierarchy, current preparation labels and exit-menu controls.

## 0.24.0

- Open a persistent fullscreen terminal with a project header, scrollable
  conversation, fixed input area and contextual keyboard hints. Restore the
  previous terminal screen on exit without replaying the transcript.
- Separate real robots and simulation in setup, then distinguish native scenes
  from benchmark environments. Review environment and agent settings separately;
  keep authentication and advanced options in their respective menus.
- Keep preparation progress and retryable errors inside the same interface.
  Temporarily hand the terminal to native sign-in and sudo when needed.
- Align compatible menus with numbered choices, current selections, Escape to
  return, and explicit confirmations. Keep file-preview paging in its dialog.
- Use native supported reasoning defaults for direct Codex model changes. Show
  pending settings until the native agent confirms them and retain rejections.
- Keep the model status compact and distinguish a running turn from a different
  next-turn selection.
- Refresh Skills plan and task status reads when they overlap a background atomic
  update, preserving file-change detection and validation failures.

## 0.23.3

- Reject real-driver startup when its launch process exits during a successful
  graph probe, even when an existing ROS graph still responds.
- Follow the native model-selection flow in the terminal: select a model and
  its supported reasoning level, go back with Escape, and apply both only on
  final confirmation. Use the native model's default level for a new model.
- Show a running turn's dispatched model and effort separately from the
  next-turn selection, and retain that snapshot in conversation history.
- Document adding peripherals through project build inputs and launch code,
  then applying them through the existing in-session restart operation.

## 0.23.2

- Point project-mode machine documentation and Python examples to the current
  read-only `/robot/machine.yaml`, retaining project discrepancy notes and the
  original isolated benchmark workspace template.

## 0.23.1

- Keep model identifiers unchanged when resolving project settings and CLI
  overrides, including names containing periods or provider prefixes.
- Rebuild a maintained benchmark from its project declaration during in-session
  maintenance, so local dependency edits produce the image the connection uses.
- Build a simulation project's sandbox with its selected agent and ROS distro;
  keep the robot type separate from real-robot driver installation.
- Complete connecting-agent guidance for resolved driver image arguments and
  project-local check logs; correct remaining project selection help text.

## 0.23.0

- Robot work is owned by the coding project for real and simulated robots.
  `connect` writes adaptation files in the project and keeps that workspace
  throughout setup and operation. `--dir` selects a project subdirectory.
- `config set` saves project choices and copies selected simulation templates
  and their build inputs into `configs/`. Settings use project-relative paths;
  ordinary launches and `exec` overrides do not change saved choices.
- `config set --user` manages personal agent preferences and authentication.
  User-level robot, simulator and benchmark defaults, the connected-robot
  registry and the positional robot name on `connect` have been removed.
- Local simulator images and driver build images follow their declared input
  contents. Driver launches receive built images with `{images[name]}` slots.
  Project copies can evolve independently without replacing each other's tags.
- Existing project programs and connection notes are retained. Build, doctor,
  interactive, native-terminal and unattended entry points use project choices.
  Runtime dependency pins and run records stay with the project; credentials
  and private conversation state remain in the user directory.

## 0.22.0

- Shared chat starts its agent environment before connecting the robot. Driver
  failures leave repair dialogue available and hold earlier queued instructions
  for explicit review instead of blocking every new message.
- `/robot`, session CLI operations and a private terminal command share managed
  connection status, logs, builds and restart. Driver updates retain the agent;
  required tool changes hand over the native conversation inside the same UI.
  Durable request IDs prevent repeat execution after lost acknowledgements.
- Robot configuration sources are available at `/adapter/` in their working
  terminal. Per-connection logs/configuration are retained with the project;
  single-run and benchmark startup/cleanup contracts remain unchanged.

## 0.21.10

- Optional periodic skill reviews are managed from `/project` or
  `skills schedule`. Choose the project, local time, weekdays, timezone and
  review settings, then explicitly enable the plan. No plan is enabled by default.
- OpenRUA owns the background scheduler, using APScheduler without an operating
  system timer. Closing the TUI keeps it running; normal OpenRUA startup restores
  enabled plans after shutdown. Missed occurrences combine into one review.
- Each occurrence uses the existing isolated review worker and durable task ID.
  Restart adopts existing work instead of replaying it. Ordinary failures wait
  for the next scheduled time; authentication, quota and uncertain execution
  pause the plan for inspection. Pausing or removing a plan keeps current work
  and reports; cancel an active review separately.

## 0.21.9

- `/project` opens saved project and personal skills, review reports and diffs,
  and accumulation guidance in the terminal. Native `/skills` keeps its original
  meaning. Explicit imports add new methods without overwriting existing ones;
  existing method changes prepare an editable merge request for the native agent.
- Start a separate review from the project menu after confirming its agent,
  model, image and worker limit. Durable task identities prevent duplicate starts;
  tasks continue after the chat owner exits and support cooperative cancellation.
  `skills tasks [ID]` inspects them without starting a robot.
- The terminal keeps the configured model visible. `/model` opens native model
  choices or a model-ID editor; changes apply to the next turn. Codex model choices
  come from its app-server metadata, and a failed listing does not interrupt work.
- Codex reasoning effort is visible and adjustable with `/model effort` or
  `/model effort LEVEL`, using that model's native choices. It is retained on
  resume. Separate reviews expose their own effort setting with `--effort`.

## 0.21.8

- Camera snapshots create the requested output directory and check the image
  write result. A failed color or depth visualization save exits with an error
  instead of printing a success message for a missing file.
- Ending a terminal session shows shutdown progress and retains its acknowledged
  result, preventing a second exit prompt against an already closed service.
  Ordinary exit checks current status; unreachable services are reported as
  unconfirmed with an inspection command. Exit wording describes owned resources
  without assuming the real robot's motor power state. Session documentation
  explains how to end and resume a project conversation to recreate its resources.

## 0.21.7

- Selecting an agent with `@VERSION` retains its configured authentication,
  credentials directory, model and options. The explicit pin takes precedence
  over a configured CLI version without duplicating the install selector.
  Custom manifest paths share their canonical preference key, legacy pin-specific
  settings remain readable, and pins cannot bypass fixed benchmark authentication.

## 0.21.6

- Changing a project's agent uses the new agent's model defaults instead of
  inheriting another agent's model. Explicit model overrides and version-only
  changes keep their intended behavior across interactive, native and exec paths.
- Terminal event replay stays within its snapshot cursor, preserving follow-up
  delivery order when an agent responds between the state and event requests.
- Long question and approval dialogs keep their heading and choices visible.
  PgUp/PgDn scrolls the full details without submitting a response; the final
  review shows the selected answer first.
- Repairing an existing sandbox adds the CLI to its current image, preserving
  custom tools, users and runtime settings. Builds use independent candidate
  tags and promote only after CLI verification. `build sandbox --base-image`
  exposes the same operation explicitly. Docker runtime failures do not trigger
  rebuilds, and timed-out image checks clean up their own temporary container.

## 0.21.5

- Connecting from setup now saves the selected agent, model and authentication
  before sign-in and startup, without requiring a robot configuration. CLI
  connections respect API authentication, including pinned agent selections;
  relative custom manifests keep their saved settings after reopening.
- Startup verifies the selected agent CLI before reusing a sandbox image and
  rebuilds incompatible images through the normal preparation flow. Missing
  BuildKit working-directory failures include storage and builder diagnostics.
  Real-robot checks also prepare the robot's actual sandbox before handover,
  including a different ROS distro from the connecting terminal. Unpinned
  agents are checked for a working CLI rather than silently accepting absence.
- Skill review snapshots and candidates preserve file permissions. Mode-only
  changes are reported alongside content differences without modifying sources.
- Pending questions open automatically in the terminal with a clear waiting
  status and explicit response review. Drafts are retained, dismissed questions
  stay accessible, and answers from other clients close stale question dialogs.
  Follow-up messages show compact pending delivery states and move into the
  conversation once received by the agent.
- Permission menus use native agent choices. Claude Code Auto mode and Codex's
  automatic approval reviewer are available through `auto-review`, with native
  results and rejections retained. Legacy `auto` keeps its bypass semantics.
- Native JSON transport ignores blank lines and retains malformed output in a
  private diagnostic file before pausing. Disconnected sessions explain that
  `/continue` cannot reconnect the native process.

## 0.21.4

- Skill reviews refuse a user directory or private review state located inside
  the selected robot project, before reading records or creating job files.
  The error gives a command for selecting an outside user directory. This keeps
  internal profiles and review inputs out of ordinary project context.

## 0.21.3

- `openrua skills review` reviews completed conversations and exec records
  belonging to the current project, with bounded file snapshots and explicit
  omissions. It runs a selected native coding agent in a separate file-only
  container, with no robot network or source-project mount. A fixed model-proxy
  transport provides model access while the container uses `--network none`.
- Reviews save candidate skills, a baseline diff and a report without applying
  changes to project skills. `openrua skills reviews [ID]` reads retained results;
  selected input evidence stays in the user directory. Foreground edits are
  reported, timeouts and native quota failures are retained, and identical
  completed input sets skip model work unless forced. No schedule is enabled.

## 0.21.2

- Connecting a new real robot now prepares a missing connecting-terminal
  sandbox before starting its session, both from the TUI and `openrua connect`.
  This also works when the selected coding agent is already signed in and no
  robot configuration exists yet. Preparation uses the selected ROS distro
  and agent version, streams build output, retains failure logs, and reuses
  completed images on retry.

## 0.21.1

- Claude Code loads project skill guidance through a native rules file even
  when the project already has a `CLAUDE.md` that takes precedence over
  `AGENTS.md`. Existing instructions and rules are retained. Codex and
  benchmark instruction paths are unchanged.

## 0.21.0

- Robot projects can accumulate and reuse native skills across conversations
  and agents. Project methods use one maintained source in `.agents/skills/`,
  with native directory links that preserve existing content and report
  conflicts. Personal skills live separately under the OpenRUA user directory
  and survive session profile cleanup. Import or promote individual methods
  with `openrua skills add`; existing files are never overwritten.
- `openrua skills` lists saved file metadata and supports `show`, `add`, and
  `policy auto|suggest|manual`. Project instructions initially allow useful
  in-task accumulation with brief feedback; settings can require suggestions
  or explicit requests. These are agent instructions, not a write barrier.
  No background review or periodic task starts automatically. Shared Codex
  conversations support native `/skills` discovery and explicit `$name`
  selection through structured skill input.
- Project sandboxes now separate HOME (`/home/robot`) from their working
  directory (`/workspace`). With the old identical paths, Claude Code omitted
  project skills and Codex classified them as personal. Save maintained files
  under the project. This applies to interactive and exec projects, for
  simulation and real robots; benchmark workspaces, HOME and prompts retain
  their existing isolation protocol.

## 0.20.0

- `exec` now uses the current directory as a persistent robot project, for
  simulation and real robots. It reads the project's environment selection
  and existing code, retains files after shutdown, and records each new run
  separately under `.openrua/runs/`. `-C DIR`, `--cd DIR` and `--workspace DIR`
  select a project; unattended first use requires `--trust-workspace`.
  `exec "<task>"` uses the saved robot, with `--robot` or the original
  `exec <robot> "<task>"` spelling for an explicit choice. `--runs-root`
  relocates records without changing the workspace. Benchmark scene selection
  with `exec --bench` also uses project files; use `bench` for fresh, isolated
  evaluation. Its prompt, starter template and per-trial workspace stay unchanged.
  A project task keeps its saved scene; an explicit task sentence replaces
  the scene's default instruction without changing its scoring predicate.
  All interactive project entry points also accept `-C` and `--cd`.

## 0.19.0

- Interactive robot work uses the current directory as a persistent project.
  A first-use trust screen offers this directory, another directory, or a new
  one; `--workspace DIR` chooses one explicitly and `--trust-workspace`
  accepts it for scripts. Existing project files and directory permissions
  are retained. Robot documentation and tools are separate under `/robot`;
  per-run config and robot logs live in the project's `.openrua/runs/`.
  Project guidance helps the agent organize code, observations and handoff
  notes. Environment selections are saved per project without credentials.
- Opening a project starts a new conversation. `--resume` and `/resume`
  search only that directory; `--all` and the picker's Tab switch include
  all projects and older records. Confirmed ended project conversations can
  continue their native agent conversation on fresh robot resources, retaining
  model and permission settings, without replaying old actions or queued work.
  The next instruction carries a reminder to inspect the current scene.
  Missing project directories keep their history read-only instead of being
  recreated during resume.
- Upgrade: `--workspace` on interactive entry points now names the project
  directory itself, which can contain existing files. Previously it named
  an empty run directory containing a `workspace/` child. Existing records
  remain readable through `--resume --all`. Recorded task and benchmark
  trials retain their fresh-workspace protocol and original starter template.

## 0.18.4

- `openrua agent` is one command: with no robot up it starts one (the
  saved robot, or `--robot`, `--sim`, `--bench`; Docker, the sign-in and
  missing images set up as `openrua` does), opens the agent's own
  terminal, and asks as the agent exits whether to turn the robot off.
  With a robot up it opens on the newest one, or the one `--name` names
  (its default is no longer `openrua`). The first word may name the
  agent: `openrua agent codex "open the drawer"`.
- The agent's own terminal opens straight to work: Claude Code no longer
  shows its first-run screens and folder-trust question in the sandbox
  (each session starts from a fresh state that has them done, with no
  cached switches), and Codex starts at all (it was given `exec`'s
  `--skip-git-repo-check`, which its interactive CLI refuses).

## 0.18.3

- `openrua robots` also lists the robots `openrua connect` connected on
  this computer (`~/.openrua/robots/<name>/`), each with the path that
  names it.
- A file of your own given to `openrua config set` (or saved from the
  setup menu) is stored by its full path: a relative one named a
  different file, or none, when `openrua` ran from another directory.
- Leaving the terminal with the session kept running points to
  `openrua --resume` to come back.
- Docs: what changed since 0.13 is now described everywhere. Ctrl+D asks
  whether to keep the session; Esc stops the turn and the arm's motion
  (the agent's own terminal stops only the agent); Docker and the
  sign-in are set up with you; a real robot's task is always your
  sentence; the cameras' live view and its API. Shared chat is no longer
  called experimental, and the README's interface table shows the
  everyday entries without `--name`.

## 0.18.2

- A new computer gets set up with you. When you start a session or
  connect a robot (or run `openrua connect`, `openrua login`) and Docker is
  missing, your user may not use it yet, or its service is stopped,
  OpenRUA says why it is needed and offers the fix, showing the commands
  and running them only on a yes. The setup menu itself opens without it. When the agent
  you start a session or connect a robot with is not signed in, it offers
  to sign it in there and then.
- `openrua login [agent]` signs your coding agent in by running the
  agent's own sign-in inside the sandbox image, so its CLI need not be
  installed on the computer: a link to open in any browser and a code.
  Each agent's manifest names its sign-in (`credentials.login`). A missing
  login now says `run openrua login <agent>`; the old hint's
  `claude login` is no longer a Claude Code command (`claude auth login`
  is).
- README: Quick start is the path from a bare computer to a robot doing
  something, with details behind links. The CaP-Bench demo walkthrough
  moved to [running-experiments.md](docs/running-experiments.md#a-first-trial-and-its-video);
  [install.md](docs/install.md) gains a Docker section and explains the
  agent's login before the images.

## 0.18.1

- The sandbox's file that lets `python3 -I` find rclpy now lists
  directories, computed when the image is built, after a robot's own
  install, instead of running code at every Python start: the form Python
  keeps ([PEP 829](https://peps.python.org/pep-0829/) deprecates `.pth`
  lines that run code from Python 3.15). A sandbox built by 0.18.0 keeps
  working; `openrua doctor` suggests the rebuild.
- Sourcing the sandbox's ROS setup (`/etc/openrua-ros.sh`) succeeds on a
  sandbox without robot overlays; it returned 1, so a command chained
  after it with `&&` never ran.

## 0.18.0

Rebuild the sandbox (`openrua doctor` gives the command): `python3 -I`
in it now finds rclpy, which changes what an agent's scripts can do in a
trial.

- `python3 -I` in the sandbox finds rclpy and the robot's own message
  packages. Isolated mode ignores PYTHONPATH, through which ROS 2 and a
  robot's overlays hand over their Python packages, and Claude Code runs
  a file it did not write that way, so an agent's script could not import
  rclpy. Rebuild the sandbox to get it: `openrua doctor` now says when a
  sandbox image was built from an older recipe, with the command.

## 0.17.0

See the robot live, and keep a real robot's run on video. Changes you may
notice: an agent manifest that names `instruction_file` is refused (delete
the line), and `openrua exec` on a real robot records its cameras unless
`--no-record` says not to.

- **See your robot live**: the browser's Cameras panel shows the robot's
  cameras a few frames a second, one camera at a time, read only while
  someone watches; `/watch` in the terminal says how to open it.
- **A real robot's run is recorded**: `openrua exec` on a real robot keeps
  its cameras, two frames a second, in the run (`--no-record` to skip;
  `--record CAMERAS` picks them), and `openrua demo` turns it into a video
  of the agent's commands beside the cameras, as for a simulated run.
- A real robot's preflight waits for its topics to arrive: the first
  `ros2 topic echo` used to give up on a topic not yet discovered, which
  stopped a real robot's `exec` or `bench` before the agent started.
- Agent manifests no longer take `instruction_file`, which nothing read:
  every workspace carries AGENTS.md, and both Claude Code and Codex read
  it. A manifest that still names it is refused; delete the line.

## 0.16.0

Two-arm robots, checked before the first real one. Changes you may notice:
`fjt_send.py` leads with `canceled` or `aborted` for a goal ended
elsewhere, and on a multi-arm machine `machine.yaml` lists each arm's
own frames, so a two-arm benchmark trial's agent sees a little more.

- **Two-arm robots**, checked on a simulated two-arm graph and with a live
  agent driving both arms: `openrua probe` drafts one `arms:` entry per
  trajectory controller (it took the first and left the rest in a
  comment); `machine.yaml` gives each arm its own base and hand frame;
  an interrupt cancels both arms' motions.
- `fjt_send.py` takes a position list that starts with a negative number
  (`-1.0,0.3,...`; argparse read it as an option), and a goal canceled or
  aborted elsewhere prints `canceled` or `aborted`, not `done`.
- In `machine.yaml`, the robot's `model` no longer carries the camera's
  comment.

## 0.15.0

The first minutes with a robot, `openrua exec`, and the browser. Changes
you may notice: a benchmark trial's agent sees a little differently
(Claude Code now reads the workspace's AGENTS.md, which gains one
sentence, and on Humble the `ros2` commands lose an error line);
`exec` and `bench` stopped by Ctrl-C record `stopped` and exit 130;
leaving the terminal asks whether to keep the session running.

- **The browser catches up with the terminal**: an Agent panel switches
  permissions and the model and lists the agent's own commands; the
  message box takes the same `/` commands; the page shows the same status
  notes (stopped robot, connecting checks, questions, a quiet minute) and
  the same notices (cancelled motions, a setting the agent refused). Both
  clients read commands, status and notices from one file, and tests fail
  when a command is added without a handler in either. In the page, a
  typed line answers the question the agent waits on, a tool shows what it
  ran (`Bash(ros2 topic list)`), and the agent's closing words show once.
- Typing a question's choice answers it in any case (`Allow` for `allow`).
- **Claude Code reads AGENTS.md in every session**: each session used to
  start from a copy of Claude's own state file, which on some machines was
  long stale and made the CLI skip AGENTS.md, so the agent could answer
  "I'm in a container, no camera" on a robot. Each session now builds its
  own state; settings still come along. AGENTS.md also says that
  /workspace is the one place kept after the session.
- **A welcome when a conversation opens**: which robot you are on, simulated
  or real, which agent is at the controls, and things to try; "Welcome
  back" when you return.
- **Files the agent saves are a click away**: a `/workspace/...` file named
  in a reply, and every file in `/files`, shows its path on this computer,
  which Cursor and VS Code open on Ctrl+click; iTerm2 and kitty draw
  pictures over SSH too.
- **Leaving asks**: Ctrl+D or `/quit` asks whether to keep the session
  (and its robot) running in the background or end it now. `openrua
  --resume` lists the sessions still running first.
- Agent manifests take a `title`, the agent's name as people write it.
- **Watch `openrua exec` work**: what the agent says and each command or
  tool it runs show as they happen, with whether each worked and how long
  it took, and a line that keeps time on what is still running; the
  outputs stay in the run's transcript.
- **You judge a real robot's run**: at the end of `openrua exec` on a real
  robot you are asked whether it did the task, and your answer becomes the
  result (`verdict: person`). Every run also keeps the agent's last words
  (`agent_final_message`), its own account of how it went.
- **Ctrl-C stops a run in order**: during `openrua exec` or `bench`, the
  agent and everything it started end, a real robot's motions are
  cancelled, a simulated scene is judged as it stands, the robot powers
  off, and the record says `stopped` (the command exits 130). A closed
  terminal or a dropped SSH connection stops it the same way, and a second
  Ctrl-C cannot cut the power-off short.
- On Humble (robosuite's own scenes, CaP-Bench, RoboCasa365), the agent's `ros2`
  commands no longer start with a Fast DDS `IP_LOCATOR Error` line: a
  simulated robot and its sandbox find each other by address there.
- `openrua doctor` with no arguments also checks your saved robot,
  simulator and benchmark, the ones `openrua` starts.
- In a source checkout, the terminal refuses built files older than
  `ui/terminal/src` and says how to rebuild them.

## 0.14.1

- **OpenRUA keeps itself up to date**: `openrua` checks PyPI at most once a
  day and, when a newer OpenRUA is out, offers to update now, skip, or skip
  until the next version, as Codex does; updating runs the installer's own
  upgrade (pip, uv or pipx), and the next `openrua` is the new version.
  `up` and `exec` print one line. A source checkout is never offered one.
- `openrua run` is gone, its pointer too.
- The README's News reads as news.

## 0.14.0

One task done by the agent on its own and recorded, on any robot, with
`openrua exec`; `openrua run` is gone. Changes you may notice:
`openrua run` now says what replaced it, `run` and `up` no longer take
`--permissions`, and `openrua bench` on a real robot runs its startup
checks first.

- **`openrua exec`**: the agent does one task on its own and the run is
  recorded under `runs/`, on a simulated or a real robot, as `codex exec`
  or `claude -p` run a coding agent without its terminal. A benchmark
  scene states its own task and judges success; a simulator's own scene
  judges success and takes the sentence given when it states none; a real
  robot's task is the sentence given (`openrua exec ./my-robot.yaml "put
  the cup on the plate"`). Like `bench`, it applies the protocol's limits
  unless the flags say otherwise. `openrua bench` runs a benchmark's task
  set this way.
- **`openrua run` is removed**: talking to the agent is `openrua`, its own
  terminal is `openrua up` and then `openrua agent`, and a recorded run is
  `openrua exec`. `openrua run` says so for one release, then goes.
- The README has a News section: releases and the paper, newest first.
- `openrua bench` on a real robot runs the robot's startup checks before
  any trial, as a session does.
- `--permissions` is an option of `openrua` and `openrua serve` only,
  where it acts; `run` and `up` no longer accept it (the native terminal
  keeps the agent CLI's own prompting).

## 0.13.0

The shared terminal behaves the way a coding agent's own does, a real
robot is connected with the coding agent doing the work, and an
interrupt stops the robot's motions too. Changes you may notice:
interrupting no longer pauses the queue, and it now cancels the goals on
the robot's motion actions.

### The terminal

- **What you send while the agent works joins the running turn**, after
  its current tool calls, instead of waiting for the turn to end: Claude
  Code takes it as a user message mid-turn (checked against the CLI: one
  turn, one result), Codex through `turn/steer`. An agent that cannot
  leaves it queued. Its message shows as joining, then joined.
- **Escape stops the turn at once** (no dialog) and the queue goes on;
  interrupting no longer pauses it. A failed turn, a lost agent, an
  unanswerable request or a stopped robot still pauses it, saying why.
- **A question takes a typed answer**: while the agent waits on one,
  what you type is the answer; Claude Code's questions accept an answer of
  your own. Codex's async questions show as questions.
- **A turn the agent starts by itself** (a background task finished, a
  Codex goal) is shown as its own, instead of being dropped and then
  counted under your next message.
- **Quiet agents**: the status line says how long the agent has produced
  nothing, past a minute; a lost agent's reason carries the last line its
  CLI wrote (an unknown flag, say).
- **Codex output reads as a person reads it**: your own message echoed
  back and empty reasoning are not shown, and a command appears once.
- **A newer agent CLI is offered at start**, at most once a day: update
  now (rebuilds the sandbox image), skip, or skip until the next version;
  a CLI older than the minimum must be updated to start. `run` and `up`
  print one line. The CLIs' own updaters are off inside the sandbox
  (`DISABLE_AUTOUPDATER`, `check_for_update_on_startup=false`); a
  manifest names where its newest release is read (`latest_release`).
- **An interrupted motion is canceled**: `fjt_send.py` and
  `gripper_cmd.py` cancel their goal on SIGINT, SIGTERM or SIGHUP before
  exiting, as `ros2 action send_goal` does, instead of leaving the
  controller to finish the motion.
- **AGENTS.md in every workspace**: two sentences pointing any agent at
  README.md and machine.yaml, read on its own by Codex and by Claude Code
  in a project without a CLAUDE.md.
- **`/permissions`** switches between asking before each command that
  changes something and running without asking; `--permissions ask|auto`
  sets how a session starts, and `openrua session configure` does the same
  from a script. Claude Code switches its permission mode; Codex sends its
  approval policy with each turn. An approval names the command it would
  run.
- **`/model`** shows the model and changes it from the next request.
- **The agent's own commands**: what the agent lists (Claude Code's
  `/compact`, `/clear`, skills and custom commands) completes after `/` and
  goes to the agent as a message; Codex's `/compact` and `/clear` run as
  its own terminal runs them. `/help` lists them. After `/clear` the session
  follows the new native conversation.

### Real robots

- **`openrua connect`** (or "Connect a real robot" in the first-run
  menu) opens a session whose terminal reaches this computer's docker,
  network and devices, working in the robot's folder
  (`~/.openrua/robots/<name>/`: `robot.yaml`, `driver/`, `cameras/`,
  `CONNECT.md`). The agent asks before each command that changes
  something. Its `check.py <step>` asks OpenRUA to check a step on the
  host: `host`, `drivers`, `probe` (the graph into `robot.draft.yaml`),
  `config`, `robot` (started twice from `robot.yaml`, checked against
  it), `done`. The status line shows each step's result. When `done`
  passes, the session moves to the robot's own terminal and the same
  conversation goes on there; `robot.yaml` becomes the default robot.
- **Drivers on the same computer are found**: on the host network a
  sandbox speaks UDP only (Jazzy through `FASTDDS_BUILTIN_TRANSPORTS`,
  Humble through a Fast DDS profile), since containers there share the
  host's addresses but not its shared memory, and found nothing of a
  driver in another container. The same holds for `openrua probe --host`.
- A session's owner may add operations of its own
  (`POST /api/actions/<name>`), and may move the conversation to new
  resources between turns without pausing it.
- **A real robot's startup checks**: `backend.startup_checks` lists what
  has to be true before the robot starts (its controller answers, its
  devices are plugged in), each a command on this computer with the fix a
  person applies when it fails. They run before every session and in
  `openrua doctor`; one that fails stops the start and lists every failed
  check with its fix, and where to go on connecting the robot if it
  changed. `openrua connect` has the agent write them.
- **An interrupt stops the robot too**: Escape or `/interrupt` stops the
  agent's turn through its own CLI, as before, and now also asks the
  robot's motion actions (each arm's trajectory and gripper ports, the
  planner's move action) to cancel every goal, so a motion stops whatever
  started it: a tool, a script of the agent's own, or a command Codex
  keeps running after its turn is interrupted. The terminal says which
  actions canceled and names any that did not answer. It is not an
  emergency stop.

## 0.12.0

The sandbox and the session around a real robot, from the same first
real-robot day.

- **Agent CLI versions**: Claude Code 2.1.198 and later require Node 22;
  the manifests installed Node 20, so npm quietly installed 2.1.197,
  which exits on `--autocompact`. Both manifests install Node 22. An
  unpinned build installs the release current at build time (it no
  longer reuses an older build's layer), prints each CLI's version, and
  is checked under a candidate tag before it replaces the image. A
  manifest may name `min_version` (Claude Code: 2.1.251); a build, a
  session or a trial with an older CLI is refused with the rebuild
  command. `doctor`'s rebuild hint carries a configured pin.
- **A robot's own interfaces in the sandbox**: `backend.sandbox_install`
  installs what the agent needs to speak the robot (vendor messages, the
  ros2 control CLI) when `openrua build sandbox --robot <file>` builds
  that robot's own sandbox image; a ROS workspace under
  `/opt/openrua/overlays/<name>` is sourced in every shell.
- **A robot's own driver images**: `backend.build` names the images a
  launch command uses and the directories they are built from, as docker
  compose's `build:`; `openrua build driver --robot <file>` builds them.
  Starting a session builds what is missing: the driver images, and the
  robot's own sandbox when it declares `sandbox_install`. `doctor` checks
  the driver images.
- **What the agent can reach**: three limits, `internet` (`open` or
  `model-only`), `web_search` and `account_connectors` (the claude.ai
  connectors and synced skills and plugins, the ChatGPT apps). A session
  you start (`openrua`, `run`, `up`, `serve`) sets none of them: no proxy
  starts and the agent CLI behaves as you have it set up; a simulated
  robot's sandbox reaches the internet through `openrua-internet`, a
  network only OpenRUA's sandboxes join. A benchmark trial applies its
  config's `protocol.limits`, by default all three. `--internet`,
  `--[no-]web-search` and `--[no-]account-connectors` set them on any of
  these commands. Codex's `web_search` option is replaced by the limit.
  Codex's app-server runs with full access and no longer warns about
  bubblewrap.
- **Proxy**: started only for `internet: model-only`, one standing proxy
  per whitelist (`openrua-proxy-<hash of its hosts>`). The image holds no
  whitelist; each proxy is given its hosts when it starts, so switching
  agents needs no rebuild and never replaces a proxy in use. `openrua
  build proxy` takes no `--agent`; `doctor` only warns when the image is
  missing.
- **The session record**: `$HOME` is `/workspace` again, so whatever the
  agent writes under `~` stays in the record; ROS logs and the pip and
  npm caches go to `/home/robot` (`ROS_HOME`, `XDG_CACHE_HOME`,
  `npm_config_cache`). A session writes `provenance.json` (OpenRUA
  version and commit, the robot config's hash and repository commit,
  images, the agent CLI's version, the limits).
- **Real robots**: no saved simulator or benchmark default applies to a
  real robot. A launch command runs in its file's directory
  (`backend.cwd`); shutdown sends SIGINT, SIGTERM and SIGKILL with
  `backend.stop_timeout_s` between them. When the robot's resources end
  on their own, the session says so, records it and holds the queue.
- **Pauses say why** in the terminal and the browser; leaving the
  terminal says the session (and robot) keeps running and how to end it.

## 0.11.0

What a machine is now comes from its config, not from OpenRUA's
simulated Panda. Seen on the first real robot (a Franka Panda with a
Robotiq 2F-85, a wrist ZED Mini and a RealSense D405): the workspace told
the agent things true only of the simulated Panda, and the agent acted on
them.

- **Grippers** are declared by their command interface and what their
  driver does: the robot type writes `unit` (m or rad), `open`, `closed`,
  `max_effort` and, when known, the `joint` reporting the position; the
  simulator's embodiment or the real robot's instance writes
  `holds_partway` and `effort_honoured`. The old `open_m`, `closed_m`,
  `stops_at` and `control.gripper.open_threshold_m` fail with the rewrite.
  The bridge closes on a goal nearer `closed` than `open`, which keeps
  every bundled behaviour and works in either direction and unit.
  `gripper_cmd.py` takes `open`, `closed` or a position, and `--arm`.
- **Cameras** have types: `configs/cameras/<type>.yaml` (or a file next
  to the robot's) says where a camera's color, intrinsics and depth
  topics are and the depth encoding. A bare name is the simulation
  bridge's own type, `openrua-sim`; a real robot lists each camera with
  its type and mount, or `[]`. machine.yaml has one entry per camera with
  its exact topics; preflight checks every declared camera; `cam_snap`
  takes a camera name and gives up after a timeout; `px2world` reads the
  optical frame from CameraInfo and the world frame from `frames.world`.
- **Simulation stays with simulators**: a simulated machine's
  machine.yaml has a `simulation:` section (clock, camera rendering,
  trajectory tolerance, base command policy and queue depth), and
  observations no field can say are `notes:` by manifest kind, written by
  the robot type, simulator, embodiment, benchmark scene or real
  instance. robosuite's observations moved out of the generic docs into
  its file; a test keeps simulator words out of the workspace template.
- **The agent checks declared facts** and writes differences to
  `machine-discrepancies.yaml` for a person to fold into the config.
- **probe** reads typed topic and action lists, takes the arm's joints
  from its trajectory controller and the gripper's from its controller,
  the planning group and hand from the SRDF, and drafts one camera per
  CameraInfo; what only the owner knows stays TODO and fails validation.
- **Tools**: `fjt_send` prints the largest gap between target and joint
  state after the result, and takes `--arm`; `ik_move --at tcp` refuses
  to guess a missing TCP offset. A machine without joints lists no
  `/joint_states`.
- **Real robots**: the agent gets the proxy address its sandbox can reach
  (it got the container name, which does not resolve on the host
  network), and startup no longer announces a booting simulator.
- **Panda defaults removed**: a robot names its own frames, simulator
  bodies and planning group; a missing one is an error, not a silent
  Panda name.
- Startup evidence regenerated for all four offered environments; the
  check now also asserts the declared gripper joint.

## 0.10.21

- Fix ROS discovery inside a container on Humble images (robosuite's own scenes, CaP-Bench, RoboCasa365). The Fast DDS initial-peers profile that stands in for `ROS_STATIC_PEERS` replaced the default multicast peer, so processes in one container never discovered each other: in the robot container, robot_state_publisher and move_group received no `/joint_states` or TF from the bridge, which left the TF arm chain unpublished and MoveIt's floating base at the origin; in the sandbox, two of the agent's own nodes could not talk. The profile now keeps the multicast peer next to the static ones. Jazzy images (LIBERO-PRO) were not affected.
- With MoveIt now following the bridge's world->panda_link0 transform, every robosuite scene plans in `world`: the simulator declares `planning.planning_frame: world`, as does RoboCasa365 for its PandaOmron. LIBERO-PRO's own override from 0.10.20 is no longer needed and is removed. On Humble scenes this changes what agents see: IK poses and FK results are in world coordinates instead of the arm base's, and TF lookups to the hand now succeed.
- The workspace perception docs no longer warn that the TF arm chain may be disconnected; the IK tool's comment points to `machine.yaml` for the planning frame.
- The startup check now also compares the hand's FK pose with its TF pose in the declared planning frame (within 5 mm), which needs a connected TF chain. With the old profile it fails on CaP-Bench waiting for TF from `world` to `panda_hand`; all four offered environments pass and their evidence is regenerated with both agents.

## 0.10.20

- A benchmark can now set the frame MoveIt plans in for the robots it loads (`scenes.robots.<type>.planning.planning_frame`), over the robot type's value. LIBERO-PRO sets `world`: in its world MoveIt reads IK poses and returns FK in world coordinates, while CaP-Bench and RoboCasa365 use the arm base. Previously every Panda declared `panda_link0` and the workspace docs said the planner always works in the arm base, so on LIBERO-PRO an IK request in arm-base coordinates aimed at the wrong point and often failed with -31.
- The workspace action docs no longer state a fixed planning frame; they point to `machine.yaml` `planning.planning_frame`. Checked live on LIBERO-PRO: the FK pose of the hand matches its TF pose in the declared frame to 0.1 mm. Startup evidence regenerated for all four offered environments.

## 0.10.19

- Style the terminal the way a coding agent's own terminal reads: the header names the session and the robot it is on (robot, simulator, benchmark scene, agent and model, task), your instructions carry a `❯`, agent text and each tool call carry a `⏺` coloured by phase (working, completed, failed), a tool call shows its command and the first three lines of its output folded under `⎿` with a count of the rest, and `/tools` opens or folds the whole output. Long lines are cut to the terminal width while folded and wrapped when opened.
- The status line shows an animated `Working…` with elapsed time, a green `✓ Ready`, a yellow `‖ Paused` with the next step, and yellow warnings for a disconnected agent, pending questions and an unconfirmed send; a failed, interrupted or uncertain turn is marked in colour under the instruction it belongs to. The shortcut line is dimmed and turns yellow while the service is unreachable.
- Sessions started from this version record the robot, simulator, benchmark, scene and task names in their retained state so the header can show them; older sessions show the header without them. Colours use the terminal's own 16-colour palette.

## 0.10.18

- Open TUI dialogs (`/files`, `/tools`, `/queue`, `/questions`, confirmations, text editing and file previews) below the transcript in the input's place, the way a coding agent's own menus appear, instead of in a framed overlay drawn over the conversation. Nothing is covered; Escape closes the open dialog and never doubles as interrupt; a menu that opens an editor returns when the editor closes.
- Text previews now scroll: a window of lines sized to the terminal, moved with the arrow, page, Home and End keys, with the position shown. Previously the whole file was drawn and cut at the overlay height, and the scroll keys did nothing on the main screen.
- Checked with the Node test suite against the real local service and in a pseudo-terminal with the actual TUI. Session, API and workspace reading are unchanged.

## 0.10.17

- Draw every TUI dialog (`/files`, `/tools`, `/queue`, `/questions`, confirmations, text editing and file previews) inside a bordered frame padded to its full width. Pi composites an overlay only over the columns it covers, so the conversation showed through on both sides of an unframed dialog and the two were hard to tell apart. The frame caps its own height so its bottom edge is always drawn.
- Checked with the Node test suite against the real local service and in a pseudo-terminal with the actual TUI. No session, API or workspace-reading behavior changed.

## 0.10.16

- Parse robot descriptions returned by native ROS topic echo by removing its trailing document separator before XML parsing. Previously, valid published URDFs could silently leave joint and frame fields empty in the draft.

- Preserve the explicitly selected ROS distribution in standalone robot profile drafts instead of always writing Jazzy. Read-only graph probing no longer depends on a running model proxy; host, static-peer and discovery-server connection settings still use the shared native network configuration.

## 0.10.15

- Stop robot profile probing when a topic, action or service query fails, preserving the native error or timeout output instead of printing an incomplete profile as a successful result. Missing optional robot descriptions still produce a draft with TODO fields.
- Clarify ROS domain and distribution selection when probing, and correct the real-robot example to distinguish interactive graph readiness from trial preflight checks.

## 0.10.14

- Keep tool invocation details alongside returned output in the TUI and browser. Completed calls no longer replace their command or arguments with the result; empty outputs and later status updates retain the original details. Reconnecting reconstructs both sections from recorded events.

## 0.10.13

- Show a temporary TUI connection loss as disconnected and retrying instead of leaving a stale working/ready status. Restore the current session status after reconnection without clearing drafts or local notices, duplicating tool output, or resending instructions.

## 0.10.12

- Show Claude Code tool results as completed or failed, with expandable native text output, instead of leaving finished calls labeled as started. Results remain tied to the original tool and turn; duplicate or unrelated results cannot complete a later call.
- Image payloads stay in native records rather than being printed as encoded data. Tool completion does not imply that the agent turn or robot task succeeded. Existing stored conversation events are not rewritten.

## 0.10.11

- Send the configured hand link in IK starter-tool requests, so hand and TCP targets refer to the documented frame instead of an implicit planning-group tip. Native Panda IK/FK checks reproduce a 45-degree hand orientation error with the implicit tip and zero error with the explicit hand link.
- This reviewed starter-tool fix updates newly seeded workspace templates. Existing workspaces and historical releases remain unchanged; no grasp strategy or agent workflow is added.

## 0.10.10

- Decode depth pixels using the native ROS image encoding, byte order, and row stride. The coordinate starter tool accepts REP 118 float meters and raw integer millimeters, rejects invalid layouts and depths, and preserves raw saved arrays with accurate unit documentation.
- This reviewed starter-tool and unit-documentation fix updates the template for newly seeded workspaces. Existing workspaces, recorded trials, and historical release templates remain unchanged. Camera topic/frame naming and aligned depth calibration are still required; no perception strategy or agent workflow is added.

## 0.10.9

- Real-driver trial preflight no longer requires the simulator clock or forbids unlisted gripper interfaces. Explicit empty camera lists omit camera checks and the generated camera entry in `machine.yaml`; declared joint and control interfaces remain checked.
- Clarify that interactive startup waits for graph visibility while trial preflight checks declared interfaces. Software ROS checks cover valid profiles and rejection of an incorrect joint name; the bundled benchmark checks and manifests remain unchanged.
- Save robot resource metadata as complete snapshots. Concurrent readers retain the previous record until replacement, and failed writes preserve it instead of leaving an empty or partial state file.

## 0.10.8

- Pass the selected ROS domain to real-driver launch commands on the host and in driver containers, matching the sandbox instead of inheriting a different host default. Externally managed drivers remain unchanged.
- Document native Fast DDS configuration for same-host containers with separate IPC namespaces, with a UDP profile and bounded software-graph lifecycle verification.

## 0.10.7

- Offer the Panda / robosuite / LIBERO-PRO combination in guided setup after checking its default scene, camera and joint streams, and trajectory interface in freshly built Jazzy images. Selection and image preparation use the existing configuration contracts; no task-specific control logic is added. The evidence covers environment startup, not model-task success or every benchmark task.

## 0.10.6

- Publish session connection files atomically so reconnecting clients cannot read incomplete JSON. Keep credentials private, refuse to overwrite another session owner, and clean up unsuccessful writes.
- Include the ROS readiness deadline fix from 0.10.5, whose release validation caught this connection-file race before publication.

## 0.10.5

- Enforce the real-backend ROS readiness deadline even when a probe command stalls. Stop the owned probe process group, preserve its diagnostic output, and cap polling sleeps to the remaining time. This does not stop an externally owned robot driver.

## 0.10.4

- Honor native multiple-choice questions in the keyboard TUI. Toggle choices with Space or Enter, optionally write a custom answer when the native agent allows it, and confirm before sending. Escape cancels without replying.
- Normalize Kimi question capabilities into the existing shared `multiple` field and an optional `allow_other` flag. Browser forms also support explicit custom answers. Native permission decisions remain single choice and are never answered automatically.

## 0.10.3

- Parse the documented `ik_move.py --at tcp` option correctly, keeping its value separate from pose coordinates and duration. Clarify that targets use the planning frame.
- Return a nonzero status from `fjt_send.py` for rejected, aborted or failed trajectories, preserving the native diagnostic instead of reporting shell success. IK forwards that exit status.
- Correct workspace documentation: benchmark completion ends trial resources, while a shared-chat reply leaves the session available for subsequent messages.
- These intentional starter-tool and documentation fixes change the workspace template hash for newly seeded workspaces. Existing workspaces and recorded trial hashes are untouched; use the original release or commit to reproduce an earlier template. No grasp strategy or agent workflow is added.

## 0.10.2

- Keep CLI status and event inspection available when a shared service has stopped or its endpoint is invalid. Read retained records without changing the queue or resources, warn that recorded execution state may be stale, and preserve JSON output and event cursors. Sending, resuming and ending still require the live service.

## 0.10.1

- Resolve manually entered agent manifests in keyboard setup before offering authentication choices. External API-capable plugins can be configured without borrowing another agent's key path; switching agents preserves unsaved model and authentication choices until the user explicitly saves.

- Preserve custom benchmark file paths during session startup instead of replacing them with an internal benchmark name.
- Open the default TUI for explicitly configured custom robot, simulator or benchmark profiles after validation and preparation, without forcing them into the tested bundled-environment menu. Saved custom defaults follow the same path; guided setup remains restricted to tested bundled combinations.

## 0.10.0

- Add an experimental external Kimi Code 2.1.1 plugin with a pinned installation and explicit Moonshot API profile. Shared chat uses the native local server and prompt-correlated transcript states, retaining OpenRUA's existing queue, permission prompts, exact-session resume and failure pause. Native container lifecycle checks use a synthetic local provider; subscription reuse and robot-task performance remain unvalidated. Kimi is not added to default setup options.

## 0.9.1

- Read a fresh session snapshot after message submission instead of reusing an earlier in-flight poll. Newly queued instructions now appear immediately in the queue menu, and a failed poll does not block the next refresh.
- Document a bounded real-provider file task through the experimental ZCode container plugin. Robot-task performance and subscription reuse remain unvalidated.

## 0.9.0

- Add keyboard authentication selection to setup. Native CLI login remains the default; API billing requires an explicit choice and a private key file path. Choices stay separate per agent, unsupported plugins do not offer API mode, and invalid selections cannot save defaults or start resources.
- Preserve explicit user authentication when composing benchmark configurations. Schema-generated native defaults no longer silently replace an API choice; authentication actually written in a benchmark retains its documented precedence.

- Add an experimental ZCode external plugin example with a pinned official source build, explicit BigModel API profile, and native shared-conversation adapter. Container lifecycle checks use a local model fixture; subscription reuse and robot-task performance remain unvalidated. The example is not a bundled setup option.

## 0.8.1

- Support explicit Claude Code API authentication through `config set --agent claude-code --auth api --api-key-file ...`. The native CLI reads a private session-local key through `apiKeyHelper`; subscription credentials are not mounted, and keys stay out of launch arguments. The same configuration works for shared chat, native terminal sessions, and benchmark trials. Native login remains the default.

## 0.8.0

- Add explicit Codex API authentication through `config set --auth api --api-key-file ...`, shared by interactive and benchmark startup. Native login remains the default; API profiles omit subscription credentials, and unsupported plugins reject the selection before updating defaults. Local checks do not spend tokens or validate quota.
- Let agent plugins prepare native profiles and inspect local login material for discovery and doctor. Custom layouts can share credential and refresh-lock directories without adding vendor-specific logic to the runner. Local checks do not authenticate online or switch billing sources.

## 0.7.1

- Retain the shared service endpoint when abnormal exit cannot confirm resource shutdown. This keeps `clean`, including `clean --all`, from deleting the session's files until the remaining resources have been inspected. Successful shutdown still removes the endpoint and preserves the conversation and workspace.
- Add a lifecycle regression covering two clients, queued execution, reconnection, shutdown, offline file access and explicit deletion, using real local HTTP, SQLite and a controlled child process. This verifies session behavior, not model or physical robot performance.
- Include the development-only ZCode conversation adapter and its documented validation limits. Kimi Code and ZCode are not yet selectable product integrations.

## 0.7.0

- Browse retained workspace files with `/files` after opening an ended or unavailable conversation through `/resume`. The same keyboard directory, text and image viewers now work without restarting the robot or agent.
- Use the recorded workspace path, including external directories. Missing files leave the transcript accessible. The temporary local viewer rejects mutation requests, preserves the existing file access restrictions, and closes when the history screen exits.
- Verify archived file browsing through a real terminal in the isolated distribution check, alongside Python and terminal integration tests. Image rendering still depends on terminal support; saved observations are not a live video feed.

## 0.6.0

- Make the Pi keyboard terminal the default for `openrua`, setup, history, and `chat --tui`. Remove the Textual frontend and dependency. Ordinary installation now includes the terminal runtime; `[pi]` and `[tui]` remain compatibility extras.
- Use Enter to send, Ctrl+J for newlines, slash commands for tools/files/queues, and keyboard selectors for configuration and confirmations. Ctrl+D on an empty input detaches. No mouse is required.
- Discover native Claude Code and Codex file-based logins and create absent OpenRUA profile aliases on launch, without copying OAuth credentials. Explicit profile paths, native environment overrides, and existing account directories are preserved. Doctor shows the effective credential source; cached files do not prove that a login is still valid.
- Avoid repeating a native error when it arrives as both a message and a final turn result.
- Keep browser/plain CLI startup independent of terminal runtime checks. Synchronize installation, tutorials, keyboard references and package validation with the new default.

## 0.5.0

- Browse saved workspace files from either terminal frontend without sending agent instructions. Pi uses its keyboard selector, scroll view and image component; the default TUI previews text and shows image metadata. Both reuse the existing read-only workspace API.
- Preserve the chat draft while browsing. Refresh changed files, report missing/oversized paths, and reject symlinks through the existing server checks. Image rendering depends on terminal support; offline history remains transcript-only.
- Check Docker daemon access and reject missing, empty or non-file credentials in readiness reports. Login-file presence is explicitly separate from authentication and quota. Existing images and shared proxy containers are not automatically replaced.
- Give README readers separate TUI and benchmark/demo entry points. Explain How it works through the paper’s workspace-as-harness, file-I/O perception and coding-based control.

## 0.4.3

This release includes the startup and diagnostic changes prepared for 0.4.2.
The 0.4.2 publishing gate caught a test that relied on a pre-existing Docker
network; no 0.4.2 package was published. Proxy integration tests now create
and clean up isolated networks and use unique container/image names, so they
exercise the same behavior on a clean CI runner and a development machine.


### Fixed

- Proxy startup verifies Docker network membership before returning a URL and
  preserves Docker's original errors on failed startup or attachment. An
  existing proxy is never replaced to repair another session's startup.
- Readiness checks inspect the standing proxy container separately from the
  image, so rebuilding an image cannot hide its older running policy. Warning
  repair guidance is now visible in text reports as well as JSON.
- Missing Docker labels use legacy aggregate metadata correctly instead of
  interpreting `<no value>` as an agent hash.

### Changed

- Guided setup adds Panda in the native robosuite Lift scene and in CaP-Bench,
  each backed by real startup, reset, camera, joint-state and no-op trajectory
  checks. The existing RoboCasa365 entry remains available.
- Environment validation accepts native scene names without a benchmark task
  instruction, and checks agent executables through their plugin manifests
  rather than a fixed list of CLI names.
- README and GitHub citation metadata link to the published OpenRUA paper.

### Scope

The new environment records cover their default scenes with existing agent
sandbox images. They do not establish model task success, every benchmark task,
physical deployment, or an entirely fresh machine installation. Shared-proxy
policy changes still require an explicit maintenance step after affected
sessions end; ordinary startup does not interrupt them.

## 0.4.1

### Fixed

- Robot, simulator and benchmark fields now filter linked, tested combinations
  instead of offering an arbitrary cross-product of registered names. Recorded
  RoboCasa365 startup, reset, ROS observations and no-op trajectory checks back
  the initial guided entry. Other profiles remain available through explicit CLI options.
- Invalid setup selections cannot overwrite saved defaults. Clearing a benchmark
  stays cleared during checks and subprocess launch. Mismatched benchmark and
  simulator selections fail before touching resources.

### Changed

- Prepare and start builds missing simulation, sandbox and proxy images for the
  selection, with progress, retained logs and retry. Existing images are reused.
  Save and check remains read-only with respect to images and running resources.
- The same preparation path serves Textual, Pi, and root CLI/browser launches.
  Low-level up, run and serve retain explicit preparation behavior.

## 0.4.0

### Added

- Optional Pi terminal, started with `openrua --tui pi` after installing
  `openrua[pi]`. The default Textual frontend remains available.
- Keyboard configuration and searchable `/resume` history, reusing the existing
  configuration, readiness checks, background launcher, and retained sessions.
- Pi slash commands for tool expansion, queue edits/withdrawal, agent questions,
  interruption, queue continuation, explicit end, and client detachment.
- Prepared frontend resources and licenses in wheels and source archives;
  the optional Node runtime is installed by pip, without a system Node requirement.
- Build manifest verification and clean-install pseudo-terminal checks alongside
  session integration tests and the existing Python/browser CI jobs.

### Scope

Pi uses the shared execution service and native agent plugins; it does not add
an agent loop. Linux x86_64 packaging, simulated keyboard input, and local
pseudo-terminal startup are verified. Real-terminal IME/SSH behavior and live
model/robot interaction still need user trials. Secret inputs and resolving
unknown execution results use existing clients. Agent/model hot switching
and persistent multi-panel layouts remain deferred.

## 0.3.0

### Added

- Unnamed product launches create unique session IDs automatically. History
  titles use the first user instruction, without an extra model call.
- `/resume` searches history from both the setup form and chat. `--resume [ID]`
  opens the selector or a specific conversation; live sessions reuse their
  existing execution owner and native conversation.
- Ended or unavailable conversations can be inspected read-only in the TUI.
  Selection never starts a robot, replays a task, or changes retained state.

### Changed

- Bare `openrua` now prepares a new session instead of implicitly reconnecting
  to a fixed default name. Use `/resume` or `--resume` to find earlier work.
- Explicit `--name` and existing named directories remain compatible. Native
  `run`, foreground `serve`, and administrative subcommands keep their defaults.
- README, installation, terminal guide, walkthrough, and CLI reference document
  the same new-session and history behavior.

### Scope

Automated checks cover legacy history, distinct generated IDs, live-owner
reconnection, stale endpoints, read-only transcripts, and local slash commands.
The web UI still represents one live session; select it with
`openrua --gui --resume ID`. Restarting ended execution owners, renaming history
entries, and migrating native agent conversations remain outside this release.

## 0.2.0

### Added

- `openrua` opens a setup form for a new shared session or reconnects to the
  named running session. `--gui` and `--cli` select browser or plain text chat.
- `--setup` edits the same validated `config.yaml` used by `config set` and
  direct file edits. The form reports missing preparation without automatically
  building images, logging in, or submitting robot tasks.
- Background startup reuses the existing `serve` command, waits for its API,
  retains startup logs, and prevents competing startup attempts.

### Changed

- TUI dependencies are included in the default installation. The `[tui]` extra
  remains accepted for compatibility. Administrative commands still import the
  interface lazily.
- Configuration updates preserve unrelated fields and use a lock and atomic
  replacement; `config set --bench null` clears the benchmark default.
- README, installation, shared-session walkthroughs, command reference, and
  architecture documentation describe the same startup and configuration paths.

### Upgrade and scope

Install with `pip install -U 'openrua==0.2.0'`. Existing native-terminal and
benchmark commands keep their behavior. Closing a shared client leaves its
service running; explicitly end it to stop resources. Retained names are not
reused automatically, and startup flags cannot reconfigure a running session.

Tests cover shared configuration, headless setup interaction, real child-process
startup and API readiness, duplicate startup, and retained failure output.
These additions do not establish physical-hardware reliability or execution-owner
crash recovery. In-session agent/model switching remains outside this release.

## 0.1.0

This release adds shared robot conversations and an optional terminal UI while
preserving the original native-agent terminal and benchmark commands.

### Added

- A local session service (`openrua serve`) with a persistent message queue,
  retained execution events, and native conversation adapters for Codex and
  Claude Code. Multiple clients can submit instructions to the same queue.
- Browser chat with streamed replies, tool output, pending agent questions,
  queue editing and withdrawal, interruption, and explicit queue resumption.
- Read-only browsing and previews of saved workspace images and files.
- An optional chat-first TUI (`openrua chat --tui`), using the same session API.
  Install it with `pip install 'openrua[tui]==0.1.0'`.
- Plain CLI chat and session-management commands for reconnection, status,
  queue operations, and reconciliation of unknown execution outcomes.
- Real-robot task startup without requiring a benchmark configuration.

### Changed

- Ending an interactive session retains its workspace and records. Deletion is
  a separate explicit operation. Closing a shared chat client leaves the
  execution service running.
- Interrupted, failed, or unknown execution pauses the queue and retains pending
  instructions. Restarting that queue requires an explicit action.
- Resource shutdown is handled by the process that owns the robot and native
  agent. Partial shutdown failures remain visible and retryable.
- The default Codex reasoning-effort setting is now high, matching the existing
  Claude Code manifest. Explicitly configure effort when reproducing older runs.

### Fixed

- Native terminal entry points retain the selected agent plugin and version.
- Resumed trials that exhaust their execution budget are no longer discarded
  as quota-limited runs.
- Workspace starter-tool indexing and its corresponding template fingerprint
  are consistent. Existing trial fingerprints remain unchanged.
- CLI reference generation is consistent across supported Python versions.

### Upgrade and validation

Install with `pip install -U 'openrua==0.1.0'`, or use the `tui` extra above.
Run `openrua doctor` for your chosen configuration and rebuild any images it
reports as stale. Follow `examples/shared-session.md` for a complete shared
session walkthrough.

Automated checks cover supported Python versions, the shared HTTP/SQLite
session lifecycle, browser interactions, and terminal interactions. A live Codex
simulation conversation has been exercised. Claude Code's conversation adapter
has protocol and error-path coverage, but successful live model turns have not
yet been validated. Physical hardware has not been validated.

Shared interfaces remain experimental within this regular release. The TUI
currently attaches to a separately started service; a single-command default
TUI, in-session agent/model switching, a TUI file panel, and a dedicated mobile
app are not implemented. Client reconnection does not provide execution-owner
crash recovery or a native-agent TUI handoff.

Older releases are recorded in [GitHub Releases](https://github.com/terminalworld/OpenRUA/releases).
