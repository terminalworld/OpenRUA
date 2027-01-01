---
summary: Keep a robot coding project in your directory and continue it across conversations
read_when:
  - You want to continue yesterday's robot programs in a new conversation
  - You want to choose a workspace or resume conversations for one project
---

# Robot projects

Open OpenRUA in the directory where you want to work:

```sh
mkdir cup-sorting
cd cup-sorting
openrua
```

The first time, the terminal shows the full directory path and asks whether
you trust it. Your coding agent can read, change and execute files there;
OpenRUA also stores the project's environment selection and run records.
Choose **Yes** to use it, choose another directory, create a directory, or
quit. Trust is remembered for that exact directory, not its parent or children.
Use `openrua -C /path/to/project` (also `--cd` or `--workspace`) to select a different directory.
For a noninteractive launch, explicitly accept it with `--trust-workspace`.

Then select a robot and start as usual. Your directory is mounted directly
at `/workspace` in the agent's terminal. OpenRUA preserves its permissions
and existing files. It adds project guidance to `AGENTS.md` once, retaining
any existing instructions. Project settings and run records live under
`.openrua/`. You can start here without running `init` first.

## Hand the project to another agent

Try it in simulation with [two camera views](../examples/first-view.md)
and [a depth measurement](../examples/panda-observation/README.md).

Open the same directory in Codex or Claude Code. Ask it to find the last
working camera check, run it against the current setup and explain any
missing streams. Keep the program, its prerequisites and one example command
together. A new conversation can then reproduce the check from files alone.

On first setup, OpenRUA adds a small `CLAUDE.md` that imports `AGENTS.md`
unless the project already has `CLAUDE.md` or `.claude/CLAUDE.md`. If you
maintain your own instructions, link the shared guidance where it fits.
The same files work with your own ROS 2 environment. For a prepared sandbox
use `openrua` to [open the agent's own terminal](../examples/first-task.md).

Record what each program changes. Reading a camera, restarting a driver
and calibrating a gripper require different conditions. Keep the verified
procedure near the program and dated observations in the run record.

## Prepare files without opening a session

Use `openrua init` in the project or `openrua init DIR` to prepare a different
directory. Version 0.36.0 adds in-place setup. It needs no agent login, image build or running robot.

In a terminal, choose an existing robot configuration in the project, a
simulation or **Empty project**. Review your choice before saving. With no
terminal and no environment selected, OpenRUA adds just the project guidance
and ignore rules. To select a simulation directly, run one of these commands
in the project you want to prepare.

```sh
openrua init --robot panda --sim robosuite
openrua init --bench libero_pro
```

For a nonempty directory, confirm trust before OpenRUA reads project settings.
In a script, use `--trust-workspace` only for a directory you trust.
Running `openrua init` again uses the saved environment and refreshes its
camera topics. To pick another agent for one launch, use `openrua agent codex`.
Plain `openrua` uses your configured default agent if you saved only an environment.

## Save a project environment

Use the setup screen or save explicitly:

```sh
openrua config set --robot panda --sim robosuite --agent codex
openrua build
openrua
```

This copies the selected bundled robot and simulator declarations, including
required build files, into `.openrua/configs/` in your project. Edit these maintained
files to change your scene or control configuration. Selecting a benchmark
also copies its declaration and dependencies. Existing files are retained.
Project settings store paths relative to this directory; YAML references
resolve relative to the file that declares them. Commit the maintained files
and `.openrua/settings.json` together. `.openrua/requirements.txt` records the
OpenRUA version used when the project was first saved; install it with
`python -m pip install -r .openrua/requirements.txt`. Update that dependency
explicitly when you choose to upgrade the project.

The project's `.openrua/configs/` files are editable inputs, not a cache.
Saving another agent or model retains existing configuration paths, including
files you keep in your own directory layout.

Command-line overrides on ordinary launches and `exec` apply to that run only.
Use `config set` or the setup screen to save choices. `config show` displays
this project's settings. Personal agent preferences and authentication use
`openrua config set --user`; they never select another project's robot.

For a real robot, run `openrua connect` here. Its `robot.yaml`, `driver/` and
`cameras/` are maintained in this project, from the first connecting turn
through later robot work. `--dir robot` selects a subdirectory inside the
project. See [connect](connect.md).

If you already have a complete `robot.yaml` and its driver files, choose
**Real robot** and select that file. You can
also save the selection explicitly:

```sh
openrua config set --robot ./robot.yaml
openrua
```

Keep the configuration, drivers, camera files and `.openrua/settings.json`
together when moving a project. Use Git or an archive tool that preserves
executable permissions. A folder containing only adaptation files needs its
configuration selected once; a complete project already remembers that choice.

Copying the project preserves maintained inputs. A new machine still needs
the declared software dependencies, authentication and its own workspace
trust. Session history remains local to OpenRUA's user directory.

## Check a project after upgrading

From the project directory, run this on the computer where you installed
the new version of OpenRUA.

```sh
openrua config check
```

The check reads the saved environment, personal preferences, benchmark
overrides and agent manifest. It leaves your files alone, including the
version in `.openrua/requirements.txt`. A difference in version numbers
alone does not require edits. If you trust a new copy of the project,
`openrua config check --trust-workspace` grants access for this check only.

Configuration checks leave your programs alone. In a Git project, use
`git grep -n -F /robot/tools/` to find tracked scripts or instructions
that still call the old bundled programs. [Review the project paths](#run-your-project-programs)
before running them.

To check a particular robot file before saving a choice, run
`openrua config check --robot ./robot.yaml`. To check just your personal
preferences, run `openrua config check --user`.

If the terminal finds a problem when you open a saved project, edit the
file in another window and select **Check again**. A successful recheck
stops there. You decide when to start a session. For project errors,
**Get a prompt for my coding agent** exits and prints a request you can
paste into your own agent in that directory. Review its proposed changes
and the resulting diff. OpenRUA does not send the request or edit the files.

| What you see | How to continue |
| --- | --- |
| `robot`, `simulator` or `benchmark` in personal settings | Note the choices, remove just those keys and keep your agent preferences. Check with `openrua config check --user`. To set up a project that needs those choices, use `openrua init` in its directory. |
| `--replace` in `sandbox.run_args` | Remove the flag. Use a free container name so an existing container keeps running. |
| Two arms share a label | Identify each arm by its joints before assigning distinct labels in the robot configuration. |
| A missing configuration file | Restore the file and its dependencies from the project or correct the path in `.openrua/settings.json`. |

Run the same check again after editing. It verifies declarations only.
It does not run plugin code, test credentials, start containers or contact
the robot. Verify drivers, calibration and motion separately before a hardware
run. If you need to reproduce an older run, install the project's recorded
version in a separate environment and keep the original project files.

## Personalize your workspace

An addon is a set of ordinary project files. Choose tools, skills and
reference material when you create your project or add them later.
You and your agent can edit them and share the result through Git.
Run `openrua addons list` to see the choices. You can start in any project
directory, even if you have never run `openrua init`. In the terminal chat,
type `/addons`, choose an addon to preview its files, then select
**Add to project**. Press Esc to go back without adding it.

### Add a camera check your agent can reuse

From the project directory on the host, run

```sh
openrua addons add camera-check
openrua skills show camera-check
```

This adds the camera tools, a [project skill](skills.md) and a guide
to diagnosing missing streams. The skill lives in
`.agents/skills/camera-check/SKILL.md`. Open the file to review it or
add notes about your cameras. The guide travels with the skill in
`references/cameras.md`.

In your next connected OpenRUA session, ask your agent

> Check all the cameras together. Which streams are sending data?
> Leave the drivers running and don't save pictures.

You can also select `$camera-check` in Codex or `/camera-check` in
Claude Code. The check needs a ROS 2 connection. Adding the files and
reading the skill work offline.

Camera projects still start with just the camera tools by default.
If you already have a project skill named `camera-check`, OpenRUA stops
before mixing two methods. Use `openrua addons add camera` to keep
your skill and fill in missing tools.

### Add programs to your project

Start with a picture, then measure a point on the table. Keep the Panda
simulation running. From the project directory on the host, add the depth program.

```sh
openrua addons add depth
```

In the connected sandbox, your agent can run the new program directly.

```sh
python3 tools/perception/px2world.py agentview 320 240
```

The program prints the world coordinates of the point at that pixel using
depth, camera intrinsics and TF. Open `tools/perception/px2world.py` and
ask your agent to explain how it computed the result. You can now change
it, test it on a second view and commit your version.

Choose several addons with
`openrua addons add camera depth`. To choose addons during initial setup,
use `openrua init --robot panda --sim robosuite --addons camera-check,depth`.
To prepare an environment without
starter programs, use `openrua init --robot panda --sim robosuite --addons none`.
This selection applies to that setup. Portable camera exports always include
their two camera programs.

| Addon | Files in your project | What you can inspect or change |
| :--- | :--- | :--- |
| `camera` | `tools/perception/check_cameras.py`, `cam_snap.py` | Stream checks and image capture |
| `camera-check` | Camera tools and `.agents/skills/camera-check/` | A reusable stream check and troubleshooting guide |
| `depth` | `tools/perception/px2world.py` | Pixel projection into the world frame |
| `arm` | `tools/action/ik_move.py`, `fjt_send.py` | IK and joint trajectories |
| `gripper` | `tools/action/gripper_cmd.py` | Gripper goals and feedback |
| `base` | `tools/action/base_goto.py` | A simulation example using velocity commands and odometry |

Use `openrua addons add depth -C my-project` to target another directory.
OpenRUA asks for trust before writing to a new project. Adding files
leaves your project instructions and saved environment unchanged. It
adds a license alongside the files and keeps a lock and update record
under `.openrua/`. No session starts and no program runs. OpenRUA skips
existing files and lists them so you can check how your code works with
the new files. The arm example imports the trajectory sender beside it.
Motion examples can move a robot. Review both the programs and the robot's
settings with the operator before using them. Test changes in simulation.

### Review updates

OpenRUA keeps the original file hashes in `.openrua/addons.json`. Keep
this record with your project. When an installed starter changes in a
new version, the terminal offers a reminder. To compare your files with
the bundled sources, run this on the host.

```sh
openrua addons check
```

The comparison includes your own edits. Ask your agent to explain the
differences and propose a patch for review. Only apply the changes you
want. Upgrades leave your copies and deletions alone. An explicit
`openrua addons add NAME` fills missing files again. Files that predate
the record remain yours and are excluded from the comparison.

## Use the same camera programs inside and outside OpenRUA

When you save an environment with cameras, OpenRUA offers two programs in
`tools/perception/`. Review them before running them. Keep your improvements
in this directory. Existing files keep their contents, and reopening a session
leaves removed tools alone. OpenRUA uses its own checks during startup.

If you exported camera tools with 0.35.1, your original snapshot command
still reads the project's `machine.yaml`. That copy of `cam_snap.py` does
not accept `--machine`. To try the new option, run `openrua init camera-example
--robot panda --sim robosuite` in a separate location. Compare the two
`tools/perception/cam_snap.py` files and bring the changes you want into
your project. Keep your own camera settings.

In an OpenRUA session, use the current connection's description. For example,
in a Panda simulation, save a frame from the scene's main camera.

```sh
python3 tools/perception/check_cameras.py --machine .openrua/runtime/machine.yaml --timeout 10
python3 tools/perception/cam_snap.py agentview observations/scene.png --machine .openrua/runtime/machine.yaml
```

In a ROS 2 shell connected to the intended graph, check the saved topics
against `ros2 topic list --no-daemon`. Then check all named streams together
and save a frame. Replace `wrist` with a camera name from your project.

```sh
python3 tools/perception/check_cameras.py --machine .openrua/cameras.yaml --timeout 10
python3 tools/perception/cam_snap.py wrist observations/wrist.png --machine .openrua/cameras.yaml
```

The scripts need rclpy, sensor_msgs and PyYAML. For images, also install
cv_bridge, OpenCV and NumPy. The generated `.openrua/cameras.yaml` describes
your saved configuration. For scenes with dynamic camera names it uses the
default recording views when available. Check live topics for other views.
Edit the source declarations and run `openrua init` to refresh this file.
Temporary launch options leave it alone.

## Take camera tools to another computer

From a project with a camera, create a new directory for the person taking
over. This preview copies the topics and read-only tools. It leaves the
original files and the running robot alone.

```sh
openrua init camera-project --robot ./robot.yaml
```

For a running simulation use `openrua init camera-project --robot panda --sim robosuite`.
In a new folder this command also provides a standalone README and a
`machine.yaml` snapshot. These two files stay as created on later updates.
Copy the folder anywhere and open its README with your preferred agent.
The receiving computer needs a ROS 2 shell on the intended graph and the
dependencies listed in that file. It needs no OpenRUA installation or
session. Check topic names when the setup changes. The folder contains a
snapshot of camera declarations, without your agent profile or run history.
Review machine.yaml before sharing device details.

For a private handoff, add `--include-discovery` to the real robot command.
This includes the configured ROS discovery settings and any Fast DDS profile.
Check the addresses and domain with the operator before applying them in
a ROS shell. These settings can identify an internal network. The export
does not copy driver launch commands or automatically connect to hardware.

### Start a simulation from the folder

To include a Panda and the robosuite Lift scene, create a new project
with the optional simulator preview.

```sh
openrua init panda-project --robot panda --sim robosuite --include-simulator
cd panda-project
python3 sim.py build
python3 sim.py up
python3 sim.py run python3 tools/perception/check_cameras.py
python3 sim.py run python3 tools/perception/cam_snap.py agentview observations/first/color.png
python3 sim.py down
```

Only the first command requires OpenRUA. You can copy the folder before
building it. Use a Linux host with Python 3, Docker Compose v2 supporting
`up --wait`, and internet access for the build. Allow at least 15 GB plus build cache space
for ROS 2 Humble, MoveIt and robosuite. The folder includes the simulation
bridge source, Dockerfiles and dependency lists. The containers run on
an isolated network. The camera container can write to the project.
Review project code before building or running it.

Closing your terminal leaves this scene running. Use `python3 sim.py status`
to check and `python3 sim.py down` before moving the project. This removes
the containers and keeps images, observations and your code.

## Continue your work

End the session, return to the same directory later, and run `openrua` again.
This opens the native agent with the same project files. If you kept the
environment running, OpenRUA checks it before reconnecting. For a previous
native chat, use `openrua agent --resume` in a running session that supports it.
To keep Codex or Claude Code conversations after releasing the environment,
[choose a history name](#keep-native-history-across-sandbox-rebuilds) when
you start the session. Use `openrua --shared` for OpenRUA chat or
`openrua --resume` to continue an earlier shared conversation.

OpenRUA remembers the project's robot, simulator, benchmark and agent
choices locally. Explicit command arguments override them. Authentication
stays in OpenRUA's private user directory.

Before moving or replacing a project folder, run `openrua ps --sessions`
in the project. A running sandbox keeps the original folder mounted even
if another project takes its place. Check each native session with
`openrua ps --name NAME` and release it with `openrua down --name NAME`
when ready. You can then run `openrua` in the new location.

Give a new conversation a short way into your project. For example, if you
have a camera check, put its command in the project README. Say whether it
runs on the host or in the sandbox and whether it starts any drivers. Keep
the details in the program's help. When you change a camera, update the
check and its assumptions together.

OpenRUA gives the agent this guidance during connection and in the current
robot materials. It can reuse checks in an existing project without moving
your files. For a new project, one possible layout is:

```text
cup-sorting/
  AGENTS.md                project instructions, including OpenRUA guidance
  CLAUDE.md                imports AGENTS.md in new projects
  scripts/                 maintained project programs
  tools/perception/        camera and optional depth programs
  tools/action/            optional motion programs
  notes/                   findings, progress and program entry points
  observations/            saved sensor data, identified by acquisition time
  .openrua/
    configs/               editable environment declarations and build inputs
    settings.json          this project's environment selection
    runs/<session>/        resolved configuration and robot logs for each run
```

The suggestions do not require restructuring an existing repository. Use Git
for maintained code and notes; choose which observations and generated files
to track according to the project.

Reusable methods are separate from session handoff notes. See [skills](skills.md)
to save a method, find it in a later conversation, or choose whether the agent
may accumulate methods automatically, suggest them, or wait for your request.
The sandbox's working directory is `/workspace`; its HOME is separate so native
agents can distinguish project skills from personal ones. Save maintained
programs and notes in the project, rather than relying on `~` to name it.

Inside a running sandbox, read `.openrua/runtime/machine.yaml` for this
connection and `.openrua/runtime/README.md` for reference. The directory
is a read-only mount. Each sandbox sees its own machine description, even
when two sessions share a project. On the host the mount point is empty.
OpenRUA keeps any historical `machine.yaml` at the project root intact.

### Run your project programs

In a shell with access to the robot's ROS 2 graph, including a managed
sandbox, run `ros2 topic list` or your project's scripts directly. Opening
the directory on a different computer gives you the files. To reach the
robot you also need its ROS environment and network settings. You can
start your coding agent in a prepared environment with `openrua agent`.

Older paths such as `/robot/machine.yaml` still reach the same reference
files. **Programs now live in your project only.** If a script used
`/robot/tools/perception/cam_snap.py`, review `tools/perception/cam_snap.py`
in your project. If missing, run `openrua addons add camera` on the host.
Update the script to use the project path and check its arguments. See
[available programs](#add-programs-to-your-project) for the other groups.
Review local motion settings before reusing a motion program. OpenRUA
leaves your scripts and their paths unchanged.

Project files outlive containers. Declare the dependencies your programs need
so their environment can be rebuilt; an installation made only inside a
container does not survive its shutdown. Acquire current observations when
continuing: saved images and measurements describe the time they were taken.

## Read a previous shared conversation

To look up an earlier measurement without restarting the robot, run
`openrua history` in the project. Search by title or ID. Tab includes other
projects and records from before OpenRUA saved project locations.
`openrua history ID` opens a specific conversation. Add `--all` if the
record belongs to another project or has no saved project location.

This view reads the saved conversation locally. It cannot send instructions,
start a driver or stop a running session. The files you browse with `/files`
are the current files in the recorded workspace. They may have changed
since the conversation. Use `/resume` inside this view to **read** another
conversation. Exit the viewer before continuing work.

For a new native terminal, keep the files you need in the project, release
any old session that still controls the robot, then run `openrua agent`.
Your earlier shared conversations stay in OpenRUA. Each native agent keeps
its own chat history. Use `openrua agent --resume` in a running native session.

## Resume a conversation

These commands open shared conversations. For a native agent, use `openrua agent --resume`.

```sh
openrua --resume             # conversations in this directory
openrua --resume ID          # a particular conversation in this directory
openrua --resume --all       # conversations across all project directories
openrua --resume ID --all    # explicitly select one from another project
```

In the TUI, `/resume` opens the same project-scoped list; `/resume --all` or
Tab in the picker shows all projects. The list displays each conversation's
project. It matches the exact canonical directory, including when you entered
that directory through a symlink. A repository's subdirectory is a separate
workspace when you launch there.

An active conversation reconnects to its current owner. If that owner's native
agent connection failed, selecting the conversation reconnects the native agent
in the same sandbox and retains its robot resources. Uncertain work and queued
instructions stay paused until reviewed; see [session recovery](sessions.md#pause-input-and-end).
If a native session may still be using this project, an ended shared
conversation opens for reading. Check the session with `openrua ps --sessions`
in the project. Once you have finished with the native session and released
its resources, resume the shared conversation again. OpenRUA then starts
fresh robot resources and continues the saved conversation. Startup uses the recorded environment selection and
retained profile; the native conversation's model and permissions are kept.
An unused empty conversation can receive a fresh native thread; it has no
earlier messages to restore.
Past actions are not replayed, and previously queued instructions are withdrawn.
Before the next ordinary user instruction, the agent receives a recorded reminder
to read the current machine description and observe the scene. Uncertain prior
execution still requires reconciliation.

Older sessions without a project identity and sessions whose execution owner
is unavailable remain available as read-only history under `--resume --all`. Starting
another conversation in a project always works independently of restoring an
old conversation.
If the recorded project directory is missing, its conversation remains
read-only; resume does not create an empty replacement project.

Conversation journals, execution endpoints and native profiles remain under
`~/.openrua/sandboxes/<session>/`; startup logs remain under
`~/.openrua/launches/<session>/`. `openrua clean` can delete those private
session records after shutdown. It retains the external project directory.

### Start directly in your coding agent's terminal

In a new or existing project, `openrua` and `openrua agent` open the same terminal.
From an empty folder, run

```bash
openrua
```

Trust the directory, then choose **Simulation**, **Simulation scene** and
**panda / robosuite**. Pick **Codex** or another native terminal and choose
**Save project and start**. Sign in if prompted. Ask the agent to read
`/joint_states`. Exit the agent and choose whether to release the simulation.
Run `openrua agent` again to reuse the saved project choices.

Already know which agent to open? Use `openrua agent codex` to skip the
agent picker. **Save environment and start** saves the environment.
An agent named on the command line or a personal plugin selected from
the menu applies to that launch. Use `openrua agents` to find
other native terminals. To prepare the files without starting anything,
use `openrua init`.

For **Real robot**, choose a configuration already in this project.
Review its drivers before starting. If you still need to set up the hardware,
start with [connecting a robot](connect.md).

`openrua agent` and `openrua up` use the same project-directory convention.
Without an explicit `--name`, `agent` looks for a robot running in the current
project. OpenRUA checks the selected session's owner, agent sandbox and
any simulator before opening the terminal. If a simulator stops unexpectedly,
release the remaining resources with `openrua down --name NAME`. You can
then start a new environment in the same project. A new simulation starts
with a fresh scene.

If a shared session in this project may still be using the robot,
automatic startup pauses. Check `openrua session --name NAME status`.
If the session is live and you are ready to release its resources, run
`openrua session --name NAME end`. A saved status alone cannot confirm
that the drivers have stopped. Automatic native startup and shared startup coordinate through the same
project directory and OpenRUA home. Explicitly starting a new native
session with a fresh name or using `openrua up` is an independent launch.
Check for existing drivers first, especially across projects or computers.

The native terminal has its own conversation history. The OpenRUA
resume picker lists shared conversations. Recorded `exec` and benchmark trials
have separate execution records, as described below.

### Find a session after closing the terminal

In the project folder, run `openrua ps --sessions`. It lists local records
for native sessions without a recorded shutdown, newest first. If startup
is still in progress, the session may not appear yet. Run a suggested
`openrua ps --name NAME` command to check the owner and containers before
reconnecting. The check shows the session's recorded agent and CLI version
when available. To end a verified session, use `openrua down --name NAME`.

If you specify an agent version when reconnecting, it must match the
session record. For example, `openrua agent codex@0.164.0 --name desk`
only joins a session that recorded that version of Codex. Use
`openrua agent --name desk` to open the session's own agent. Reconnecting
leaves the installed CLI unchanged.

For scripts, `--sessions --json` returns an array of names. If a record
cannot be identified, OpenRUA prints a warning to stderr, returns the
names it could read and exits with status 1. An empty list alone cannot
confirm that all drivers have stopped.

### Switch agents without restarting the robot

Suppose you wrote a camera check in Codex and want Claude Code to review it
in the same scene. Save the program and any measurements in the project.
Exit the agent and keep the session running. If you started it with
`openrua up`, leave that terminal open. Close other agent terminals and
finish any background work in the sandbox. If you use DeepSeek Harness,
[stop its local service](install.md#sign-in-inside-the-sandbox) after closing the terminal.

From the same project, run:

```bash
openrua agent --switch claude-code
```

Check the session and login shown before you confirm. If several sessions
are listed, add `--name desk` with the name you found in `openrua ps --sessions`.
OpenRUA prepares a fresh sandbox, checks the CLI and ROS connection, and
releases the previous sandbox. The simulator or drivers stay up. On a real
robot, confirm that motion has stopped before switching. A program may
have already sent a command to a controller.

The incoming agent sees your project files. It gets its own login, settings
and chat history. Files stored only inside the old container disappear.
Your project's default agent stays the same. If you started Codex with
`--history calibration`, you can switch back using that history:

```bash
openrua agent --switch codex --history calibration
```

To pick a previous chat, exit the new terminal and run `openrua agent --resume`.
If a switch is interrupted, check `openrua ps --name desk` before trying again.
If cleanup failed, use `openrua down --name desk` to release both sandboxes
and the resources that session started.

Switching requires a running native session started with support for
`--switch`. Run `openrua agents` to check which bundled agents have native
terminals. For a custom plugin or an older session, stop the old session
and start a new one with the desired agent.

### Return to a chat in the native terminal

If you kept the robot session running when you left Codex or Claude Code,
open the same project and run:

```bash
openrua agent --resume
```

Choose a conversation in the agent's own terminal. If several sessions
are running, select one with `openrua agent --name desk --resume`.
Here `desk` identifies the running environment. The agent lists the
conversations in that environment. OpenRUA sends no message and starts
no drivers. Closing the picker leaves the running environment alone.

A stopped session keeps its files on disk until you clean it. This command
requires a running native session. For shared chats, use `openrua --resume`.

### Keep native history across sandbox rebuilds

For a longer project, choose a name for the history you want your current
login to use. In a configured project, start Codex with:

```bash
openrua agent codex --history calibration
```

When you finish, you can release the session. Next time, use the same
command and choose a conversation with `/resume` inside Codex. Claude
Code also supports named history. Choose a different name for each agent,
project and account.

If you start the environment separately, you can use the same history
when creating the new session and open the picker from another terminal:

```bash
openrua up --agent codex --name desk --history calibration
# In a second terminal, from the same project
openrua agent --name desk --resume
```

* `--name desk` identifies one running environment. Use a fresh session
  name when you rebuild. Check its history with `openrua ps --name desk`.
* `--history calibration` makes the stored history available to **your
  current login**. OpenRUA cannot verify that you are still signed in to
  the same account. Only reuse a name with an account you intend to share
  these conversations with. One environment at a time can use that name.
* `--resume` opens the running agent's picker. It never starts a robot.

New environments get separate histories by default. Joining an existing
environment keeps its history. OpenRUA stores named histories under
`~/.openrua/native-history/NAME/`, outside the project and session files.
It checks the original path and directory on disk, a local identifier in
`.openrua/history-id` and the selected agent. Keep the identifier out of
version control. A moved, copied or restored project may need a new history
name if its path, device or directory identity changes.

The agent controls retention and deletion. Codex stores session logs in
this directory. Claude Code stores its native projects directory, which
can include memory and related files. The agent's other settings and login
are prepared for each new environment. `openrua clean` leaves named
histories in place. To remove one, stop the environment using it and
delete only the corresponding `native-history/NAME/` folder. Shared chat
and experiment runs never mount these histories.

For a project that spans several months, check your agent's retention
settings before you take a break. [Claude Code's CLI](https://code.claude.com/docs/en/settings-reference#cleanupperioddays)
defaults to 30 days and may remove older conversations when it starts.
To request a year for this project, set `"cleanupPeriodDays": 365` in
the project's `.claude/settings.local.json` before reopening Claude Code.
Keep existing settings and [exclude the local file from Git](https://code.claude.com/docs/en/settings).
This choice also applies when you use Claude Code directly in the same
directory. It cannot recover deleted files.

## Run a task without the interactive interface

`exec` uses the same project files and saved environment selection as the
interactive interfaces, for simulated and real robots:

```sh
cd cup-sorting
openrua exec "Read the project notes and continue the sorting program"
openrua exec -C /path/to/project "Inspect the saved program"
```

An agent on the host can use these commands to launch a task and inspect
its results. For a batch of isolated trials, see [running experiments](running-experiments.md).

Each invocation starts a new agent session. It reads existing instructions,
code and notes; it does not automatically continue an earlier conversation.
The project is mounted at `/workspace`. Files you write there remain
after shutdown. Each sandbox gets a fresh `.openrua/runtime/` mount.
Explicit `--robot`, `--sim`, `--bench`, `--agent` and `--model` arguments
override the project's selection. The original `exec <robot> "<task>"`
spelling also works.

The saved model belongs to the project's agent. Selecting another agent uses
that agent's configured model unless `--model` explicitly selects one. Changing
only the version pin of the same agent keeps the saved project model.

For unattended first use, pass `--trust-workspace` explicitly, or trust the
directory interactively beforehand. Without either, a noninteractive launch
fails with instructions before changing the project.

Run records go to `.openrua/runs/<run id>/`, with a suffix if that name is
already taken. `--runs-root DIR` puts records under `DIR/<label>/<run id>/`
while keeping the same project workspace. See [recorded runs](running-experiments.md).

`bench` creates fresh, independent workspaces under its run directories and
keeps its original prompt and starter template. Use it for isolated evaluation,
including a single task and seed. `exec --bench NAME` selects that benchmark's
scene within your project; the project's files remain available to the agent.
An explicit task sentence takes precedence over the scene's default task,
while its success predicate stays the same. A new task keeps the project's
saved scene; `--bench ""` selects the simulator's native scene instead.
