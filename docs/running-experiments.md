---
summary: Running a project task with exec or isolated benchmark trials with bench, their records, and what each field means
read_when:
  - You want the agent to do one task on its own, with the run recorded
  - You want to reproduce or extend reported results
  - You are reading a result.json or provenance.json
  - You want to replay a trial, run it without an agent, or make a demo video of it
---

# Running experiments

## One task, one run

```bash
openrua exec panda --bench libero_pro --task-suite libero_goal_task --task-id 3 --seed 0
openrua exec panda "lift the cube" --sim robosuite
openrua exec ./my-robot.yaml "put the cup on the plate"
```

It needs the images prepared, as `openrua doctor` checks: for the
`--sim robosuite` line, `openrua build --sim robosuite`, `openrua build
sandbox --distro humble`, and `openrua build proxy` (the run limits the agent
to its model service); a benchmark line needs its own, `openrua build --bench
libero_pro` and the sandbox of its ROS distro.

`openrua exec` gives the agent one task and lets it work on its own, as
`codex exec` or `claude -p` do: the robot comes up, the agent works until
it is done or a budget ends, the runner releases its resources, and the run is
recorded as one trial. A benchmark scene supplies a default task and judges
success. An explicit sentence is the agent's task; the scene's success
predicate stays the same. A simulator's own scene judges success too;
give a sentence when it states no task (robosuite's `Lift` states none).
A real robot's task is the sentence you give; nothing resets it,
and at the end `exec` asks you whether the robot did it: your answer is
the result (`verdict: person`), and Enter leaves it open
(`verdict: not_applicable`). The agent's last words are kept beside it.

For example, a camera program can save its pictures and exit normally
while the Lift scene reports `success=False` because the cube stayed put.
If the agent process fails, `exec` returns a nonzero status even when the
agent printed progress first. Look for `termination: launcher_failed` and
`operator_meta.launcher_returncode` in `result.json`. Check
`transcript.jsonl.stderr` in the same directory for the agent's error.

The working directory is your persistent [robot project](projects.md), shared
with the interactive interfaces. Existing files and project instructions are
available to the agent; each invocation starts a new session. `-C DIR`,
`--cd DIR` or `--workspace DIR` selects another directory. Use the project's
saved robot with `openrua exec "<task>"`, or override it with `--robot` or
the original two-position spelling above. First use asks for directory trust;
unattended first use requires `--trust-workspace`.
The project's saved scene is retained for a new task; `--bench ""` selects
the simulator's native scene instead.

### Choose which skills a trial can use

To test a project without your personal OpenRUA skills, run
`openrua exec --no-personal-skills "Inspect the table."` in that project.
OpenRUA skips the personal skills mount for this run. Project files, including
project skills and earlier results in the directory, stay available. The
setting is recorded as `personal_skills_enabled` in `provenance.json`.
Only agents that declare a personal skills directory receive this mount.
The setting describes the policy. It cannot tell you which skills the CLI used.

For a fresh workspace too, use a [separate project for each trial](../examples/isolated-trials/README.md).
An agent can still have built-in or account-provided tools.

### Follow the run

While the agent works, `exec` shows what it says and each command or tool
it runs, with whether it worked and how long it took; the outputs stay in
the transcript. Ctrl-C stops the agent and records the run as `stopped`.
Interrupted real runs and runs cut short by a budget skip the verdict
prompt so cleanup can proceed immediately. A simulation is judged as it stands.
A time or turn limit can end a run with exit status zero. Check `termination`
in `result.json` for `self_finished` before treating the agent as finished.
For a task using drivers launched by
OpenRUA, the runner also requests cancellation on the configured motion
ports. Read `motion_cancellation` in the result for each reply. Acceptance
can precede the final goal state. Check the physical robot directly.
Services you started separately stay running.

The run lands under the project's `.openrua/runs/<run id>/`; the run id is
`--run-id` or `exec-<UTC time>`, with a suffix when already taken.
`--runs-root DIR` instead records under `DIR/<label>/<run id>/`: the label
is the benchmark, else `<robot>-<simulator>`, else the robot file's name.
This changes the record location, not the working directory.
`--agent`, `--model`, `--wall-clock-min`,
`--ros-domain`, `--runs-root`, `--record` and the limit flags work as they
do for `bench`; the rest of the protocol comes from the benchmark's config,
else its defaults.

### Run a series of independent tasks

For daily work, reuse the project so the next task can build on its programs.
For separate trials, give each `exec` a fresh `-C` directory containing only
the allowed inputs. Keep the outer experiment plan and records outside it.
The [isolated trials example](../examples/isolated-trials/README.md) runs
the same Python script directly or through a project skill. For benchmark
protocols, use `bench` and its per-trial workspace.

Check `service_owner` in `result.json` or `provenance.json`. With `openrua`,
the run manages its simulator or driver launcher. With `external`, the
existing service stays up between runs. A completed cleanup only covers
resources managed by this run. Verify the scene before the next task.

### If an exec process disappears

From another terminal on the same host, use the directory printed by
`exec` and the same OpenRUA home. For example, for a run named `pickup`:

```bash
openrua ps --run .openrua/runs/pickup
openrua down --run .openrua/runs/pickup
```

Use Ctrl-C in the original terminal while the runner is alive. After a
crash, `down --run` stops the sandbox and checks for any remaining containers
labeled for this run. In simulation it also stops the simulator if it is
still running. The next run starts a fresh scene.

For a real robot, recovery asks the original driver launcher to release
the robot. External services keep running. See
[driver setup](your-own-robot.md#bringing-it-up). An older launcher can
still receive an interrupt if its identity is known, but you must check
its unlabelled drivers independently.

Recovery needs a record created when the run started. Older runs may have
no such record. `down --run` leaves project files and any temporary agent
profile on disk.

Both commands accept `--json`. A nonzero exit means that resources remain
or cleanup could not be verified. A released run says nothing about physical
motion or power. Recovery cannot infer an end time or a verdict. After a crash,
`result.json` may be missing or contain only the last snapshot. The host
record under `~/.openrua/exec/` keeps recovery separate from project files.

## A benchmark's task set

```bash
openrua bench --config libero_pro --run-id demo \
            --task-suite libero_goal_task --task-ids 0,1,2,3,4,5,6,7,8,9 --seeds 0,1,2,3,4 \
            --operator agent
```

A run is one benchmark config, one task suite, and a set of task ids
and seeds; each (task, seed) pair is one trial, run in sequence.
Each trial starts with a fresh workspace, using the benchmark's starter
template and the original trial prompt. It does not read your current project
files or settings. Use `bench` for isolated evaluation, even for a single task
and seed. `exec --bench` uses the same scene and scoring but also supplies your
project files; it is a project run.
`openrua benchmarks <name>` shows what there is to choose from: the
suites, each suite's task ids with their sentences (read from the
benchmark's own files, in its simulator image), and what a seed means
there (an index into fixed initial-state files, the seed of the
benchmark's own reset, or, where the benchmark's reset is unseeded,
only the episode's number). `--config`
names a bundled benchmark (`openrua benchmarks`) or a path to a
benchmark file of your own. `--robot` overrides the config's
robot. Everything else about the protocol (wall clock, turn budget,
what the agent may reach, cameras, control) is in the config, and the
trial writes the resolved copy it ran with.

Three operators:

| `--operator` | what runs in the sandbox | use |
|---|---|---|
| `agent` | the coding agent from the config | the experiment |
| `none` | nothing; bring-up, preflight and teardown only | checking a machine, no quota spent |
| `script` | a command file from `--script`, one operation at a time in one shell, open-loop | replaying a trial's `commands.sh` |

A task on a real robot is recorded with `openrua exec` (above).

## A first trial and its video

One CaP-Bench Lift trial with its cameras recorded, rendered as a video
with the commands the agent typed beside the robot's views. Prepare once
(Docker running, the agent signed in):

```sh
pip install -U 'openrua[demo]'
openrua build --bench capbench
openrua build sandbox --distro humble --agent claude-code
openrua build proxy  # a trial limits the agent to its model service through it
openrua doctor panda --sim robosuite --bench capbench --agent claude-code
```

Then run and render:

```sh
openrua bench --config capbench --run-id lift-demo \
  --task-suite capbench_lift --task-ids 0 --seeds 0 \
  --operator agent --record --record-every 4 --wall-clock-min 10
openrua demo runs/capbench/lift-demo/trials/capbench_lift-0/seed0 --speed 4
```

The edited video is `demo.mp4` in that trial directory. The recorded run
also exports one MP4 per camera under `videos/`, using the saved recording
timestamps. `result.json` has the
benchmark's verdict and `provenance.json` the resolved configuration and
software versions. The bundled CaP-Bench configuration selects Claude
Opus 5 at high reasoning effort; `--agent` and `--model` select another.
The same `bench` command with `--operator none` and no recording checks
startup and the interfaces without a model call. Both this check and
script replay keep the sandbox CLI version check and the robot checks.
Neither needs a model login or mounts your agent profile. One trial shows the
method; the [paper](https://arxiv.org/abs/2610.02459)'s aggregate results
come from its full task and seed sets, model settings and budgets.
Recording adds rendering time to the run.

## Where it lands

```
<--runs-root, default ./runs>/<benchmark>/<--run-id>/
  config.json                 the first invocation's inputs and effective configuration
  SUMMARY.md                  rewritten after every trial
  trials/<suite>-<task_id>/seed<N>/
    config.yaml               the resolved config this trial ran with
    provenance.json           code, simulator, images, prompt, engine
    result.json               verdict, preflight, termination, accounting
    transcript.jsonl          the agent's full session (operator agent)
    commands.sh               what ran: the agent's shell, write and edit operations, or the replayed file
    ops.jsonl                 the same operations with output heads and wall times
    frames/                   camera frames: a simulated robot's sim steps (--record), a real robot's cameras two a second
    videos/                   one MP4 per recorded camera
    bridge.log, moveit.log    the robot's own logs
    workspace/                what the agent left in /workspace
    attempts/                 earlier attempts of the same trial, moved aside
```

When trials share a run directory, only one runner at a time rebuilds
`SUMMARY.md`. The empty `.summary.lock` file stays in place between updates.
Its presence does not mean a trial is running.

The tree above is for `bench`. A project `exec` run has the same record files
under `.openrua/runs/<run id>/` (or the explicit `--runs-root` location), plus
the opening `prompt.txt` template. Its `/workspace` is the project directory,
retained in place instead of copied into the trial record.

When you supply your own task in simulation, the scene still checks its
original goal. For example, photographing a cube can leave Lift at
`success: false`. Check the saved photo to judge the task you gave the agent.

If no model is specified for Codex, the sandbox CLI chooses its default.
`operator_meta.resolved_model` in `result.json` records the model from the
native turn context when available. Pin a model with `--model` for controlled
comparisons. If that model is unavailable, choose another explicitly.

`config.yaml` contains the execution settings: the selected model, the agent's
default options merged with explicit options, the active wall-clock budget and
the run's network limits. For example, `--wall-clock-min 60` is recorded as
60 even if the original protocol specified 240; a manifest's default reasoning
effort is recorded even when the input's `agent.options` was empty.

`config.json` and each trial's `provenance.json` preserve `input_config`, the
resolved project or benchmark input before runtime overrides and agent defaults,
alongside the effective `config`. This is a resolved input snapshot, not a copy
of the original YAML text; `config_file` and `config_sha256` identify that source.
The configuration is saved before the operator starts. A process lost during
execution can leave these files without a completed `result.json`.

A trial directory identifies a (suite, task, seed); a rerun of the
same trial moves the previous attempt under `attempts/` and never
overwrites it. Two runs never share a directory: name a new
`--run-id` when the task set changes.

Simulations can share a machine. By default, `openrua bench`, `openrua exec`
and `openrua up` choose the lowest free ROS domain on the internal network
and check the claim after starting the sandbox. If Docker cannot confirm
which domains are in use, startup stops. See `result.json` and
`provenance.json` for the domain of a recorded run. Use `--ros-domain` to
join a specific graph. A real robot already has a domain.

If OpenRUA reports a network conflict, run `docker network inspect NAME`
with the name from the message. The simulation network
`openrua-internal` needs `Internal` set to true. Simulations with open
internet access also use `openrua-internet`, which needs it set to false.
Check which containers use the network before changing anything.
OpenRUA leaves existing networks in place.

While an attempt runs, its trial directory carries a claim (`.running`:
process, host, container stem, start time); a second `openrua bench` on
the same trial refuses to start while the claim is live, and takes over
a stale one. `openrua ps` lists every claim under the runs root with
its state; check it before restarting anything that launches trials.

## result.json

The execution result is saved as soon as the agent finishes, before waiting
for a human verdict or releasing resources. Updates replace the file atomically.
While `exec` asks whether a real robot completed the task, `success` is `null`
and `verdict` is `pending`. A computer restart at this point leaves the completed
execution and pending judgment in the record. Skipping the question leaves
`success: null` with `verdict: not_applicable`.

Cleanup is recorded separately. A failed camera stop, robot shutdown or artifact
collection does not overwrite the task's result, and the runner still attempts
the other cleanup steps. The command reports the errors and exits nonzero;
inspect `cleanup.errors` and the named containers before starting another trial.
A retained temporary profile is named in `cleanup.retained_directory` when
cleanup could not finish. Do not treat it as a public experiment artifact:
it may still contain login information.

When an agent runs, each saved snapshot uses its current credentials for redaction. If those
credentials cannot be read, or the result cannot be written, the command reports
the failure and keeps the last complete result, if one exists. Resource cleanup
is still attempted.

| field | meaning |
|---|---|
| `task_suite`, `task_id`, `init_state_id` | the trial key; `init_state_id` is the seed |
| `task_language` | the task sentence the agent received. When it replaces the scene instruction, `scene_task_language` preserves the original. |
| `init_state` | what the loader records about the episode's world (RoboCasa: the kitchen) |
| `success` | the benchmark's own predicate, latched per step (any-step success); on a real robot, the person's answer when `exec` asked (`verdict: person`), else `null`. `verdict: pending` means judgment has not returned; `not_applicable` means no human verdict was supplied. A failed measurement also leaves the outcome unknown rather than inventing a failed task. |
| `success_end_state` | the same predicate at the end of the episode. For LIBERO-Mem this is the last simulation step's result (false before the first step). Checking on a paused trial does not advance its subgoals. |
| `success_at` | step and time of the first success |
| `steps_total` | simulator steps since reset |
| `end_state` | the world when the operator was done: `objects` (every object's position and quaternion, by the simulator's own names) and `hand` (the hand's position and the grasp point); what a failed trial is measured against later |
| `termination` | `self_finished`, `max_turns`, `wall_clock_cap`, `quota_limit`, `sandbox_lost`, `launcher_failed`, `operator_done`, `anomaly`, or `stopped`: a person stopped the run (Ctrl-C, or the terminal closed); the agent was ended, a simulated robot is judged as it stood, and the command exits 130 |
| `anomaly`, `anomaly_traceback` | a harness failure (preflight red, sim stall, bring-up error); the trial does not count |
| `motion_cancellation` | replies from owned motion ports after an interruption. An accepted request can still be waiting for a final goal status. |
| `verdict_error` | an error while requesting a human verdict; execution remains complete and success stays unknown |
| `cleanup` | `status` is `pending`, `completed` or `failed`; `errors` lists each failed step with its error and traceback. This is independent of task success and termination. |
| `interrupted` | when present and true, the runner was stopped after the operator had already ended; the operator's termination is preserved and the command exits 130 |
| `preflight` | every check and its verdict, from the sandbox's own vantage, before the agent started |
| `preflight_details` | When available on failure, the reason for each failed [joint or action check](your-own-robot.md) or the error that prevented the checks from completing. |
| `recording_check` | when `--record-wait` is used, the wait limit, elapsed wait and whether every selected camera saved its first complete frame before the task started |
| `record_fps` | the target sampling rate per camera for a real robot recording, including the default; this is not the measured frame rate |
| `video_export` | the per-camera video export status, output files and errors; encoding failure does not change the task verdict |
| `agent_version` | the CLI version the sandbox reported |
| `limits` | what the agent could reach: `internet`, `web_search`, `account_connectors` |
| `wall_seconds` | elapsed harness time at this snapshot; after cleanup, the whole span including boot, preflight, operator, judgment and teardown |
| `active_wall_cap_min` | the active wall-clock budget the operator ran under |
| `agent_final_message` | what the agent said last: its own account of how the task went |
| `operator_meta` | the operator's own record, below |
| `containers`, `ros_domain`, `account_alias` | the attempt's container names, DDS domain, and (optional) which login it used |

`operator_meta` for `--operator agent`: `agent`, `model`, `options`,
`session_id`, `num_turns`, `usage`, `cost_usd`, `duration_ms`,
`termination`, `launcher_returncode`, `segments` and `segment_detail`
(one launcher run per segment; a new segment only after a quota wall
was waited out), `active_seconds`, `suspended_seconds`,
`resume_on_quota_wall`, `resumes`, `quota_resolved`, `quota_gave_up_on`,
`lost_containers`.

Turn and token totals cover all segments of the trial. If the launcher
produces no new output on resume, `termination` is `launcher_failed` and
the totals still include the work done before the interruption.

## provenance.json

`openrua_version` and `openrua_commit` (with `git_dirty`), `sim_image`
and the three image digests (the simulator image's pins the simulator,
its patches and its assets),
`config_file` and `config_sha256`, the prompt's hash and the workspace
template's hash, `agent_cli` (name and version pin), `container_engine`
and `sandbox_run_args`, `gpu_render`, `record` (the cameras recorded,
or null), `host`, `ros_domain`, and the run's task ids and seeds. Two trials with equal hashes and digests ran the
same declared trial inputs. Project `exec` records a `project` path and
`robot_materials_template_sha256` in place of `workspace_template_sha256`:
the hash covers the reference documents in `.openrua/runtime/`. Project files can change between
runs. Equal template and image hashes do not identify equal project files.

The trial's provenance is written before startup and updated before the operator
runs with the selected `ros_domain`, attempt `containers`, reported CLI version
in `agent_cli.version`, and the `agent_proxy` address passed to the launcher.
Updates are atomic. `input_config` preserves the input and `config` contains the
effective settings used to write `config.yaml`. The run-level `config.json` is
kept from the first invocation; inspect a trial's own provenance for its actual
runtime facts, especially when appending trials to an existing run.
For real robot recordings, `record_fps` stores the effective target rate per
camera, including the default. It does not report the achieved capture rate.

## Budgets and quota walls

`protocol.active_wall_clock_minutes` and `protocol.max_turns` are the
two budgets, both spent across segments. When the agent reports a quota
rejection and cannot continue, the trial ends with `quota_limit`. A real
robot run releases its resources and skips the verdict prompt. Check the
scene before starting a new run.

In simulation, `protocol.resume_on_quota_wall` lets the runner wait for a
known reset time and resume the same session within the remaining budget.
`max_quota_wait_minutes` and `max_suspensions` bound the wait. If the runner
cannot verify the sandbox or simulator, it records `sandbox_lost`.

For either `quota_limit` or `sandbox_lost`, `exec` returns 1 so that a
script can pause and check the run. A successful retry can still finish
normally. `bench` continues to the next trial. Use the saved evidence to
decide which trials count.

## What the agent can reach

`protocol.limits` says it, by default `internet: model-only`,
`web_search: false`, `account_connectors: false`: the sandbox reaches
only the agent's model service and login, through a whitelist proxy, and
the CLI's own web tools and the account's connectors are off. A
benchmark config may change them; `--internet`, `--[no-]web-search` and
`--[no-]account-connectors` override them for one run and land in the
config the run records. `openrua exec` applies the same limits. Sessions you
start (`openrua`, `up`, `serve`) set none of them by default
([install.md](install.md#what-the-agent-can-reach)).

## Replaying a trial

```bash
openrua bench --config libero_pro --run-id replay --task-suite libero_goal_task \
            --task-ids 3 --seeds 0 --operator script \
            --script runs/libero_pro/demo/trials/libero_goal_task-3/seed0/commands.sh
```

`commands.sh` opens every operation with a `# openrua op N` line
(followed by `ran 12.3s`, how long it took the agent, when the
transcript says), and the script operator runs them one at a time in a
single sandbox shell, the way the agent did, timing each one into
`ops.jsonl`. Each operation is bounded: three times its recorded
duration plus half a minute, never under a minute, never past the wall
clock; an operation with no recorded duration has the wall clock alone.
The agent's own tool bounded its commands the same way, so a command
that never returns on its own (a `tf2_echo`, a topic echo without
`--once`) ends where it ended for the agent instead of holding the
replay until the wall clock. A killed operation hands nothing back:
the shell goes on where the previous operation left it. The agent ran
closed-loop, so an identical outcome under a paused clock and a seeded
reset is likely, never guaranteed. A hand-written command file works
the same way: without markers it is one operation.

## Making a demo video

A demo is a replay with the cameras recorded, then rendered:

```bash
openrua bench --config libero_pro --run-id demo --task-suite libero_goal_task \
            --task-ids 3 --seeds 0 --operator script \
            --script runs/libero_pro/main/trials/libero_goal_task-3/seed0/commands.sh \
            --record --record-every 4
openrua demo runs/libero_pro/demo/trials/libero_goal_task-3/seed0 --gif --speed 4
```

`--record` makes the robot write its sim steps' frames for the
profile's `cameras.record` (or the names you give it) under the
trial's `frames/`, one step in `--record-every` (every step by
default; each recorded step is a software render of every camera, so
recording one step in four makes the replay about four times faster,
and a demo played at `--speed 4` shows nothing of the steps between); `openrua demo` composes them with `ops.jsonl` into
`demo.mp4`, the commands typed on the left and the cameras on the
right, both on the trial's own clock (a command, the motion it caused,
its output), one sim step per video frame, and `--gif` adds a smaller
`demo.gif` for a README. `--from-motion 10` starts the clip ten seconds
(on the trial's clock) before the robot first moves: under a paused
clock the simulator steps only when the robot is driven, so the agent's
reading of the robot and the scene, which comes first and moves
nothing, is skipped and the terminal notes how many commands it took.
`--ops START:END` renders a slice of the
operations and `--speed` plays several sim steps per frame (never
fewer than the trial recorded), which is how a
clip gets short enough for a README. Rendering needs the `demo` extra: `pip install
'openrua[demo]'`.

`--record` works on a live agent run too, but rendering every step
costs wall clock on whole-room scenes, which the agent's budget would
pay for; record the replay, not the experiment.

## Camera recordings and automatic videos

`openrua exec` records all configured cameras on a real robot by default.
Use `--record wrist,scene` to select cameras or `--no-record` to skip both
camera recording and MP4 export for this run. The transcript and task
result are still saved. Simulation records cameras only with `--record`.

Capture starts after preflight. If preflight fails, OpenRUA skips the
camera check and video export. When execution ends, OpenRUA asks the
recorder to stop sampling. On interruption, task cancellation can proceed
while the recorder finishes writing the last frames. OpenRUA saves the
task result before waiting for the recorder to exit. The verdict prompt
and MP4 encoding both happen after recording stops.

The recorder samples the cameras' ROS topics at two frames per second by
default. Use `--record-fps 10` to request ten frames per second from each
selected camera. The rate must be a positive, finite number. It applies
to real robot recordings; simulation benchmarks use `--record-every`.
An explicit rate requires recording to be enabled and cameras to be
configured. The actual rate depends on the camera's published frames and
the computer's capture and write throughput.

Images are saved under `frames/`, with their capture times in
`frames/index.jsonl`. The recorder reads a camera's `/compressed` topic
when there is one and runs at a low CPU priority, so the robot's control
loop on the same computer comes first. The effective target rate is saved
as `record_fps` in the trial's `result.json` and `provenance.json`, including
when the default is used. Frame counts and timestamps show what was
actually captured.

For an experiment that needs an opening image from every camera, add
`--record-wait SECONDS`:

```bash
openrua exec ./my-robot.yaml "put the cup on the plate" \
  --record wrist,scene --record-fps 10 --record-wait 20
```

This requests ten frames per second per camera and waits up to 20 seconds
for every selected camera to save a complete frame before starting the
agent. The wait ends as soon as all selected cameras have saved a frame;
it does not change the sampling rate. A timeout or recording failure stops the
run before the agent starts, records the cause and releases the run's
resources. The check is optional; without the flag, the agent starts
without waiting for camera frames. It requires a real robot with recording
enabled. Passing the check establishes that capture has started, not that
every moment of the subsequent task will be recorded.

`result.json` records the capture interval, received frame counts and
first/last capture times per camera, missing cameras and recording errors.
A completed recording means each requested camera supplied at least one
frame and the recorder closed without a reported error; it does not prove
continuous coverage. Missing frames and capture errors are reported
separately from the task verdict. Diagnostics are saved in
`frames/camera.log`. Existing frames remain available when capture fails;
an incomplete image payload is not published as a frame.

After a recorded run releases its execution resources, OpenRUA automatically
exports `<trial-directory>/videos/<camera>.mp4` for each recorded camera.
The original images and `frames/index.jsonl` remain available. Use
`--no-video` with `exec` or `bench` to skip this encoding step while keeping
camera capture enabled.

Each video follows the intervals in the frame index, with the last saved
image held until the next one. Real robot timestamps come from the recorder's
wall clock, not the camera's sensor timestamp. Simulator timestamps are also
wall-clock times, taken when rendered frames are recorded, rather than
simulation time. These videos therefore retain pauses between captures;
they do not turn sparse images into a continuous measurement of the scene.
The final frame has no following timestamp, so its display duration is
inferred and recorded in `result.json` under `video_export`.

Each camera's `missing_tick_count` counts sampling times when another
camera supplied an image and this one did not. The MP4 can still contain
every saved frame. For real robots, automatic export reports the longest
gap for each camera if it exceeds both one second and twice the requested
sample interval. Exporting again cannot fill a gap in the recording.

If encoding fails, you can retry it from the saved frames. The same
command also exports a previous recording.

```bash
openrua demo <trial-directory> --camera-only
```

This reads the saved frames without starting the robot or agent. To make the
edited demonstration with commands beside the camera views, keep the
existing command:

```bash
openrua demo <trial-directory>
```

This produces `demo.mp4` at the selected editing speed. It is separate from
the per-camera videos. Frames from previous runs are kept as recorded;
their original capture intervals are not changed by either export.
