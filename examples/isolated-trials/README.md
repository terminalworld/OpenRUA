# Run an experiment from your own project

Keep the experiment plan in your project. Give each task a fresh directory
and save its records alongside it. Your script chooses the next task.
OpenRUA prepares and releases the environment for each call to `exec`.

## Try one task

Use a host with [OpenRUA and the simulation images](../first-task.md)
ready. From the repository root, pick a directory that does not exist yet.

```sh
python3 examples/isolated-trials/scripts/trial.py /tmp/panda-01 panda \
  "Describe the object on the table." --sim robosuite
```

Confirm trust for the new project. For unattended use, pass
`--trust-workspace` only when you control the location and inputs.
Inspect the trial directory after the command exits.

| File or folder | What to check |
| --- | --- |
| `command.json` | The exact arguments sent to OpenRUA |
| `project/` | Files visible in the task workspace |
| `records/<label>/trial/trials/<task>/seed0/result.json` | Termination, task success, resource cleanup and who managed the service |
| `provenance.json` beside the result | The resolved configuration and runtime details |

The default robosuite scene scores lifting the cube. Describing it can leave
`success` false even when the agent answers and exits normally. Check the
transcript against the task. A zero script exit means the run finished with
a record and completed cleanup. It does not certify task success.

## Use the same script as a skill

Install this directory into the outer project where you plan experiments.

```sh
openrua skills -C /path/to/project add ./examples/isolated-trials
cd /path/to/project
python3 .agents/skills/isolated-trials/scripts/trial.py --help
```

Open that project in a host coding agent and ask it to use
[isolated-trials](SKILL.md) for a second task in a new folder. To test
interruption, press Ctrl+C during the task and wait for cleanup. Check
both results before deciding whether to continue. The script refuses to
reuse a folder, even after an interrupted run.

A fresh project keeps prior task files out of the next workspace.
Pass `--no-personal-skills` to the script to leave your personal OpenRUA
skills out of the trial too. Check `personal_skills_enabled` in the trial's
`provenance.json` to confirm the setting. The account, mounted robot files
and a physical scene can still be shared. Pin those inputs as your protocol
requires. Use
[`bench`](../../docs/running-experiments.md) for benchmark trials.

## Use a reviewed robot configuration

On a supervised setup, pass the project's robot YAML path in place of
`panda` and omit `--sim`. For cameras that support it, use
`--record-fps 10 --record-wait 20` to request 10 frames per second and
wait up to 20 seconds for the first saved frames. Confirm who owns the
drivers and review any startup motion before each trial. An external
service stays up across runs. The operator verifies the physical scene
and decides when the next trial can start.
