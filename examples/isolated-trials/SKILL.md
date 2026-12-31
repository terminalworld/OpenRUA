---
name: isolated-trials
description: Run a reviewed OpenRUA experiment from the host, with a fresh project and separate records for each task. Use when asked to isolate trials.
---

Run from the outer project on an authorized host with OpenRUA installed.
Inside a task sandbox, report the host command to the operator. Never start a
nested experiment or request access to the Docker socket.

1. Read the experiment plan. Confirm the requested robot, model, inputs and budget.
   Review the configuration and startup checks. With a real robot, confirm the
   operator has prepared the scene for this trial. When backend.launch is absent,
   the external operator keeps the service running across trials.
2. Use the script in this skill once per trial. Run it with --help for options.
   If the plan excludes personal OpenRUA skills, pass `--no-personal-skills`.
   Use a fresh directory and preserve the user's task wording. Let OpenRUA ask
   for trust unless the user explicitly authorized unattended workspace creation.
3. Wait for the process to exit. Read the result and report the task outcome,
   termination and cleanup separately. Stop on interruption, missing evidence
   or incomplete cleanup. Preserve the directory for inspection.
4. Continue only as the experiment plan allows. Never assume a physical scene
   has reset. Leave existing services to their owner.

Example from this skill's directory in a prepared simulation environment

```sh
python3 scripts/trial.py /tmp/panda-first panda "Describe the object on the table." --sim robosuite
```
