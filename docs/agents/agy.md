# Google Antigravity CLI (preview)

Open your robot project in the [Antigravity CLI](https://antigravity.google/docs/cli/reference/).
OpenRUA prepares the environment. Antigravity handles the terminal, model
selection and permission prompts.

[Install OpenRUA](../install.md#the-package) on Linux with Docker and Python 3.10 or newer.
OpenRUA installs the agent CLI in the sandbox on first use.

```sh
pip install -U openrua
```

## Start with a Gemini API key

This preview uses [Gemini API billing](https://antigravity.google/docs/install/).
Model requests can incur charges. Store just the key in a private file
outside the project. To make Antigravity your personal default, run

```sh
openrua config set --user --agent agy --auth api --api-key-file /absolute/path/to/gemini.key
openrua agent agy
```

To keep your current default, add the following entry under `agents` in
`~/.openrua/config.yaml`. Keep the other entries.

```yaml
agents:
  agy:
    auth:
      mode: api
      key_file: /absolute/path/to/gemini.key
```

Run `openrua agent agy` in your project. Choose a simulation on first
use. Complete Antigravity's initial setup, then try asking it to read
`/joint_states` and list the joint names without moving the robot.

## What carries over

* The agent sees your project at `/workspace`. Save programs, observations
  and notes there. The sandbox has its own Antigravity configuration.
  This preview does not import Google account sessions or host history.
  Save important decisions in the project before stopping the sandbox.
  The preview cannot reopen chats with `openrua agent --resume`.
* OpenRUA mounts a private copy of the key read only and passes it to
  the CLI inside the sandbox. Protect the session directory. After stopping
  the session, use `openrua clean --name NAME` once you no longer need
  its local files.
* The native terminal runs with an embedded server. Shared chat, batch
  tasks, named history, and OpenRUA controls for disabling web search or
  account connectors are unavailable in this preview.

## Validation

Tested the official Linux x64 archive for version 1.6.7 on Jazzy and
Humble. With external networking disabled and a synthetic key, the CLI
opened its initial setup screen. Google authentication, model calls,
task execution and arm64 installation remain unverified.
