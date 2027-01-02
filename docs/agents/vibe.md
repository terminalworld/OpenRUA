# Mistral Vibe (preview)

Open a robot project in [Mistral Vibe](https://github.com/mistralai/mistral-vibe).
Vibe owns the terminal and its approval prompts. OpenRUA starts the robot
environment and opens Vibe in the project directory.

[Install OpenRUA](../install.md#the-package) on Linux with Docker and Python 3.10 or newer.
OpenRUA installs the agent CLI in the sandbox on first use.

```sh
pip install -U openrua
```

## Start with a Mistral API key

This preview uses the Mistral API, which can incur charges. Keep a file
containing just the key outside the project. The following command makes
Vibe your personal default agent and saves the file path.

```sh
openrua config set --user --agent vibe --auth api --api-key-file /absolute/path/to/mistral.key
openrua agent vibe
```

To keep your current default, add this entry under `agents` in
`~/.openrua/config.yaml` instead. Preserve the other entries.

```yaml
agents:
  vibe:
    auth:
      mode: api
      key_file: /absolute/path/to/mistral.key
```

Run `openrua agent vibe` in the project. If it's new, choose a simulation
and confirm the environment. Once Vibe is ready, try asking it to read
`/joint_states` and describe the joints it sees. Choose the model inside
Vibe, or provide a Vibe model alias with `--model`.

## What to expect

* The preview pins Vibe **3.2.10**. It uses a private Vibe home for
  this sandbox. It does not import your host Vibe settings, subscription
  login, plugins or chat history. The session profile contains a copy
  of the API key. Keep it private. After stopping the session, use
  `openrua clean --name NAME` only when you no longer need its local files.
* If you keep the session running, use `openrua agent --resume` to ask
  Vibe for its conversation picker. Save programs and observations in
  the project before switching agents or stopping the session. Named
  history across sandbox rebuilds is unavailable for Vibe.
* Use the native terminal for Vibe. Shared chat, connection setup,
  `exec` and benchmarks require other agent capabilities. This preview
  rejects requests to turn off web search or account connectors that
  it cannot enforce.
* Checked installation on ROS 2 Jazzy and Humble, native terminal
  startup and access to Panda joint states from the sandbox in simulation.
  Offline tests with a synthetic key reached Vibe's initialization screen.
  Online authentication, inference and resuming an actual chat remain
  unverified.
