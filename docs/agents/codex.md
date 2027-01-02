# Codex

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs Codex
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent codex
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

OpenRUA can reuse a file-based Codex login in `~/.codex`. If prompted, open
the device sign-in link in your browser and enter the code shown in the
terminal. You can also sign in ahead of time with `openrua login codex`.

To use API billing, [configure an OpenAI API key](../install.md#explicit-api-authentication).
If a login exists only in your system keychain, see
[how OpenRUA finds credentials](../install.md#claude-code-and-codex).

## Try a first task

Check the permission mode in Codex, then try this request.

> List the camera topics and save one RGB image in the project. Leave the robot still.

## Continue your project

Your files stay in the project. To keep native conversations across sandbox
rebuilds, choose a [history name](../projects.md#keep-native-history-across-sandbox-rebuilds)
when starting a new session in the configured project.

```sh
openrua agent codex --history calibration
```

Reuse the name only with the same account, project and agent. While the
session is running, `openrua agent --resume` opens the native conversation
picker. For [shared chat](../terminal.md) or [recorded tasks](../running-experiments.md),
use a separate session.
