# Claude Code

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs Claude Code
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent claude-code
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

OpenRUA can reuse a file-based Claude Code login in `~/.claude`. If prompted,
open the sign-in link in your browser and paste the code back into the
terminal. You can also sign in ahead of time with `openrua login claude-code`.

To use API billing, [configure an Anthropic API key](../install.md#explicit-api-authentication).
If a login exists only in your system keychain, see
[how OpenRUA finds credentials](../install.md#claude-code-and-codex).

## Try a first task

Check the permission mode in Claude Code, then try this request.

> Read one message from `/joint_states` and tell me which joints you can see. Leave the robot still.

## Continue your project

Your files stay in the project. To keep native conversations across sandbox
rebuilds, choose a [history name](../projects.md#keep-native-history-across-sandbox-rebuilds)
when starting a new session in the configured project.

```sh
openrua agent claude-code --history calibration
```

Reuse the name only with the same account, project and agent. While the
session is running, `openrua agent --resume` opens the native conversation
picker. For [shared chat](../terminal.md) or [recorded tasks](../running-experiments.md),
use a separate session.
