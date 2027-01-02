# MiniMax Code (preview)

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs MiniMax Code
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent mcode
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

Run `/login` in MiniMax Code and follow the prompts. MiniMax Code starts in
**Auto** mode.

Type your first message in the terminal. An opening message on the
`openrua agent mcode` command line could be interpreted as a subcommand,
so OpenRUA rejects it.

## Try a first task

Review the agent’s permissions before sending a task. This preview needs
open network access and uses your provider’s account and billing settings.

> Inspect the ROS 2 topics and tell me where the joint positions come from. Leave the robot still.

## Before you leave

Save programs and notes in the project. Sign-in happens in the sandbox.
Stopping or replacing the sandbox removes logins and chats stored only there.
If you keep it running, [find the session](../projects.md#find-a-session-after-closing-the-terminal)
and reconnect with `openrua agent --name NAME`.

This preview supports the native terminal only. See [sandbox sign-in and limitations](../install.md#sign-in-inside-the-sandbox)
for details on network controls and what was tested.
