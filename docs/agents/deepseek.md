# DeepSeek Harness (preview)

OpenRUA installs the official DeepSeek CLI and the community
[dsh-pi-tui](https://github.com/XMoon/dsh-pi-tui) frontend. The frontend can
access your project and provider credentials. Use this integration only if
you trust both packages.

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs DeepSeek Harness
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent deepseek
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

Use `/login` to configure a provider, then `/model` to select a model.
Type your first message in the terminal. Leave `--model` and any opening
message off the launch command.

## Try a first task

Review the agent’s permissions before sending a task. This preview needs
open network access and uses your provider’s account and billing settings.

> Read one message from `/joint_states`. List the joint names without moving the robot.

## Before you leave

`/exit` closes the terminal but leaves the DeepSeek service running. If
you plan to switch agents in the same environment, finish any background
work and [stop the service](../install.md#sign-in-inside-the-sandbox) first.

Save programs and notes in the project. Sign-in happens in the sandbox.
Stopping or replacing the sandbox removes logins and chats stored only there.
If you keep it running, [find the session](../projects.md#find-a-session-after-closing-the-terminal)
and reconnect with `openrua agent --name NAME`.

This preview supports the native terminal only. See [sandbox sign-in and limitations](../install.md#sign-in-inside-the-sandbox)
for details on network controls and what was tested.
