# Pi (preview)

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs Pi
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent pi
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

Run `/login` in Pi, choose a provider and follow its instructions.
[Pi can run tools without asking first](https://github.com/earendil-works/pi/blob/main/packages/coding-agent/docs/security.md).
Start in simulation with a project you trust.

If your message starts with `@`, type it directly in Pi. On the command
line, Pi treats a leading `@` as a file reference.

## Try a first task

Review the agent’s permissions before sending a task. This preview needs
open network access and uses your provider’s account and billing settings.

> List the ROS 2 topics and save their names in a text file in this project. Leave the robot still.

## Before you leave

Save programs and notes in the project. Sign-in happens in the sandbox.
Stopping or replacing the sandbox removes logins and chats stored only there.
If you keep it running, [find the session](../projects.md#find-a-session-after-closing-the-terminal)
and reconnect with `openrua agent --name NAME`.

This preview supports the native terminal only. See [sandbox sign-in and limitations](../install.md#sign-in-inside-the-sandbox)
for details on network controls and what was tested.
