# Grok Build (preview)

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs Grok Build
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent grok
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

Wait for the sign-in prompt in Grok Build. It can take a moment to appear.
Follow the instructions in that terminal to complete sign-in.

## Try a first task

Review the agent’s permissions before sending a task. This preview needs
open network access and uses your provider’s account and billing settings.

> Find the camera topics and tell me which ones publish depth images. Leave the robot still.

## Before you leave

Save programs and notes in the project. Sign-in happens in the sandbox.
Stopping or replacing the sandbox removes logins and chats stored only there.
If you keep it running, [find the session](../projects.md#find-a-session-after-closing-the-terminal)
and reconnect with `openrua agent --name NAME`.

This preview supports the native terminal only. See [sandbox sign-in and limitations](../install.md#sign-in-inside-the-sandbox)
for details on network controls and what was tested.
