# Qwen Code (preview)

## Start in simulation

On [Linux with Docker and Python 3.10 or newer](../install.md#requirements),
run these commands in an empty project directory. OpenRUA installs Qwen Code
in the sandbox on first use.

```sh
pip install -U openrua
openrua agent qwen
```

Confirm that you trust the project directory. Choose **Simulation**,
**Simulation scene**, then **panda / robosuite** and confirm the environment.

## Sign in

Choose an account or provider in Qwen Code and follow the sign-in prompts.
To use a DeepSeek model in Qwen Code, choose **Third-party Providers** and
**DeepSeek API Key** in [Qwen Code's provider settings](https://qwenlm.github.io/qwen-code-docs/en/users/configuration/auth/).
For DeepSeek's own CLI, see [DeepSeek Harness](deepseek.md).

## Try a first task

Review the agent’s permissions before sending a task. This preview needs
open network access and uses your provider’s account and billing settings.

> Look through the cameras and describe the scene without moving the robot.

## Before you leave

Save programs and notes in the project. Sign-in happens in the sandbox.
Stopping or replacing the sandbox removes logins and chats stored only there.
If you keep it running, [find the session](../projects.md#find-a-session-after-closing-the-terminal)
and reconnect with `openrua agent --name NAME`.

This preview supports the native terminal only. See [sandbox sign-in and limitations](../install.md#sign-in-inside-the-sandbox)
for details on network controls and what was tested.
