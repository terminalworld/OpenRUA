# Examples

Choose the interaction you want:

| Tutorial | What you will do |
|---|---|
| [Pass a camera check to the next agent](panda-observation/README.md) | Measure depth in a Panda simulation and reuse the program for the wrist camera in a fresh terminal |
| [Your first shared robot session](shared-session.md) | Start one simulated robot, chat through the terminal or browser, inspect saved images, and reconnect without losing the running session |
| [First task in simulation](first-task.md) | Give the agent one task with `openrua exec`, which records the run, or use its original terminal with `openrua agent` |
| [Isolated trials](isolated-trials/README.md) | Run a project script directly or as a skill and inspect the task result and cleanup for each trial |
| [Your real robot](real-robot.md) | Connect a ROS 2 robot with `openrua connect` ([guide](../docs/connect.md)), which goes on into a conversation on it and makes it your default robot, or describe it in a profile yourself; then talk to the agent on it or record a run with `openrua exec`; hardware validation is separate from the simulation walkthroughs |

Start with [Install](../docs/install.md) for Docker, your agent's login, and
image preparation. For scored trials and experiment artifacts, use
[Running experiments](../docs/running-experiments.md).
