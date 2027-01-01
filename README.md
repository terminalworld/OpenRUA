<div align="center">

<h1>Vibe Roboting with&nbsp;<picture><source media="(prefers-color-scheme: dark)" srcset="docs/media/terminal-dark.svg"><source media="(prefers-color-scheme: light)" srcset="docs/media/terminal-light.svg"><img src="docs/media/terminal-light.svg" width="38" height="24" alt=""></picture>&nbsp;OpenRUA</h1>

**Let Your Claude Code or Codex Control Any Robot, Real or Simulated**

*Through the standard ROS&nbsp;2 CLI and client library, without relying on any VLA model.*

[Website (openrua.sh)](https://openrua.sh) · [Paper (ICLR 2027)](https://arxiv.org/abs/2610.02459) · [PyPI](https://pypi.org/project/openrua/) · [Docs](docs/README.md) · [Terminal World Labs](https://terminalworld.ai)

[![ICLR 2027](https://img.shields.io/badge/ICLR-2027-4b44ce.svg)](https://arxiv.org/abs/2610.02459)
[![Website](https://img.shields.io/badge/website-openrua.sh-4b6543)](https://openrua.sh)
[![CI](https://github.com/terminalworld/OpenRUA/actions/workflows/ci.yml/badge.svg)](https://github.com/terminalworld/OpenRUA/actions/workflows/ci.yml)
[![arXiv](https://img.shields.io/badge/arXiv-2610.02459-b31b1b.svg)](https://arxiv.org/abs/2610.02459)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24734995.svg)](https://doi.org/10.5281/zenodo.24734995)
[![Python](https://img.shields.io/badge/python-3.10%2B-blue)](pyproject.toml)
[![ROS 2](https://img.shields.io/badge/ROS%202-22314E?logo=ros&logoColor=white)](docs/architecture.md)
[![License](https://img.shields.io/badge/license-Apache--2.0-green)](LICENSE)<br>
[![Stars](https://img.shields.io/github/stars/terminalworld/OpenRUA)](https://github.com/terminalworld/OpenRUA/stargazers)
[![Forks](https://img.shields.io/github/forks/terminalworld/OpenRUA)](https://github.com/terminalworld/OpenRUA/forks)
[![Watchers](https://img.shields.io/github/watchers/terminalworld/OpenRUA)](https://github.com/terminalworld/OpenRUA/watchers)

https://github.com/user-attachments/assets/5da8fee1-4e49-4035-87b9-a768f8e7c3b2

*Watch Codex observe a simulated robot, write and run code, and save images, programs and notes in one coding project. [More demos](docs/demos.md).*

</div>

A [robot-use agent](https://web.mit.edu/phillipi/www/writing/robot-use-agents.html) (RUA)
uses a robot just as a computer-use agent uses a computer.

[OpenRUA](https://openrua.sh) connects off-the-shelf coding agents to robots through their native
ROS&nbsp;2 interfaces. The agent works in a workspace containing robot
documentation and starter tools, writes perception and control programs, and
uses execution feedback to continue the task.

> **Turn your robot into a coding project.**
>
> Your agent explores the robot like a live codebase, pulls sensor streams
> into files for reading, and runs commands and programs to move it.
>
> *Start playing with your robot like you code a project :)*

## <img src="docs/media/fluent/sparkles.svg" width="30" height="24" alt="">News

**One robot project. [13 coding agents.](#supported-agents)**

Ask Codex to write a camera check, then [switch to Claude Code](docs/projects.md#switch-agents-without-restarting-the-robot)
to run it without restarting the simulation. Six agents ship with OpenRUA 0.43.0.
[Try seven more on `main`](docs/install.md#sign-in-inside-the-sandbox).

- **Dec 31, 2026** · [OpenRUA 0.43.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.43.0)
  now opens your agent’s own terminal by default.
- **Dec 30, 2026** · **[Your coding project is your robot workspace.](docs/projects.md)**
  Keep programs, observations and experiments together, from simulation to hardware.
  [v0.36.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.36.0)
- **Dec 17, 2026** · 🎉 Our paper, [*OpenRUA: Robot-Use Agents Are Zero-Shot Visuomotor Policies*](https://arxiv.org/abs/2610.02459),
  was accepted to **ICLR 2027**!
- **Nov 16, 2026** · 🦾 OpenRUA **solved 23 of 30 trials** across 10 tabletop tasks
  on a real Franka Panda, directly over ROS&nbsp;2 with no task-specific training or
  sim-to-real code. [Videos and execution traces](https://anon-openrua.github.io/)

<details>
<summary>Earlier announcements</summary>

- **2026-11-30:** **The OpenRUA website is live at [openrua.sh](https://openrua.sh)**,
  with the launch film, an interactive ROS&nbsp;2 studio, and a selector
  for supported agents, robots, simulators and benchmarks.
  ([v0.33.2](https://github.com/terminalworld/OpenRUA/releases/tag/v0.33.2))
- **2026-10-30:** Recorded trials now export per-camera MP4 videos automatically
  (with configurable `--record-fps` and `--record-wait`), while Kimi Code and
  ZCode support native API provider manifests.
  ([v0.33.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.33.0),
  [v0.33.1](https://github.com/terminalworld/OpenRUA/releases/tag/v0.33.1))
- **2026-10-29:** Codex and ZCode clarification questions are now answerable
  directly in the terminal and browser, with live startup stages and faster
  model discovery.
  ([v0.31.2](https://github.com/terminalworld/OpenRUA/releases/tag/v0.31.2),
  [v0.32.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.32.0))
- **2026-10-25:** Added **Kimi Code** and **ZCode** previews alongside Claude
  Code and Codex, with native model catalogs, native permission modes,
  in-session `/setup` and a persistent fullscreen terminal.
  ([v0.24.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.24.0),
  [v0.25.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.25.0),
  [v0.27.2](https://github.com/terminalworld/OpenRUA/releases/tag/v0.27.2))
- **2026-10-24:** Robot setup, environment files and ongoing development now
  belong to the coding project for both real robots and simulation.
  ([v0.23.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.23.0))
- **2026-10-21:** Your coding agent can connect a real robot with you, preparing
  its drivers and checking the setup step by step.
  ([v0.13.0](https://github.com/terminalworld/OpenRUA/releases/tag/v0.13.0))
- **2026-10-01:** **The paper is out:** [OpenRUA: Robot-Use Agents Are Zero-Shot Visuomotor Policies](https://arxiv.org/abs/2610.02459).
- **2026-09-14:** OpenRUA is public. Give Claude Code or Codex a robot,
  simulated or real.
  ([v0.0.7](https://github.com/terminalworld/OpenRUA/releases/tag/v0.0.7))

</details>

[All news](docs/news.md) · [Changelog](CHANGELOG.md)

## <img src="docs/media/fluent/rocket.svg" width="30" height="24" alt="">Quick start

On **Linux with Python 3.10 or newer**, run:

```sh
pip install -U openrua
mkdir my-robot-project
cd my-robot-project
openrua
```

Choose a simulation and a coding agent. OpenRUA guides you through Docker
setup and sign-in, then opens the agent's own terminal in your project.
The first launch can take a few minutes. Once the robot is ready, try this request.

> Look through the cameras and describe the scene, without moving the robot.

See [installation](docs/install.md) for requirements and authentication.

### Connect your own robot

In your project, run `openrua connect`. Your coding agent works with you to
identify the robot, prepare its ROS 2 drivers and save its setup in the project.
See [connect a real robot](docs/connect.md) for the walkthrough.

## <img src="docs/media/fluent/compass.svg" width="30" height="24" alt="">Ways to work

| Workflow | Start with |
|---|---|
| [The agent's own terminal](examples/first-task.md#1a-the-agents-own-terminal) | `openrua` or `openrua agent` |
| [Shared terminal chat](docs/terminal.md) | `openrua --shared` |
| [Browser chat](docs/sessions.md) | `openrua --gui` |
| [One recorded task](docs/projects.md#run-a-task-without-the-interactive-interface) | `openrua exec "<task>"` |

[Explore examples](examples/README.md) · [Try two cameras without an agent login](examples/first-view.md) · [Hand a project to another agent](examples/panda-observation/README.md)

## <img src="docs/media/fluent/light-bulb.svg" width="30" height="24" alt="">Why OpenRUA

- <img src="docs/media/fluent/laptop.svg" width="20" height="20" alt=""> **Your coding agent, ready for robot work.** Use Claude Code or Codex with
  your account or API key. OpenRUA prepares the ROS 2 tools, simulators and
  configured drivers in containers, keeping their dependencies separate from
  your host setup.
- <img src="docs/media/fluent/speech-balloon.svg" width="20" height="20" alt=""> **Work with the robot while your agent works.** Inspect camera images and
  tool activity, send a follow-up instruction, and stop an action from a shared
  conversation in the terminal or browser.
- <img src="docs/media/fluent/file-folder.svg" width="20" height="20" alt=""> **Keep building on what you learn.** Programs, observations and notes stay
  in your project across conversations. Useful methods can become skills your
  agent reuses in later work, in simulation or on hardware.

## <img src="docs/media/fluent/gear.svg" width="30" height="24" alt="">How it works

[![OpenRUA paper overview: an off-the-shelf coding agent runs commands and programs through native ROS 2 interfaces, saves observations as files and inspects feedback to control a real or simulated robot.](docs/media/paper-overview.png)](docs/media/paper-overview.pdf)

*Overview from our [paper](https://arxiv.org/abs/2610.02459). Click the figure for the original PDF.*

The agent decides when to observe, what program to write and how to check the
result. It works through the robot's native interfaces. See
[how the pieces fit together](docs/architecture.md) and
[why we chose a coding project](docs/philosophy.md).

## <img src="docs/media/fluent/laptop.svg" width="30" height="24" alt="">Supported agents

Run `openrua` to choose an agent, or start directly with `openrua agent codex`.
Each agent keeps its own model and permission controls. You can
[switch agents](docs/projects.md#switch-agents-without-restarting-the-robot)
without moving your files or restarting the simulator.

| Availability | Native terminals |
|---|---|
| **Supported** | [Claude Code](https://claude.com/claude-code) · [Codex](https://github.com/openai/codex) |
| **Preview** | [Kimi Code](docs/agents/kimi.md) · [ZCode](docs/agents/zcode.md) · [Google Antigravity](docs/agents/agy.md) · [Mistral Vibe](docs/agents/vibe.md) |
| [Preview on `main`](docs/install.md#sign-in-inside-the-sandbox) | OpenCode · Qwen Code · MiniMax Code · Grok Build · Pi · GitHub Copilot CLI · Gemini CLI |

[Shared chat](docs/terminal.md) and [recorded tasks](docs/projects.md#run-a-task-without-the-interactive-interface)
are available with Claude Code, Codex, Kimi Code and ZCode.

<details>
<summary>How to start each agent</summary>

To choose an agent for shared chat, use `--agent`, as in `openrua --shared --agent codex`.

Google Antigravity requires a Gemini API key and Mistral Vibe requires a Mistral API key.
For the seven [previews on `main`](docs/install.md#sign-in-inside-the-sandbox),
install from source and sign in inside the sandbox. Save your work in the project
before switching agents. Removing the sandbox also removes logins and chats stored only inside it.

| Agent | Open in your project |
|---|---|
| Claude Code | `openrua agent claude-code` |
| Codex | `openrua agent codex` |
| Kimi Code | `openrua agent kimi` |
| ZCode | `openrua agent zcode` |
| Google Antigravity | `openrua agent agy` |
| Mistral Vibe | `openrua agent vibe` |
| OpenCode | `openrua agent opencode` |
| Qwen Code | `openrua agent qwen` |
| MiniMax Code | `openrua agent mcode` |
| Grok Build | `openrua agent grok` |
| Pi | `openrua agent pi` |
| GitHub Copilot CLI | `openrua agent copilot` |
| Gemini CLI | `openrua agent gemini` |

</details>

Run `openrua agents` to see what your installation supports, or [bring another coding agent](docs/agents.md).

## <img src="docs/media/fluent/robot.svg" width="30" height="24" alt="">Supported robots

Start with a bundled simulation robot or connect any ROS 2 hardware.
Robot setup, programs and observations belong to your coding project.

| Robot | Environment |
|---|---|
| Franka Emika Panda (`panda`) | Real hardware; robosuite, ManiSkill, CALVIN, VLABench |
| OpenArm (bimanual) | Real hardware via `openrua connect` |
| Panda on an Omron mobile base (`panda-omron`) | robosuite through RoboCasa and RoboCasa365 |
| Trossen WidowX 250S (`widowx`) | ManiSkill through SimplerEnv |
| AgileX Cobot Magic, two ARX X5 arms (`aloha-agilex`) | RoboTwin |
| **Any ROS 2 robot** | Bring your own ROS 2 drivers via [`openrua connect`](docs/connect.md) or [`openrua probe`](docs/your-own-robot.md) |

OpenRUA builds directly on standard ROS 2 interfaces (`FollowJointTrajectory`,
`GripperCommand`, `Twist`, RGB-D topics, and TF) rather than vendor-specific
SDKs, so any robot with a ROS 2 stack (arms such as UR, xArm, AgileX Piper,
or SO-101, as well as mobile bases, quadrupeds, and humanoids) works with
`openrua connect` or `openrua probe`. If you try OpenRUA on another robot,
we'd love to see your config or demo in
[GitHub Issues](https://github.com/terminalworld/OpenRUA/issues) or a pull request!

## <img src="docs/media/fluent/joystick.svg" width="30" height="24" alt="">Simulation

<a id="supported-simulators"></a>

### Simulators

| Simulator | Engine | Robots |
|---|---|---|
| [robosuite](https://robosuite.ai) | MuJoCo | Panda; Panda-Omron through RoboCasa |
| [ManiSkill](https://maniskill.ai) | SAPIEN / PhysX | Panda, WidowX |
| [RoboTwin](https://robotwin-platform.github.io) | SAPIEN / PhysX | ALOHA-AgileX |
| [CALVIN](https://github.com/mees/calvin) | PyBullet | Panda |
| [VLABench](https://github.com/OpenMOSS/VLABench) | dm_control / MuJoCo | Panda |

The [environment catalog](docs/environments.md) covers native scenes, versions
and configuration choices. [Simulation setup](docs/simulation.md) covers
images and rendering.

### Benchmarks

Run community benchmark scenes with their original success predicates.
`openrua bench` runs task sets as isolated trials and keeps their scores,
agent transcripts and workspace files. `openrua exec` runs one task in your
coding project and records the run.

| Benchmark | Tasks | Simulator |
|---|---|---|
| [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) | Standard manipulation suites and LIBERO-90 | robosuite |
| [LIBERO-PRO](https://github.com/Zxy-MLlab/LIBERO-PRO) | Perturbed LIBERO tasks | robosuite |
| [LIBERO-Plus](https://github.com/sylvestf/LIBERO-plus) | Large-scale perturbations of LIBERO tasks | robosuite |
| [LIBERO-Mem](https://github.com/libero-mem/libero-mem) | Tasks requiring memory | robosuite |
| [RoboCerebra](https://github.com/qiuboxiang/RoboCerebra) | Long-horizon tabletop tasks | robosuite |
| [CaP-Bench](https://github.com/capgym/cap-x) | Tabletop manipulation | robosuite |
| [RoboCasa](https://robocasa.ai) | Kitchen tasks | robosuite |
| [RoboCasa365](https://robocasa.ai) | The 365-task kitchen benchmark | robosuite |
| [ManiSkill](https://maniskill.ai) | Eleven tabletop Panda tasks | ManiSkill |
| [SimplerEnv](https://simpler-env.github.io) | WidowX Bridge tasks | ManiSkill |
| [MIKASA-Robo](https://github.com/CognitiveAISystems/MIKASA-Robo) | Memory-conditioned tasks | ManiSkill |
| [RoboTwin 2.0](https://robotwin-platform.github.io) | Dual-arm manipulation, Easy protocol | RoboTwin |
| [CALVIN](https://github.com/mees/calvin) | Five-task sequences | CALVIN |
| [VLABench](https://github.com/OpenMOSS/VLABench) | Language-conditioned manipulation | VLABench |

[Run experiments and render demos](docs/running-experiments.md) ·
[Full benchmark details](docs/environments.md#supported-benchmarks) ·
[Paper results and model comparisons](docs/results.md)

## <img src="docs/media/fluent/open-book.svg" width="30" height="24" alt="">Documentation

- [Your first shared session](examples/shared-session.md): chat, cameras and the
  robot in one conversation.
- [Connect a real robot](docs/connect.md): prepare and maintain your robot setup.
- [Robot projects](docs/projects.md) and [skills](docs/skills.md): keep developing
  across conversations and reuse useful methods.
- [Terminal controls](docs/terminal.md): messages, history, files and session controls.
- [Extend OpenRUA](docs/agents.md) and [contribute](CONTRIBUTING.md): add agents
  and work on the package.

See the [full documentation index](docs/README.md) for all guides and references.

## <img src="docs/media/fluent/memo.svg" width="30" height="24" alt="">Citation

If you use OpenRUA in your research, please cite our ICLR 2027 [paper](https://arxiv.org/abs/2610.02459):

```bibtex
@inproceedings{chu2027openrua,
  title         = {{OpenRUA}: Robot-Use Agents Are Zero-Shot Visuomotor Policies},
  author        = {Zhaoyang Chu and Earl T. Barr and Claire Le Goues and Peter O'Hearn and Mark Harman and Federica Sarro and He Ye},
  booktitle     = {International Conference on Learning Representations (ICLR)},
  year          = {2027},
  url           = {https://arxiv.org/abs/2610.02459}
}
```

## <img src="docs/media/fluent/scroll.svg" width="30" height="24" alt="">License

[Apache-2.0](LICENSE)

## <img src="docs/media/fluent/speech-balloon.svg" width="30" height="24" alt="">Feedback

Try OpenRUA with your coding agent and robot, and tell us how it goes.
Bug reports, confusing steps, and ideas for improving the experience are welcome
in [GitHub Issues](https://github.com/terminalworld/OpenRUA/issues).
If something fails, include your OpenRUA version, agent, environment, and the
command or steps that led to it. Please remove credentials and private data
from any logs you share.

## <img src="docs/media/fluent/handshake.svg" width="30" height="24" alt="">Contributors

Huge thanks to everyone who has contributed to OpenRUA! If you'd like to help build it, check out [CONTRIBUTING.md](CONTRIBUTING.md).

<a href="https://github.com/terminalworld/OpenRUA/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=terminalworld/OpenRUA" alt="OpenRUA contributors" />
</a>

## <img src="docs/media/fluent/sparkles.svg" width="30" height="24" alt="">Star History

<a href="https://www.star-history.com/?repos=terminalworld%2FOpenRUA&amp;type=date&amp;legend=top-left">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/chart?repos=terminalworld/OpenRUA&amp;type=date&amp;theme=dark&amp;legend=top-left">
    <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/chart?repos=terminalworld/OpenRUA&amp;type=date&amp;theme=light&amp;legend=top-left">
    <img alt="OpenRUA GitHub stars over time" src="https://api.star-history.com/chart?repos=terminalworld/OpenRUA&amp;type=date&amp;theme=light&amp;legend=top-left" width="100%">
  </picture>
</a>
