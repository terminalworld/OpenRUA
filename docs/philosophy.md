---
summary: Why OpenRUA gives coding agents a workspace and keeps what you build in your robot project
read_when:
  - You want to understand Vibe Roboting and the design behind OpenRUA
  - You are deciding what belongs in OpenRUA and what belongs in a robot project
---

# Why a coding project?

> **Turn your robot into a coding project.**

The first time you sit down with a robot, you might ask your coding agent
to show you what the robot sees. It writes a short program to save an image
from the camera. In the picture, you spot a cup on the table.

> Can you tell how far the cup is from the camera?

You already have the beginnings of a program that can answer that question.

## Vibe Roboting

Imagine a camera on the wrist of a simulated arm. It provides both color
and depth, but so far your script reads only the color image.

Together you extend the script to save a depth image you can look at and
the raw measurements you can compute with. You pick a point on the cup
and ask your agent to label it with the measured depth. You keep the script
and a note about the camera's units.

The next day you open a fresh conversation in the same directory. The cup
has moved. Your agent can run the script again, find the cup in the new
picture and check the depth there.

**The picture is new. The program is yours to keep.**

That's the experience we call *Vibe Roboting*. Describe an idea, see what
happens in the physical world or in simulation, and let what you see shape
your next request. You can open the code at any point and change it yourself.

## Workspace as Harness

A coding agent already knows how to explore a directory, read documentation,
run commands and test code. How much more do we need to build before it can
work with a robot?

Our [research](https://arxiv.org/abs/2610.02459) explores a simple answer.
OpenRUA prepares the environment and connects Claude Code, Codex or another
coding agent to the robot's native ROS 2 interfaces. The agent can use the
standard CLI to discover what the robot offers and the client library to
write programs. It can inspect a sensor reading as a file, just as it would
inspect the output of a test. This approach works without relying on a
vision-language-action (VLA) model.

We call this design **Workspace as Harness**. The workspace gives the agent
robot documentation, current interface details and a few starter tools.
The agent decides which observations to collect, what code to write and how
to check its work. Add a force sensor to the gripper and have its driver
publish readings on a ROS 2 topic. The agent can discover it with the same
tools it used to find the camera.

> How does the force change as the gripper closes?

## What should grow?

**As coding agents improve, OpenRUA can prescribe less up front while your
project grows richer with use.**

Rich Sutton's [*The Bitter Lesson*](https://www.cs.utexas.edu/~eunsol/courses/data/bitter_lesson.pdf)
inspires a question we return to as models improve. Which parts of the
guidance we supply today can a more capable agent work out on its own?
We want to keep testing how much of that guidance we can remove.

Your project has a different job. It holds the things you and your agent
have figured out about **your** robot. Which driver starts reliably? Where
is the camera mounted? How did you check the calibration? If you move the
camera, the old calibration may no longer apply, but the program you wrote
to check it can still be useful.

This distinction guides contributions too. A fix that lets any project
read a supported sensor stream belongs in OpenRUA. A routine for inspecting
cups on your workbench can live in your project. You can share that routine
with its assumptions and a sample observation so someone else can adapt it
to their own setup.

## Choose who runs the project

A team can keep the driver, calibration and startup script in Git and let
OpenRUA run that script for each task. A lab can also keep its own driver
running across tasks. In both cases the agent uses the robot's native ROS 2
interfaces. The difference is who starts and stops the driver.

A project can grow its own [experiment script](../examples/isolated-trials/README.md).
It can decide what to run next while OpenRUA prepares and releases each
task environment. With ROS 2 already set up, you can run the project's
programs directly and manage the environment yourself.

## Try it in two conversations

Start in a [robot project](projects.md) with a camera.

> Save a picture from the camera. Keep the program in this project and
> write down how to run it and check the result.

Open a [new conversation in the same project](projects.md#continue-your-work).

> Use the program we saved to take a new picture. Keep the original too.
> Show me the two images side by side and tell me what changed.

If you find yourself doing that often, [save it as a project skill](skills.md).
