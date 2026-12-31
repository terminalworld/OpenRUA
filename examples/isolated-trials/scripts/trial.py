#!/usr/bin/env python3
"""Run one OpenRUA task in a new directory. Keep records outside the agent's project."""

import argparse
import json
from pathlib import Path
import subprocess
import sys


def execute(command):
    # The child handles terminal interrupts. Wait for its final record and cleanup.
    process = subprocess.Popen(command)
    try:
        return process.wait()
    except KeyboardInterrupt:
        # The terminal sent SIGINT to the entire foreground process group.
        process.wait()
        return 130


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="new directory for this trial")
    parser.add_argument("robot", help="robot type or path to a reviewed robot configuration")
    parser.add_argument("task", help="one task sentence")
    parser.add_argument("--sim", help="simulator for a robot type")
    parser.add_argument("--agent")
    parser.add_argument("--model")
    parser.add_argument("--wall-clock-min", type=float)
    parser.add_argument("--record-wait", type=float)
    parser.add_argument("--record-fps", type=float)
    parser.add_argument("--no-personal-skills", action="store_true",
                        help="omit the OpenRUA personal skills mount for this trial")
    parser.add_argument("--no-record", action="store_true")
    parser.add_argument("--trust-workspace", action="store_true",
                        help="trust the new empty project without an interactive prompt")
    args = parser.parse_args()
    folder = args.directory.expanduser().absolute()
    try:
        folder.mkdir(parents=True)
    except FileExistsError:
        parser.error(f"{folder} already exists. Choose a fresh directory for the next trial.")
    project = folder / "project"
    project.mkdir()
    records = folder / "records"
    command = ["openrua", "exec", args.robot, args.task, "-C", str(project),
               "--runs-root", str(records), "--run-id", "trial"]
    for key in ("sim", "agent", "model", "wall_clock_min", "record_wait", "record_fps"):
        value = getattr(args, key)
        if value is not None:
            command.extend(["--" + key.replace("_", "-"), str(value)])
    if args.no_personal_skills:
        command.append("--no-personal-skills")
    if args.no_record:
        command.append("--no-record")
    if args.trust_workspace:
        command.append("--trust-workspace")
    (folder / "command.json").write_text(json.dumps(command, indent=2) + "\n")
    code = execute(command)
    results = list(records.glob("*/trial/trials/*/seed*/result.json"))
    if len(results) != 1:
        print(f"Expected one result under {records}. Check the run before continuing.", file=sys.stderr)
        return code or 1
    result = json.loads(results[0].read_text())
    print(f"Result in {results[0]}")
    score = "scene success" if "scene_task_language" in result else "task success"
    print(f"Termination {result['termination']}, {score} {result.get('success')}, "
          f"cleanup {result['cleanup']['status']}")
    if code:
        return code
    if (result["termination"] != "self_finished" or result["cleanup"]["status"] != "completed"
            or result.get("anomaly") or result.get("interrupted")
            or (result.get("recording") or {}).get("status") in {"failed", "incomplete"}):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
