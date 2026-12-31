"""Pin intentional workspace revisions and detect unrelated template changes.

Each trial records the actual hash; published tags retain historical templates.
Review agent-visible changes before updating this expected artifact hash.
"""
from openrua.config import load_config
from openrua.sandbox import workspace

# Reviewed revision: discrepancies with the live graph are logged in
# machine-discrepancies.yaml (worded as a robot config that can drift);
# tools check where the arm ended up; cameras are entries with their own
# topics; simulation-only statements live in machine.yaml. AGENTS.md points
# any agent at README.md and machine.yaml, and says /workspace is the one
# place kept after the session; the motion tools cancel their goal when
# interrupted; fjt_send takes a position list that starts with a negative
# number and says "canceled" for a goal canceled elsewhere; px2world
# reports missing camera calibration before projecting a depth pixel.
# Camera snapshots create output directories and report image write failures.
# The approach, grasp, verify guide heading uses commas instead of dash punctuation.
# Gripper commands report action failures through their exit status.
# Camera tools subscribe with the ROS sensor data profile.
# Direct motion uses per-arm bounds and requires measured arrival.
# Camera snapshots accept an explicit manifest for the current connection.
# Camera tool help works before installing ROS.
# Motion and depth tools accept --machine. Base pose arguments are parsed
# independently of tolerance flags. Project copies prefer live machine facts.
# Camera snapshots also accept the output path after options.
# Trial file locations stay unchanged.
PINNED = "c0c4e033ce6f58ebd1f3314313cba3f42b3aadb6640d7255da918059fd111b2f"


def test_workspace_template_hash_is_unchanged():
    assert workspace.template_hash(load_config("libero_pro")) == PINNED
