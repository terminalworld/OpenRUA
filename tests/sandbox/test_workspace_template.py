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
PINNED = "d0839896a759aafb43ccac44bbead3faa848b6571b8ca6dc0c04eb6ea1dd0f8f"


def test_workspace_template_hash_is_unchanged():
    assert workspace.template_hash(load_config("libero_pro")) == PINNED
