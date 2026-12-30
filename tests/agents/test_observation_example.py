"""A project can ship its own headless adapter alongside a camera program."""

from pathlib import Path

from openrua.testing import check_manifest


def test_example_selects_a_camera_and_uses_the_managed_manifest():
    example = Path(__file__).resolve().parents[2] / "examples/panda-observation"
    agent = check_manifest(example / "plugin/observe.yaml")
    for view, camera in [("table", "agentview"), ("wrist", "robot0_eye_in_hand")]:
        argv = agent.launch_argv("sandbox", f"Capture the {view} view.", "camera", 1, None)
        assert argv[-6:] == ["python3", "scripts/observe_table.py", "--machine",
                             "/robot/machine.yaml", "--camera", camera]
