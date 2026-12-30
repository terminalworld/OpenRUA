"""Record camera export outcomes without changing the task outcome.

The caller holds the trial's writer claim and supplies a redacted result.
"""

from __future__ import annotations

import shlex
from pathlib import Path

from openrua.demo.cameras import export_camera_videos
from openrua.runner import record


def _say(text: str) -> None:
    try:
        print(text, flush=True)
    except OSError:
        pass


def export_videos(trial_dir: Path, rec: dict, *, secrets=()) -> None:
    """Export after resource cleanup, keeping failures in ``video_export``."""
    retry = f"openrua demo {shlex.quote(str(trial_dir))} --camera-only"
    if (rec.get("cleanup") or {}).get("errors"):
        rec["video_export"] = {"status": "skipped", "errors": [
            "Resources could not be fully stopped. Export the saved frames after cleanup."]}
        record.write_result(trial_dir, rec)
        _say(f"[trial] Cleanup is incomplete. Once it finishes, export any saved frames with {retry}")
        return
    recording = rec.get("recording")
    if recording is not None and not any(c["count"] for c in recording["cameras"].values()):
        rec["video_export"] = {"status": "empty", "errors": []}
        record.write_result(trial_dir, rec)
        _say("[trial] No camera frames were saved. There is no video to export.")
        return
    rec["video_export"] = {"status": "exporting"}
    record.write_result(trial_dir, rec)
    detail = ("External drivers are unchanged." if rec.get("service_owner") == "external"
              else "OpenRUA released this run's resources.")
    _say(f"[trial] The task has ended. {detail} Exporting camera videos.")
    try:
        rec["video_export"] = export_camera_videos(trial_dir / "frames", trial_dir / "videos")
    except KeyboardInterrupt:
        rec["video_export"] = {"status": "canceled", "errors": ["Video export was interrupted."]}
        _say(f"[trial] Video export stopped. Your task result and recorded frames are saved. To retry, run {retry}")
        raise
    except Exception as exc:
        rec["video_export"] = {"status": "failed", "errors": [str(exc)]}
    finally:
        rec["video_export"] = record.scrub_value(rec["video_export"], secrets)
        record.write_result(trial_dir, rec)
    report = rec["video_export"]
    saved = {name: info for name, info in report.get("cameras", {}).items() if info.get("file")}
    if saved:
        noun = "video" if len(saved) == 1 else "videos"
        _say(f"[trial] {len(saved)} {noun} saved in {trial_dir / 'videos'}")
        for name, info in saved.items():
            gap = info["max_frame_interval_s"]
            if rec.get("record_fps") and gap > max(1, 2 / rec["record_fps"]):
                _say(f"[trial] {name} had a {gap:.1f}s gap between frames.")
    if report["status"] == "empty":
        _say("[trial] No camera frames were saved. There is no video to export.")
    elif report["status"] != "completed":
        _say("[trial] Some frames could not be exported. The original recording is still available."
             if saved else "[trial] Video export failed. Check the recording and the error below.")
        for error in report.get("errors", []):
            _say(f"[trial] {error}")
        _say(f"[trial] See {trial_dir / 'result.json'} for details.")
        if report["status"] == "failed" or any(not c.get("file") for c in report["cameras"].values()):
            _say(f"[trial] To retry video export, run {retry}")
