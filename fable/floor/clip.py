"""Continuous footage of one floor-tool cycle with the inherited recorder (``robot.film.Capture``).

    python -m fable.floor.clip TOOL SEED MODE [--name LABEL] [--nominal] [--extra JSON]

Writes ``.local/fable/clips/<label>.mp4`` and a JSON sidecar with the scored record.
"""
import argparse
import json
import os
from pathlib import Path

from . import batch, model, run

ROOT = Path(os.environ.get("FABLE_ROOT") or Path(__file__).resolve().parents[2])
FIELDS = [("Grip drift", "slip_mm", "mm", 10), ("Patch covered", "coverage_pct", "%", None),
          ("Tip reserve", "tip_mm", "mm", None), ("Peak wrist", "wrist_Nm", "Nm", None)]


def record(q, label):
    from robot.film import Capture, camera
    path = ROOT / ".local" / "fable" / "clips" / label
    path.parent.mkdir(parents=True, exist_ok=True)
    focus = (.5 * (q["tool_x"] + q["seam_x"]), .5 * q["wall_y"], .45)

    def film(capture, m, v, t, phase, values):
        values = dict(values, coverage_pct=100. * values["coverage"])
        cams = [camera(focus, 4.3, 118, -30), camera(v.body("head").xpos, 1.15, 150, -24)]
        capture.frame(m, v, t, values, cams, FIELDS, phase.replace("_", " ").capitalize())

    with Capture(path, label, model.settings(q), False) as recorder:
        row = run.execute(q, capture=recorder, film=film)
    path.with_suffix(".fable.json").write_text(json.dumps(batch.plain(dict(label=label, request=q, **row)), indent=1))
    return path.with_suffix(".mp4"), row


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("tool")
    ap.add_argument("seed", type=int)
    ap.add_argument("mode")
    ap.add_argument("--name")
    ap.add_argument("--nominal", action="store_true")
    ap.add_argument("--extra", default="{}")
    a = ap.parse_args()
    q = model.request(tool=a.tool, seed=a.seed) if a.nominal else batch.draw(a.tool, a.seed)
    q = dict(q, mode=a.mode, **json.loads(a.extra))
    video, row = record(q, a.name or f"fxfloor-{a.tool}-{a.seed}-{a.mode}")
    print(video, row["stage"], row["complete"], row["events"])
