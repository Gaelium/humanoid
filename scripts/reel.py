"""Check selected original files, create a small public EDL and local rough cut."""
import csv
import json
import math
from pathlib import Path

import imageio_ffmpeg as ff
import numpy as np
from PIL import Image, ImageDraw

from robot.film import font, WHITE, TEAL, GREY, NAVY, AMBER
from robot.ledger import ROOT, hash_file, records, atomic
from robot.storage import Budget

CLIPS = ROOT / ".local/clips"
FPS = 20
SIZE = 1280, 720

# Batch, zero-based case, chapter title, narration card.
EDIT = [
    ("featured", 0, "Lateral grip loss", "At 2 N the independent fingers drift sideways during the turn."),
    ("featured", 1, "Same stroke, linked jaws", "Opposed racks center the handle. Both pads still rely on friction."),
    ("featured", 2, "Typical nominal pass", "5 N is the median path-error case among three coordinated passes."),
    ("featured", 3, "The wrist duty limit", "15 N exceeds the assumed roll rating even though the head returns."),
    ("featured", 4, "A fragile base margin", "At 40 N the wheels slip and the load shifts toward a support edge."),
    ("floorfilm", 0, "Wide grip at 15 N", "420 mm spacing and a slower stroke reduce wrist demand."),
    ("floorfilm", 1, "The pad catches", "A 4 mm square lip stalls this synthetic Swiffer head."),
    ("floorfilm", 2, "Free swivel on level floor", "The higher hand swaps sides. A wider shaft swing steers the pad."),
    ("floorfilm", 3, "An assisted crossing", "This 10 N case uses a spring and a 40 mm floor bevel."),
]


def card(title, detail, footer):
    img = Image.new("RGB", SIZE, NAVY)
    draw = ImageDraw.Draw(img)
    draw.text((72, 104), "HOUSEHOLD ROBOT    /    SIMULATION    /    DEVELOPMENT", fill=TEAL, font=font(23,"Bold"))
    draw.text((72, 259), title, fill=WHITE, font=font(52,"Bold"))
    draw.text((73, 355), detail, fill=GREY, font=font(26))
    draw.text((73, 564), footer, fill=AMBER, font=font(23,"Bold"))
    return np.asarray(img)


def build():
    rows = {r["id"]:r for r in records()}
    manifest = []
    out = ROOT/".local/reel.mp4"
    tmp = out.with_suffix(".partial.mp4")
    writer = ff.write_frames(str(tmp), SIZE, codec="libx264", quality=None, fps=FPS,
                             output_params=["-crf","18","-threads","3","-movflags","+faststart"])
    writer.send(None)
    total = 0
    lines = ["# Edit decision list", "", "Local rough cut in `.local/reel.mp4`. All times in seconds.",
             "Each hard cut follows a 3 s title card. Original simulation footage at 1× throughout.",
             "No narration audio. Use the card text as draft narration.", "",
             "| Reel in–out | Original ID | Source in–out | Result | Card |","|---|---|---|---|---|"]
    for batch, idx, title, detail in EDIT:
        meta = json.loads((CLIPS/f"{batch}-{idx:04d}.json").read_text())
        r = rows[meta["id"]]
        assert r["case"] == idx and r["batch"] == batch and not meta["replay"]
        assert hash_file(ROOT/meta["file"]) == meta["sha256"]
        assert hash_file(ROOT/meta["trace"]) == meta["trace_sha256"]
        with (ROOT/meta["trace"]).open() as f:
            trace = list(csv.DictReader(f))
        assert len(trace) == meta["frames"]
        if batch == "featured":
            same = "linked" if r["initial"].get("linked") else "vacuum"
            match = next(q for q in records(batch=same) if q["initial"] == r["initial"])
            assert r["metrics"] == match["metrics"] and r["outcome"] == match["outcome"]
            assert max(float(p["slip_mm"]) for p in trace) <= r["metrics"]["slip_mm"] + .001
            assert math.isclose(float(trace[-1]["error_mm"]),r["metrics"]["end_mm"],abs_tol=1)
            meta["matched"] = match["id"]
        if "source_id" in r["initial"]:
            original = rows[r["initial"]["source_id"]]
            assert r["metrics"] == original["metrics"] and r["outcome"] == original["outcome"]
            meta["matched"] = original["id"]
        flags = ", ".join(r["events"]) or "all registered gates cleared"
        caption = card(title, detail, f"{r['outcome'].upper()}    /    {flags}")
        for _ in range(3*FPS):
            writer.send(caption)
        total += 3*FPS
        start = total/FPS
        reader = ff.read_frames(str(ROOT/meta["file"]))
        video = next(reader)
        assert video["size"] == SIZE and video["fps"] == FPS
        for frame in reader:
            writer.send(frame)
            total += 1
        assert total - start*FPS == meta["frames"]
        meta.update(outcome=r["outcome"], reel_in=start, reel_out=total/FPS, title=title)
        manifest.append(meta)
        lines.append(f"| {start:.2f}–{total/FPS:.2f} | {r['id']} | 0–{meta['seconds']:.2f} | {r['outcome']} | {detail} |")
    writer.close()
    check = ff.read_frames(str(tmp))
    next(check)
    assert sum(1 for _ in check) == total
    tmp.replace(out)
    path = ROOT/"evidence/clips.json"
    atomic(path, json.dumps(dict(clips=manifest, reel=dict(file=".local/reel.mp4", fps=FPS,
           frames=total, seconds=total/FPS, sha256=hash_file(out))),indent=2)+"\n")
    lines.extend(["","See [local paths and digests](../evidence/clips.json). Regenerate individual clips",
                  "with `python -m robot.run replay ID --capture` from the project root. Replays carry",
                  "a different overlay and checksum. Original and replay footage stay local.",""])
    atomic(ROOT/"video/edit.md", "\n".join(lines))
    print(len(manifest), "verified clips,", total/FPS, "s,", out.stat().st_size, "bytes")


if __name__ == "__main__":
    with Budget().reserve(100_000_000, "optional"):
        build()
