"""Check the two original local videos, recordings and committed manifests."""
import hashlib
import json
from pathlib import Path

from . import replay
from .reference import ROOT


def check(source, ref, cases, task, folder, record, decode=True):
    path = folder/"paired.mp4"
    actual = json.loads((folder/"manifest.json").read_text())
    if record != actual or actual["batch"] != replay.ID or actual["task"] != task:
        raise ValueError("Different clip identity")
    if (actual["source_sha256"] != ref["rows_sha256"]
            or actual["script_sha256"] != hashlib.sha256(Path(replay.__file__).read_bytes()).hexdigest()
            or hashlib.sha256(path.read_bytes()).hexdigest() != actual["sha256"]):
        raise ValueError("Unrecognized clip, script or source")
    if actual["cuts"] or actual["interventions"] or actual["speed"] != 1 or not actual["simulation"]:
        raise ValueError("Changed playback or assistance")
    if len(actual["channels"]) != 2:
        raise ValueError("Missing side of paired comparison")
    for entry, row in zip(actual["channels"], cases[task], strict=True):
        z = replay.unpack(source, row)
        if (entry["recording"] != row["tape"]["sha256"] or entry["run"] != row["run"]
                or entry["frames"] != len(z["t"]) or entry["credit"] != row["credited"]
                or entry["final_state"] != row["metrics"]["final_sha256"]
                or entry["frames"]+entry["hold_frames"] != actual["frames"]
                or entry["max_body_difference_mm"] > .5):
            raise ValueError("Unmatched source trajectory")
    if decode:
        import imageio_ffmpeg as ff
        frames = ff.read_frames(str(path), input_params=["-threads", "1"], output_params=["-threads","1"])
        meta = next(frames)
        if (meta["size"] != replay.SHAPE or meta["fps"] != replay.FPS
                or abs(meta["duration"] - actual["seconds"]) > .02):
            raise ValueError("Unexpected video metadata")
        count = 0
        for rgb in frames:
            if len(rgb) != 3*replay.SHAPE[0]*replay.SHAPE[1]:
                raise ValueError("Incomplete frame")
            count += 1
        if actual["frames"] != count or abs(count/meta["fps"]-actual["seconds"]) > .02:
            raise ValueError("Video duration or frame count changed")
    print(task, actual["frames"], actual["sha256"], flush=True)


if __name__ == "__main__":
    src, reference, groups = replay.load_log()
    for title in groups:
        manifest = json.loads((ROOT/"video"/(replay.ID+"-"+title+".json")).read_text())
        check(src, reference, groups, title, ROOT/".local/cxfilms"/(replay.ID+"-"+title), manifest)
