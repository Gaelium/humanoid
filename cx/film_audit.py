"""Decode saved pile films on one CPU and cross-check the uninterrupted trace."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import re

from .reference import ROOT

BASE = ROOT/".local/cxcloth"


def digest(path):
    h = sha256()
    with path.open("rb") as f:
        for b in iter(lambda:f.read(1<<18), b""):
            h.update(b)
    return h.hexdigest()


def check_trace(lines, frames, fps):
    if fps != 25 or frames < 2 or len(lines) != frames:
        raise ValueError("Incorrect frame count or rate")
    for i, row in enumerate(lines):
        if not abs(float(row["t"]) - i/fps) < 1.e-6:
            raise ValueError("Discontinuous trace")


def registration(name):
    if re.fullmatch(r"(nodes|stagger|aim|deep|both)[28]-(grip|full)-[0-9a-f]{32}",name):
        return "cxcloth09"
    if re.fullmatch(r"(short|long)[01]-full-[0-9a-f]{32}",name):
        return "cxcloth15"
    raise ValueError("Unregistered film")


def inspect(path):
    import imageio_ffmpeg as ff
    batch = registration(path.name)
    if path.resolve() != path or path.parent != BASE/"views":
        raise ValueError("Unexpected location")
    cell, stage, _ = path.name.split("-")
    verified = json.loads((path/"verified.json").read_bytes())
    meta = json.loads((path/"pile.json").read_bytes())
    capture = verified["checked"]
    report = BASE/batch/cell/(stage+".json")
    if report.resolve()!=report:
        raise ValueError("Redirected result")
    experiment = json.loads(report.read_bytes())
    additional = {}
    if batch=="cxcloth15":
        from cxcloth.transfer_table import panel
        scored = panel("full")["rows"][cell]
        proof = ROOT/"cxcloth/results"/f"cxcloth15_{cell}_full_audit.json"
        check = json.loads(proof.read_bytes())
        if (capture["report_sha256"]!=scored["full"]["sha256"] or capture["frames"]!=449
                or not capture.get("matching_scores")
                or any(check.get(k)!=v for k,v in capture.items())):
            raise ValueError("Different garment evidence")
        additional = dict(batch=batch,pattern=experiment["cell"]["pattern"],outcome=scored["outcome"])
    if (capture["cell"] != cell or capture["stage"] != stage
            or digest(report) != capture["report_sha256"]
            or capture["chain_sha256"] != experiment["progress"]["chain_sha256"]
            or capture["reactions_sha256"] != experiment["progress"]["reactions_sha256"]
            or meta["frames"] != capture["frames"] or meta["fps"] != capture["fps"]
            or meta["seconds"] != capture["display_s"] or meta["slow"] != 1
            or not meta["replay"] or "NVIDIA" not in meta["renderer"]):
        raise ValueError("Unmatched simulation evidence")
    for ext, field, key in (("mp4","video_sha256","sha256"), ("csv","trace_sha256","trace_sha256")):
        if not digest(path/("pile."+ext)) == verified[field] == meta[key]:
            raise ValueError("Changed film or trace")
    with (path/"pile.csv").open(newline="") as f:
        check_trace(list(csv.DictReader(f)), meta["frames"], meta["fps"])
    count = 0
    with_video = ff.read_frames(str(path/"pile.mp4"), input_params=["-threads","1"],
                                output_params=["-threads","1"])
    details = next(with_video)
    if (details["size"] != (1280,720) or details["fps"] != 25
            or abs(details["duration"] - meta["seconds"]) > .02):
        raise ValueError("Unexpected stream")
    for frame in with_video:
        if len(frame) != 1280*720*3:
            raise ValueError("Incomplete frame")
        count += 1
    if count != meta["frames"]:
        raise ValueError("Truncated film")
    return dict(**capture, **additional, decoded=count, size=list(details["size"]), renderer=meta["renderer"],
                sha256=meta["sha256"], trace_sha256=meta["trace_sha256"], variant=verified["variant"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("films", nargs="+", type=Path)
    print(json.dumps([inspect(BASE/"views"/folder) for folder in parser.parse_args().films],
                     indent=2, sort_keys=True, allow_nan=False))
