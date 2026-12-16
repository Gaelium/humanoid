"""cxcloth08. Deterministic restartable CPU study of closing over a moving cuff."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import tempfile
import time
from uuid import uuid4

import numpy as np

from .access import CHECKPOINT, CASES, HERE, digest
from .reaction import journal, public_row
from .strip_model import DT, Strip, backend, sparse, restore
from .strip_scores import summarize, decision
from .transport import frame

BATCH = "cxcloth08"
BLOCK = 200
# Two paired pilot cases, then all other comparison cells.
PILOT = ((0, "nodes", 60), (0, "stagger12", 60))
CELLS = ((0, "nodes", 30), (0, "stagger12", 30), (0, "stagger48", 60),
         (0, "stagger48", 30), (0, "aligned48", 60))
SCHEDULE = PILOT+CELLS+tuple((1, name, sub) for _, name, sub in PILOT+CELLS)


def now():
    return datetime.now(timezone.utc).isoformat()


def canonical(data):
    return json.dumps(data, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def link(path, put):
    """One complete file or none. A stale private partial never counts as evidence."""
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".partial-", delete=False) as f:
        put(f)
        f.flush()
        os.fsync(f.fileno())
    os.link(f.name, path)
    os.unlink(f.name)


def save(path, data):
    value = (json.dumps(data, allow_nan=False, indent=2)+"\n").encode()
    link(path, lambda f: f.write(value))


def signature(previous, arrays):
    h = hashlib.sha256(previous.encode())
    for key in sorted(arrays):
        a = np.asarray(arrays[key])
        if a.dtype.kind not in "uif" or not np.isfinite(a).all():
            raise ValueError("Expected finite numeric checkpoint data")
        h.update(canonical([key, a.dtype.str, a.shape]))
        h.update(a.tobytes())
    return h.hexdigest()


def checkpoint(path, previous, model, block, elapsed):
    data = sparse(block.state, model.m.sub)
    data.update(obs=block.observations, frames=block.frames, elapsed=np.float64(elapsed))
    sha = signature(previous, data)
    link(path, lambda f: np.savez(f, **data, sha256=sha))
    return sha


def recover(path, previous, model, start, count):
    with np.load(path, allow_pickle=False) as archive:
        data = {k: archive[k] for k in archive.files}
    sha = str(data.pop("sha256"))
    if signature(previous, data) != sha:
        raise ValueError("Altered or unlinked block")
    if (int(data["tick"]) != start+count or data["obs"].shape != (count, 24)
            or data["frames"].shape != ((count+19)//20, model.m.n, 5)):
        raise ValueError("Clock or observation mismatch")
    return sha, restore(model, data), data["obs"], float(data["elapsed"])


def inputs(folder, progress, case):
    from robot import coupled_room, home_layout
    row, shard = public_row(CASES["pilelift"][case])
    c = row["initial"]
    meta, buffers, hashes = journal(progress, row)
    directory = folder/f"cxcloth05_{case}"
    raw = directory/"positions.npz"
    src = (directory/f"cxcloth05_{case}.json").read_bytes()
    review = json.loads(src)
    if (review["id"] != row["id"] or review["checkpoint"] != CHECKPOINT
            or review["status"] != "complete" or not review["replay"]["passed"]
            or review["journal"] != hashes or review["shard_sha256"] != shard
            or review["local_sha256"] != digest(raw.read_bytes())
            or review["replay"]["state_sha256"] != meta["rigid"] or c["dt"] != DT):
        raise ValueError("Require the original journals and exact replays")
    z = dict(room=home_layout.nominal("pile"), grasp="a", compression=c["compression"])
    stack, joined, _, origin, sheets = coupled_room.pile(z, c["focus_mm"])
    sheet = sheets[-1]
    sock = stack.layers[-1]
    if (joined.hash() != row["metrics"]["mesh_sha256"]
            or sheet.hash() != row["metrics"]["sheet_sha256"][-1] or sock["thickness"] != .004):
        raise ValueError("Changed cuff")
    basis = frame(sock["yaw"])
    begin = round(10.2/DT)-meta["activate"]
    end = round(review["replay"]["first_pad_s"]/DT)-meta["activate"]
    if end-begin != 4978 or c["substeps"] != 60:
        raise ValueError("Changed dynamic window")
    with np.load(raw, allow_pickle=False) as f:
        if (not np.array_equal(f["origin"], origin)
                or not np.array_equal(f["ticks"], np.arange(meta["steps"])+meta["activate"])):
            raise ValueError("Pose clock or coordinates changed")
        packet = f["packet"][begin:end]
        centers = f["centers"][begin:end]-origin
        velocity = packet[:, :, 4]+np.cross(packet[:, :, 5], centers-packet[:, :, 0])
        pose = np.stack((centers@basis+[.5*sock["size"][0], 0., 0.],
                         f["axes"][begin:end]@basis, packet[:, :, 3]@basis,
                         velocity@basis, packet[:, :, 5]@basis), axis=2)
    old = buffers["journal"][begin:end, :, 2, 0].copy()
    record = dict(id=row["id"], replay_sha256=digest(src), original_revision=row["revision"],
                  source_sha256=shard, sheet_sha256=sheet.hash(), pose_sha256=digest(pose.tobytes()),
                  load_sha256=digest(old.tobytes()), radius_mm=review["analysis"]["radius_mm"])
    return record, sheet, c, sock["mass"], pose, old


def code_record():
    subprocess.run(["git", "diff", "--quiet", CHECKPOINT, "--", "robot"], check=True)
    sources = ("access.py", "reaction.py", "transport.py", "moving.py", "material_sites.py",
               "strip.cpp", "strip_model.py", "strip_scores.py", "strip_study.py", "protocol08.md")
    return dict(batch=BATCH, checkpoint=CHECKPOINT, numpy=np.__version__,
                python=platform.python_version(), machine=platform.machine(), workers=1, gpu=False,
                source_sha256={name: digest((HERE/name).read_bytes()) for name in sources},
                backend=backend()[1], schedule=SCHEDULE, block_ticks=BLOCK)


def identity(research, record, index, model):
    return digest(canonical([research, record, index, model.digest]))


def solve(folder, research, index, data, limit):
    case, rule, sub = SCHEDULE[index]
    record, sheet, c, mass, poses, old = data
    model = Strip(sheet, c, mass, rule, sub, record["radius_mm"]*.001)
    key = identity(research, record, index, model)
    root = folder/f"case_{index:02d}"
    root.mkdir(exist_ok=True)
    marker = root/"input.json"
    if marker.exists():
        if json.loads(marker.read_bytes())["key"] != key:
            raise ValueError("Different simulation inputs")
    else:
        save(marker, dict(key=key, sources=record, model_sha256=model.digest))
    complete = root/"outcome.json"
    old_result = json.loads(complete.read_bytes()) if complete.exists() else None
    if old_result and old_result["key"] != key:
        raise ValueError("Outcome mismatch")
    last = key
    pieces = []
    elapsed = 0.
    state = model.rest()
    report = dict(key=key, index=index, case=case, radius_mm=record["radius_mm"], rule=rule, substeps=sub,
                  sections=model.m.n, sites=model.m.count)
    for i in range(0, len(poses), BLOCK):
        chunk = root/f"tick_{i:05d}.npz"
        count = min(BLOCK, len(poses)-i)
        if chunk.exists():
            last, state, obs, seconds = recover(chunk, last, model, i, count)
        else:
            if old_result:
                if (old_result["status"] == "failed" and old_result["start_tick"] == i
                        and old_result["chain_sha256"] == last):
                    return old_result, None
                raise ValueError("Incomplete saved trajectory")
            if limit[0] == 0:
                return None
            start = time.monotonic()
            try:
                block = model.advance(state, poses[i:i+count])
            except ArithmeticError as error:
                # A physical or numerical rejection stays a failed case.
                report.update(status="failed", reason=str(error), start_tick=i, chain_sha256=last,
                              compute_s=elapsed+time.monotonic()-start)
                save(complete, report)
                return report, None
            seconds = time.monotonic()-start
            last = checkpoint(chunk, last, model, block, seconds)
            state, obs = block.state, block.observations
            limit[0] -= 1
        pieces.append(obs)
        elapsed += seconds
    values = np.concatenate(pieces)
    report.update(status="complete", compute_s=elapsed, chain_sha256=last,
                  scores=summarize(model, state, values, old))
    if old_result:
        if canonical(report) != canonical(old_result):
            raise ValueError("Recomputed scores disagree with saved case")
    else:
        save(complete, report)
        print(f"case {index} {rule}/{sub} complete, kernel {elapsed:.3f}s", flush=True)
    return report, values


def table(path, results):
    # Retain aggregate observations at 50 Hz and at the final exchange.
    import io
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(("index", "tick", "inboard_N", "outboard_N", "inboard_shear_N",
                     "edge_x_mm", "body_x_mm", "peak_rise_mm", "peak_sink_mm"))
    for case, array in results:
        if array is None:
            continue
        for j in sorted(set(range(0, len(array), 80)) | {len(array)-1}):
            r = array[j]
            values = (r[0], r[7], r[3], *[1000.*r[k] for k in (14, 15, 17, 18)])
            writer.writerow([case["index"], round(10.2/DT)+j, *(format(v, ".10g") for v in values)])
    raw = out.getvalue().encode()
    if path.exists():
        if path.read_bytes() != raw:
            raise ValueError("Previous series differs")
    else:
        link(path, lambda stream: stream.write(raw))
    return digest(raw)


def execute(args):
    folder = args.out
    if (len(os.sched_getaffinity(0)) != 1 or os.environ.get("CUDA_VISIBLE_DEVICES") != ""
            or os.environ.get("MUJOCO_GL") != "disable" or os.environ.get("OPENBLAS_NUM_THREADS") != "1"):
        raise RuntimeError("Require one CPU, no GPU and rendering disabled")
    start = time.monotonic()
    phase = args.phase
    if phase == "primary" and not (folder/f"{BATCH}_pilot.json").is_file():
        raise ValueError("Finish the registered pilot first")
    if phase == "pilot" and not args.resume and folder.exists():
        raise FileExistsError(folder)
    if args.resume and not folder.exists():
        raise ValueError("No original folder")
    folder.mkdir(parents=True, exist_ok=True)
    output = folder/f"{BATCH}_{phase}.json"
    if output.exists():
        raise FileExistsError(output)
    note = folder/f"started_{phase}.json"
    if note.exists() and not args.resume:
        raise ValueError("Use --resume only after the original attempt")
    current = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    attempt = dict(utc=now(), phase=phase, revision=current, resume=args.resume)
    save(folder/f"attempt_{uuid4().hex}.json", attempt)
    research = code_record()
    manifest = folder/"registration.json"
    if manifest.exists():
        if canonical(json.loads(manifest.read_bytes())) != canonical(research):
            raise ValueError("Source or environment changed")
    else:
        save(manifest, research)
    if not note.exists():
        save(note, attempt)
    inputs_by_case = {}
    results = []
    budget = [args.max_blocks if args.max_blocks is not None else -1]
    schedule = PILOT if phase == "pilot" else SCHEDULE
    for index, (case, _, _) in enumerate(schedule):
        if case not in inputs_by_case:
            inputs_by_case[case] = inputs(args.replays, args.progress, case)
        result = solve(folder, research, index, inputs_by_case[case], budget)
        if result is None:
            print("Block budget reached. Resume the same phase with --resume", flush=True)
            return
        results.append(result)
    summary = dict(**research, **attempt, started=json.loads(note.read_bytes()),
                   inputs=[d[0] for d in inputs_by_case.values()], outcomes=[r for r, _ in results])
    if phase == "primary":
        decisions = [decision({(r["rule"], r["substeps"]): (r, a)
                               for r, a in results if r["case"] == case}) for case in (0, 1)]
        summary.update(decisions=decisions, advance=all(d["advance"] for d in decisions),
                       series_sha256=table(folder/f"{BATCH}_series.csv", results))
    summary.update(finished=now(), last_invocation_s=time.monotonic()-start,
                   peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    save(output, summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", required=True, choices=("pilot", "primary"))
    parser.add_argument("--progress", type=Path, required=True)
    parser.add_argument("--replays", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--max-blocks", type=int, help="Pause after N newly integrated blocks")
    args = parser.parse_args()
    if args.max_blocks is not None and args.max_blocks < 1:
        parser.error("Need at least one new block")
    execute(args)


if __name__ == "__main__":
    main()
