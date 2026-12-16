"""Linked grid and forced-input plate checks. CPU reference only."""
import argparse
import csv
import json
from pathlib import Path
import tempfile

import mujoco as mj
import numpy as np

from cx import frozen
from . import plate, study
from .step_clock import GRIDS_NS, Grid
from .step_metrics import MODES, METHODS, decide, observations
from .step_prefix import Prefix, checksum, forced

BATCH = "cxstep01"
OUT = study.SCRATCH/BATCH
SOURCES = ("steps.py", "step_prefix.py", "step_metrics.py", "step_clock.py", "step_protocol.md",
           "cxplate01.csv")


def jobs():
    return {f"R/{mode}": (mode,) for mode in MODES}


def identity(source):
    dep = plate.metadata(source)
    files = [study.ROOT/p for p in dep["files"]]+[study.ROOT/"cxsense"/p for p in SOURCES]
    return study.identity(BATCH, dict(profile=list(MODES), step_ns=list(GRIDS_NS),
                                     source=dep["spec"], pilot_log=study.digest(
                                         (plate.OUT/"rows.jsonl").read_bytes())), files)


def controls():
    with (study.ROOT/"cxsense"/"cxplate01.csv").open() as stream:
        records = {r["profile"]: r for r in csv.DictReader(stream) if r["method"] == "R"}
    pilot = {r["profile"]: r for r in map(json.loads, (plate.OUT/"rows.jsonl").read_bytes().splitlines())
             if r["method"] == "R"}
    for mode in MODES:
        r, old = records[mode], pilot[mode]
        if (old["id"] != "R/"+mode or old["readings"]["trace"]["sha256"] != r["trace_sha256"]
                or any(r[k] != old[k] for k in ("path_sha256", "assets_sha256"))
                or float(r["delay_ms"]) != 20.):
            raise ValueError("Unmatched plate pilot")
    return pilot


def artifact(directory, record):
    path = directory/record["file"]
    if (path.name != record["file"] or path.suffix != ".npz" or path.is_symlink()
            or path.stat().st_size != record["size_bytes"] or study.digest(path.read_bytes()) != record["sha256"]):
        raise ValueError("Changed artifact")
    return path


def pilot_match(old, forces, commands):
    grid = Grid(GRIDS_NS[0])
    ref = artifact(plate.OUT/"signals", old["readings"]["trace"])
    with np.load(ref, allow_pickle=False) as f:
        x = f["values"][:grid.end]
    if not (np.array_equal(x[:, :5], forces) and np.array_equal(x[::grid.stride, 5:9], commands)):
        raise ValueError("Native solver samples differ from cxplate01")


def write(name, **data):
    directory = OUT/"signals"
    directory.mkdir(exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=directory, prefix=name+"-", suffix=".npz", delete=False) as f:
        np.savez_compressed(f, **data)
    p = Path(f.name)
    return dict(file=p.name, size_bytes=p.stat().st_size, sha256=study.digest(p.read_bytes()))


def check(rows):
    if [r["profile"] for r in rows] != list(MODES):
        raise ValueError("Incomplete assignments")
    old = controls()
    results = []
    for record in rows:
        profile = record["profile"]
        inputs = record["input"]
        with np.load(artifact(OUT/"signals", inputs), allow_pickle=False) as f:
            if (f["inputs"].shape[0] != 6800 or checksum(f["inputs"]) != record["input_sha256"]
                    or checksum(f["start"]) != record["grip_sha256"]):
                raise ValueError("Input tape mismatch")
        if record["id"] != "R/"+profile:
            raise ValueError("Order changed")
        for row in record["results"]:
            grid = Grid(row["ns"])
            if row["profile"] != profile:
                raise ValueError("Unexpected rate")
            closed = row["method"] == "feedback"
            with np.load(artifact(OUT/"signals", row["signals"]), allow_pickle=False) as f:
                loads = f["loads"]
                if closed:
                    if grid.factor == 1:
                        pilot_match(old[profile], loads, f["command"])
                    expected = observations(loads, record["mass"], grid, 0)
                    if (any(v != row["prefix"][k] for k, v in expected.items())
                            or checksum(f["command"]) != row["command_sha256"]
                            or checksum(f["loss"]) != row["loss_sha256"]):
                        raise ValueError("Changed commands, packets or support")
                    with np.load(artifact(OUT/"tapes", row["tape"]), allow_pickle=False) as tape:
                        if not np.allclose(tape["t"], np.arange(304)*.05, rtol=0., atol=1.e-9):
                            raise ValueError("Tape timing mismatch")
                    loads = loads[grid.grip:]
                if (row["grip"] != observations(loads, record["mass"], grid)
                        or row["loads_sha256"] != checksum(loads)):
                    raise ValueError("Changed grip")
            results.append(row)
        by = {(r["method"], r["ns"]): r for r in record["results"]}
        if (set(by) != {(m, n) for m in METHODS for n in GRIDS_NS}
                or len({by["feedback", n]["command_sha256"] for n in GRIDS_NS}) != 1
                or any(by["feedback", GRIDS_NS[0]][key] != by["forced", GRIDS_NS[0]][key]
                       for key in ("final_sha256", "loads_sha256", "grip"))):
            raise ValueError("Mismatched trajectory or input replay")
    if len({r["loss_sha256"] for r in results if r["method"] == "feedback"}) != 1:
        raise ValueError("Unmatched packet streams")
    return results, decide(results)


class Run:
    def __init__(self):
        self.runner = plate.Run()
        self.pilot = controls()

    def __call__(self, mode, check_only=False):
        runner, old = self.runner, self.pilot[mode]
        if not runner.plans:
            runner.prepare()
        if not all(value == old[k] for k, value in runner.inputs.items()):
            raise ValueError("Pilot exposure changed")
        rows = []
        grids = [Grid(ns) for ns in GRIDS_NS]
        if check_only:
            grids = grids[:1]
        for grid in grids:
            record = Prefix(grid, mode, runner.plans["R"][0]["dims"][0])
            rec = record.run(runner, old)
            if grid.factor == 1:
                pilot_match(old, record.forces, record.command)
                native = record
            rec["loads_sha256"] = checksum(record.forces[grid.grip:])
            if not check_only:
                label = f"R-{mode}-{grid.ns}"
                rec["signals"] = write(label, loads=record.forces, command=record.command, loss=record.loss)
                rec["tape"] = record.tape.save(record.task.m, OUT/"tapes", label)
            rows.append(rec)
        for grid in grids:
            rec, data = forced(native, grid)
            rec["loads_sha256"] = checksum(data)
            if not check_only:
                rec["signals"] = write(f"forced-{mode}-{grid.ns}", loads=data)
            rows.append(rec)
        if check_only:
            return dict(mode=mode, pilot_exact=True, replay_exact=rows[-1]["reference_exact"],
                        peak_N=rows[0]["grip"]["peak_N"])
        inputs = write("ctrl-"+mode, inputs=native.inputs, start=native.start)
        return dict(profile=mode, input=inputs, mass=native.mass, input_sha256=checksum(native.inputs),
                    grip_sha256=checksum(native.start), results=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("check", "run", "resume", "report"))
    action = parser.parse_args().command
    if mj.__version__ != "3.3.7":
        raise ValueError("Use the native CPU environment")
    if action == "report":
        meta = json.loads((OUT/"manifest.json").read_text())
        data = (OUT/"rows.jsonl").read_bytes()
        if meta["identity"] != identity(frozen.digest(frozen.sources())):
            raise ValueError("Changed source")
        rows = list(map(json.loads, data.splitlines()))
        _, decision = check(rows)
        print(json.dumps(dict(batch=BATCH, commit=meta["commit"], start=meta["start"],
                              files_sha256=meta["identity"]["files_sha256"], rows_sha256=study.digest(data),
                              rows=rows, decision=decision), indent=2, sort_keys=True, allow_nan=False))
        return
    source = frozen.activate()
    run = Run()
    if action == "check":
        print(study.compact(run("native", check_only=True)))
    else:
        study.checked_log(identity(source), action == "resume", jobs(), run)


if __name__ == "__main__":
    main()
