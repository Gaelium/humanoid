"""Camera-guided evaluation of the Fable planner on the frozen G8 requests (development data).

The inherited camera benchmark (``robot/home_percept.py``, "G8") builds the true room, takes
ONE depth frame from a rigid camera on the stowed robot, estimates a room description, plans
in the estimated room and executes in the true room. This module does the same with the Fable
planner in place of the Codex controller:

* **M**, **E**  plan from the true room description, exactly as ``fable.g7.attempt`` does.
* **A**         frame captured as ``robot.home_percept.solve`` does (same mount, synthetic
                sensor, seed and stow pose), estimated by the inherited ``robot.depth_pose``;
                the planner receives ONLY that estimate (see ``brief`` and ``PROVENANCE``);
                the program runs in the true room and is scored by the unchanged scorer.
* **S**         as A, with the near side planes of ``robot.side_view`` added to the estimate
                (the ``sidescan`` request set of the checkpoint).

The camera mount is physical geometry: it is part of the planning copy and of the dynamic
model in every mode. Scoring-side quantities (estimate error, clearance of the planned motion
in the true room) are computed after the plan is fixed and never reach the planner.

Rows go to ``.local/fable/runs/<batch>/runs.jsonl``; ``--export`` writes the compact tracked
record ``fable/evidence/<batch>.csv`` and ``.json`` paired with the frozen Codex rows
(``evidence/sight.csv`` for M, E, A and ``evidence/sides.csv`` for S).
"""
import argparse
import csv
import json
import multiprocessing as mp
import os
import subprocess
import sys
import time
import traceback
from collections import Counter, defaultdict

import numpy as np

from robot import depth_pose as pose, home_view as view
from robot.home import state_hash
from robot.ledger import canonical, digest

from . import g7
from .compare import credited, wilson

ROOT = g7.ROOT
RUNS = ROOT / ".local" / "fable" / "runs"
EVIDENCE = ROOT / "fable" / "evidence"
BOOT = ("import sys, runpy; sys.path.insert(0, sys.argv.pop(1)); "
        "runpy.run_module('fable.sight', run_name='__main__', alter_sys=True)")
SETS = {"M": "sightmove", "E": "sightmove", "A": "sightmove", "S": "sidescan"}
MODES = ("M", "E", "A", "S")
FAMILIAR = ("nominal", "same", "item")
OWN = ("block", "index")

# What the planner may be told about a request in the camera modes. Everything else it uses
# comes from the estimate. ``seed`` is replaced by 0 while planning (the request seed also
# seeds the room generator) and restored for the execution channel, as the checkpoint does.
BRIEF = ("task", "camera_mount", "design", "load_audit", "dt", "variant")

# Where every field of the estimated room description comes from (``robot.depth_pose.estimate``
# starts from ``robot.home_layout.nominal(task)``, a category prior, and overwrites what it
# measures; ``robot.side_view.include`` adds the last two).
PROVENANCE = dict(
    measured=("x", "y", "z", "yaw", "drive", "front", "wall", "dims[0:3]", "neighbors", "clutter",
              "lip (sink, rack)", "headroom (shelf)", "observed_sides", "skirt (with sides)"),
    category=("item", "dims[3] (mass)", "mu = 0.50", "aisle", "lip (other tasks)", "headroom (other tasks)",
              "pull", "tire", "floor_mu", "shape = standard", "material", "layout", "room_id", "item_id",
              "skirt = 0 (without sides)"))


def requests(tasks=None, cells=None):
    """The 75 frozen requests. ``sightmove`` and ``sidescan`` list the same cases; the side
    variant differs only by ``sense_sides`` in the common settings."""
    files = {name: json.loads((ROOT / "scenes" / f"{name}.json").read_text()) for name in ("sightmove", "sidescan")}
    if files["sightmove"]["cases"] != files["sidescan"]["cases"]:
        raise ValueError("The two frozen request sets no longer list the same cases")
    out = []
    for index, case in enumerate(files["sightmove"]["cases"]):
        if tasks and case["task"] not in tasks:
            continue
        if cells and case["cell"] not in cells:
            continue
        out.append(dict(case, index=index, block="sightmove",
                        common={name: z["common"] for name, z in files.items()}))
    return out


def inherited(case, mode):
    """The request dictionary the checkpoint runner would hand to ``robot.home_percept.solve``."""
    c = {k: v for k, v in case.items() if k not in (*OWN, "common")}
    c.update(case["common"][SETS[mode]])
    c["mode"] = "A" if mode == "S" else mode
    return c


def known_room(world):
    """True room description for the planner in M and E.

    The inherited nominal room has no clutter and omits the (empty) neighbour list that every
    generated room carries; the Fable skills read that list. Adding the empty list changes
    neither the compiled model nor the scorer (``home_room`` reads it only for ``clutter`` > 0)."""
    return world if "neighbors" in world else dict(world, neighbors=[])


def brief(c):
    """Planner-side description of a request in the camera modes: task category, camera
    calibration (through the mount name) and machine options. No room, no generator seed."""
    out = {k: c[k] for k in BRIEF if k in c}
    out.update(mode="M", seed=0)
    return out


def observe(c, world):
    """One depth frame from the stowed robot in the true room, as ``home_percept.solve`` takes it.

    Returns the frame and the digests that identify it. Only ``camera`` and ``image`` may go on
    to the estimator."""
    _, model, data, xml = view.initial(c, world)
    camera, _, image = view.camera_frame(c, model, data)
    return dict(camera=camera, image=image, assets_sha256=digest(xml.encode()), initial_sha256=state_hash(data),
                image_sha256=digest(image.astype("<u2").tobytes()))


def estimate(task, camera, image, sides=False):
    """Room description from task category, calibration and one frame (inherited estimator).

    Raises ``robot.depth_pose.Unseen`` when the frame does not support an estimate."""
    d, report = pose.estimate(task, camera, image)
    if sides:
        from robot.side_view import include
        d = include(camera, image, d)
    return d, report


def score(world, d, sides=False):
    """Scoring only: inherited estimate errors against the true room."""
    from robot.home_percept import pose_score
    out = dict(error=pose_score(world, d))
    out["neighbors"] = dict(found=len(d.get("neighbors", ())), actual=len(world.get("neighbors", ())))
    if sides:
        from robot.side_view import score as walls
        out["walls"] = walls(world, d)
    return out


def true_clearance(prog, world, step=.02):
    """Scoring only: smallest distance between the robot and the fixed true room over the
    planned motion (kinematic replay of the reference on a planning copy of the TRUE room).

    Fingers that work just above a support and the grasp itself are expected to come close;
    the value before the first ``Enter`` segment is the transit clearance. Never used by the
    planner."""
    from .world import World
    w = World(dict(prog.c, room=world), margin=.03)
    enter = next((s.t0 for s in prog.segments if s.name in ("Enter", "Grip")), prog.duration)
    best = dict(all=(w.margin, None, None, None), transit=(w.margin, None, None, None))
    for t in np.arange(0., prog.duration + 1e-9, step):
        name, q, base, _, _ = prog.at(round(float(t), 7))
        w.set(q[0], q[1], (base, 0., 0.), (prog.gap, prog.gap))
        for g1, g2, dist in w.contacts():
            r1, r2 = w.robot[g1], w.robot[g2]
            if r1 == r2:
                continue
            g, o = (g1, g2) if r1 else (g2, g1)
            if not w.static[o] or w.ground[g]:
                continue
            for key in (("all", "transit") if t < enter else ("all",)):
                if dist < best[key][0]:
                    best[key] = (float(dist), w.names[g], w.names[o], round(float(t), 2))
    return {k: dict(mm=1000. * v[0], robot=v[1], room=v[2], t=v[3]) for k, v in best.items()}


def plan(case_for_planner, room, options):
    """The one call through which a room description reaches the Fable planner."""
    t0 = time.perf_counter()
    skill = g7.skill_for(case_for_planner, room, options)
    prog = skill.plan() if skill is not None else None
    summary = skill.summary() if skill is not None else {}
    info = dict(plan_s=round(time.perf_counter() - t0, 3), checks=getattr(getattr(skill, "p", None), "calls", 0),
                candidates=summary.get("tried", 0), search=summary)
    return skill, prog, info


def execute_row(prog, mode, seed, world=None):
    """Run a planned program in the unchanged dynamics and scorer; fields as ``fable.g7.attempt``."""
    from . import execute
    c = dict(prog.c, mode=mode, seed=seed)
    prog.c = c
    row = {}
    t1 = time.perf_counter()
    execute.run(c, prog, row, world=world)
    m = row.get("metrics", {})
    rec = dict(executed=1, passed=int(row["outcome"] == "pass"), screen_mm=1000. * prog.screen,
               events=row["events"], event_s=row.get("event_s"), cause=row.get("cause"),
               sim_s=round(time.perf_counter() - t1, 2), notes=prog.notes, duration=prog.duration,
               path_sha256=digest(canonical(g7.plain(prog.recipe())).encode()),
               assets_sha256=row.get("assets_sha256"), metrics={k: m[k] for k in g7.KEEP if k in m})
    audit = m.get("support_audit")
    if audit:
        rec["peak_N"] = audit["peak_N"]
        rec["metrics"]["support_audit"] = audit
    return rec


def planned_only(prog):
    """Planning-coverage screen (option ``plan_only``): the program is recorded, not executed."""
    return dict(executed=0, passed=0, planned=1, screen_mm=1000. * prog.screen, events=["planned"],
                notes=prog.notes, duration=prog.duration,
                path_sha256=digest(canonical(g7.plain(prog.recipe())).encode()))


def stage(rec):
    ok, name = credited(rec)
    if not rec.get("executed") and rec.get("events") and str(rec["events"][0]).startswith("range_"):
        name = "observation"
    rec.update(credited=int(ok), stage=name)
    return rec


def attempt(job):
    """All requested modes of one frozen request. Returns one record per mode."""
    case, modes, options, batch = job
    options = dict(options)
    sight = dict(options.pop("sight", None) or {})
    if options.get("variant"):
        case = dict(case, variant=options.pop("variant"))
    plan_only = options.pop("plan_only", False)
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    base = dict(batch=batch, task=case["task"], cell=case["cell"], seed=case["seed"], index=case["index"],
                source=os.environ.get("FABLE_SOURCE", "")[:12])

    def tag(mode):
        return dict(base, mode=mode, block=SETS[mode], run=f"{batch}-{SETS[mode]}-{case['index']:04d}-{mode}")

    out = []
    known = [m for m in modes if m in ("M", "E")]
    try:
        world = view.environment(inherited(case, "M"))
        base["room"] = digest(canonical(world).encode())
    except Exception:
        return [g7.plain(dict(tag(m), executed=0, passed=0, credited=0, stage="path", events=["error"],
                              error=traceback.format_exc()[-1500:])) for m in modes]
    if known:
        try:
            c = inherited(case, "M")
            # Same call as fable.g7.attempt: request settings, true room, mode "M" while planning.
            _, prog, info = plan(c, known_room(world), options)
            for mode in known:
                rec = dict(tag(mode), **info)
                if prog is None:
                    rec.update(executed=0, passed=0, screen_mm=None, events=["refused"])
                elif plan_only:
                    rec.update(planned_only(prog))
                else:
                    rec.update(execute_row(prog, mode, case["seed"]))
                out.append(g7.plain(stage(rec)))
        except Exception:
            for mode in known:
                out.append(g7.plain(dict(tag(mode), executed=0, passed=0, credited=0, stage="path",
                                         events=["error"], error=traceback.format_exc()[-1500:])))
    seen = [m for m in modes if m in ("A", "S")]
    previous = None
    for mode in seen:
        rec = tag(mode)
        try:
            c = inherited(case, mode)
            frame = observe(c, world)
            rec.update(image_sha256=frame["image_sha256"], frame_assets_sha256=frame["assets_sha256"],
                       initial_sha256=frame["initial_sha256"])
            try:
                d, report = estimate(c["task"], frame["camera"], frame["image"], sides=bool(c.get("sense_sides")))
            except pose.Unseen as unseen:
                rec.update(executed=0, passed=0, screen_mm=None, events=["range_" + str(unseen)])
                out.append(g7.plain(stage(rec)))
                continue
            rec.update(estimate=d, observation=report)
            if previous is not None and canonical(g7.plain(d)) == previous[0] and not sight.get("rerun"):
                # The side planes changed nothing in the estimate: same inputs, same deterministic
                # program and simulation. Copy the outcome and say so.
                keep = {k: v for k, v in previous[1].items() if k not in rec}
                rec.update(keep, reused_from=previous[1]["run"])
                rec.update(score(world, d, sides=True))
                out.append(g7.plain(stage(rec)))
                continue
            if sight:
                from . import perception
                skill, prog, info = perception.plan(brief(c), d, options, frame["camera"], frame["image"], sight)
            else:
                # The planner exactly as it is: the estimate is the room description.
                skill, prog, info = plan(brief(c), d, options)
            rec.update(info)
            # Scoring begins only once the path is selected.
            rec.update(score(world, d, sides=bool(c.get("sense_sides"))))
            if prog is None:
                rec.update(executed=0, passed=0, screen_mm=None, events=["refused"])
            else:
                try:
                    rec["true_room"] = true_clearance(prog, world)
                except Exception:
                    rec["true_room"] = dict(error=traceback.format_exc()[-400:])
                rec.update(planned_only(prog) if plan_only else execute_row(prog, "A", case["seed"], world=world))
            rec = stage(rec)
            previous = (canonical(g7.plain(d)), rec)
            out.append(g7.plain(rec))
        except Exception:
            out.append(g7.plain(dict(rec, executed=0, passed=0, credited=0, stage="path", events=["error"],
                                     error=traceback.format_exc()[-1500:])))
    return out


# --- frozen Codex rows and the tracked export ----------------------------------------------
def baseline():
    """Frozen Codex outcome of every (task, cell, mode): registered credit of the G8 reports."""
    rows = {}
    with open(ROOT / "evidence" / "sight.csv") as stream:
        for r in csv.DictReader(stream):
            rows[(r["task"], r["cell"], r["mode"])] = dict(run=r["run"], room=r["room"], executed=int(r["executed"]),
                                                           passed=int(r["passed"]), credited=int(r["accepted"]),
                                                           events=r["flags"])
    with open(ROOT / "evidence" / "sides.csv") as stream:
        for r in csv.DictReader(stream):
            rows[(r["task"], r["cell"], "S")] = dict(run=r["after_run"], room=r["room"],
                                                     executed=int(r["after_executed"]), passed=None,
                                                     credited=int(r["after_accepted"]), events=r["after_flags"],
                                                     image=r["image"])
    return rows


def load(batch):
    path = RUNS / batch / "runs.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    keys = Counter((r["task"], r["cell"], r["mode"]) for r in rows)
    if any(n > 1 for n in keys.values()):
        raise ValueError("A request and mode appears twice in " + batch)
    return rows


def tally(rows):
    """Counts per mode and room group, paired with the frozen Codex rows of the same requests."""
    base = baseline()
    table = defaultdict(Counter)
    for r in rows:
        b = base[(r["task"], r["cell"], r["mode"])]
        if r.get("room") and b["room"] != r["room"]:
            raise ValueError(f"Room digest differs for {r['task']} {r['cell']}")
        if r["mode"] == "S" and r.get("image_sha256") and b["image"] != r["image_sha256"]:
            raise ValueError(f"Depth frame differs for {r['task']} {r['cell']}")
        new, old = bool(r.get("credited")), bool(b["credited"])
        group = "familiar" if r["cell"] in FAMILIAR else "changed"
        for key in ((r["mode"], group), (r["mode"], "all")):
            t = table[key]
            t["n"] += 1
            t["new"] += new
            t["old"] += old
            t["gain"] += new and not old
            t["loss"] += old and not new
            t["executed"] += bool(r.get("executed"))
    out = {}
    for (mode, group), t in sorted(table.items()):
        out[f"{mode}/{group}"] = dict(t, wilson95=[round(x, 4) for x in wilson(t["new"], t["n"])],
                                      old_wilson95=[round(x, 4) for x in wilson(t["old"], t["n"])])
    return out


def pairs(rows, first="E", second="A"):
    """Within-batch pairing of two modes on the same requests: [both, first only, second only, neither]."""
    index = {(r["task"], r["cell"], r["mode"]): bool(r.get("credited")) for r in rows}
    cells = Counter()
    for (task, cell, mode), ok in index.items():
        if mode == first and (task, cell, second) in index:
            cells[(ok, index[(task, cell, second)])] += 1
    return [cells[k] for k in ((True, True), (True, False), (False, True), (False, False))]


FIELDS = ("run", "task", "cell", "mode", "seed", "room", "source", "image", "pose_meets", "xy_mm", "executed",
          "screen_mm", "passed", "credited", "stage", "peak_N", "events", "old_run", "old_executed", "old_credited")


def export(batch):
    """Write ``fable/evidence/<batch>.csv`` (one row per attempt, paired) and the manifest."""
    base = baseline()
    out = EVIDENCE
    out.mkdir(exist_ok=True)
    rows = sorted(load(batch), key=lambda r: (MODES.index(r["mode"]), r["index"]))
    with open(out / f"{batch}.csv", "w", newline="") as stream:
        w = csv.DictWriter(stream, FIELDS, lineterminator="\n")
        w.writeheader()
        for r in rows:
            b = base[(r["task"], r["cell"], r["mode"])]
            peak, error = r.get("peak_N"), r.get("error") or {}
            w.writerow(dict(run=r["run"], task=r["task"], cell=r["cell"], mode=r["mode"], seed=r["seed"],
                            room=r.get("room", ""), source=r.get("source", ""), image=r.get("image_sha256", ""),
                            pose_meets="" if "meets" not in error else int(error["meets"]),
                            xy_mm="" if "xy_mm" not in error else f"{error['xy_mm']:.2f}",
                            executed=int(bool(r.get("executed"))),
                            screen_mm="" if r.get("screen_mm") is None else f"{r['screen_mm']:.3f}",
                            passed=int(bool(r.get("passed"))), credited=int(bool(r.get("credited"))),
                            stage=r.get("stage", ""), peak_N="" if peak is None else f"{peak:.3f}",
                            events=" ".join(r.get("events") or ()), old_run=b["run"], old_executed=b["executed"],
                            old_credited=b["credited"]))
    config = json.loads((RUNS / batch / "config.json").read_text())
    manifest = dict(name=batch, revision=config.get("revision"), source_sha256=config.get("source_sha256"),
                    dirty=config.get("dirty"), args=config.get("args"), attempts=len(rows), summary=tally(rows),
                    paired_modes={f"{a}>{b}": pairs(rows, a, b) for a, b in (("M", "E"), ("E", "A"), ("A", "S"))},
                    paired_modes_order=["both", "first only", "second only", "neither"],
                    modes=dict(M="true room, ideal control", E="true room, delayed lossy control",
                               A="one depth frame, estimate only", S="A plus near side planes (sidescan)"),
                    baseline=["evidence/sight.csv (M, E, A: accepted)", "evidence/sides.csv (S: after_accepted)"],
                    credit="executed, planner screen >= 0, all scorer gates, support load <= 10 N for plate, bowl, spoon",
                    note="Development data: the 75 G8 requests were inspected while this code was written. "
                         "Simulation only; no physical result.")
    (out / f"{batch}.json").write_text(json.dumps(manifest, indent=1, sort_keys=True) + "\n")
    return manifest


def report(batch):
    rows = load(batch)
    lines = []
    for key, t in tally(rows).items():
        lo, hi = t["wilson95"]
        lines.append(f"{key:11s} fable {t['new']:2d}/{t['n']:2d} [{100 * lo:.0f}, {100 * hi:.0f}]  "
                     f"codex {t['old']:2d}/{t['n']:2d}  gains {t['gain']} losses {t['loss']}  executed {t['executed']}")
    for a, b in (("M", "E"), ("E", "A"), ("A", "S")):
        lines.append(f"{a} against {b} (both, {a} only, {b} only, neither): {pairs(rows, a, b)}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", required=True)
    ap.add_argument("--tasks", default="")
    ap.add_argument("--cells", default="")
    ap.add_argument("--modes", default="M,E,A", help="M, E, A and S (A with side planes)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--options", default="{}", help='JSON; key "sight" holds the perception options')
    ap.add_argument("--origin", default="", help="earlier batch whose frozen source this batch executes")
    ap.add_argument("--export", action="store_true", help="write fable/evidence/<batch>.csv and .json, do not run")
    ap.add_argument("--report", action="store_true", help="print the paired counts of a finished batch")
    a = ap.parse_args()
    if a.export or a.report:
        print(report(a.batch))
        if a.export:
            export(a.batch)
        return
    out_dir = RUNS / a.batch
    out_dir.mkdir(parents=True, exist_ok=True)
    if not os.environ.get("FABLE_SOURCE"):
        src, code = g7.freeze(out_dir, a.origin or None)
        env = dict(os.environ, FABLE_ROOT=str(ROOT), FABLE_SOURCE=code)
        sys.exit(subprocess.call([sys.executable, "-c", BOOT, str(src), *sys.argv[1:]], env=env, cwd=ROOT))
    tasks, cells = (set(filter(None, x.split(","))) or None for x in (a.tasks, a.cells))
    reqs = requests(tasks, cells)
    if a.limit:
        reqs = reqs[:a.limit]
    modes = [m for m in MODES if m in a.modes.split(",")]
    if set(a.modes.split(",")) - set(MODES):
        raise ValueError("Modes are M, E, A and S")
    path = out_dir / "runs.jsonl"
    done = set()
    if path.exists():
        for line in path.read_text().splitlines():
            r = json.loads(line)
            done.add((r["index"], r["mode"]))
    options = json.loads(a.options)
    jobs = []
    for case in reqs:
        todo = [m for m in modes if (case["index"], m) not in done]
        if todo:
            jobs.append((case, todo, options, a.batch))
    rev = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain", "--", "fable", "robot"], capture_output=True,
                                text=True, cwd=ROOT).stdout.strip())
    (out_dir / "config.json").write_text(json.dumps(dict(batch=a.batch, revision=rev, dirty=dirty, args=vars(a),
                                                          requests=len(reqs), scenes=["sightmove", "sidescan"],
                                                          source_sha256=os.environ["FABLE_SOURCE"]), indent=1))
    t0 = time.time()
    n = passed = 0
    with mp.get_context("spawn").Pool(min(a.workers, 4), maxtasksperchild=4) as pool, path.open("a") as stream:
        for records in pool.imap_unordered(attempt, jobs):
            for r in records:
                stream.write(json.dumps(r) + "\n")
                n += 1
                passed += r.get("credited", 0)
            stream.flush()
            print(f"{n} records, {passed} credited, {time.time() - t0:.0f} s", flush=True)
    print(f"done {n} records, {passed} credited, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
