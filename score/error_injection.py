"""How much real-world error do planned household motions survive?

Plans each public G7 request with perfect scene knowledge, then replays the same program in a world
that differs from what the planner believed. Planner, dynamics, monitors and scorer are the
repository's own (tested on fable-development 9824e71); only the true room or the servo calibration
changes. Mode A = mode E sensors, delay and packet loss with a separate true room, so the condition
"base" reproduces mode E exactly.

Run from the root of a fable-development checkout with its .venv active:
    python error_injection.py --out runs.jsonl --workers 8
    python error_injection.py --out flat.jsonl --tasks spoon,plate --conditions sag1,sag2,sag3,high3
Finished runs in --out are skipped, so it can be stopped and restarted.

pos   whole scene offset in the horizontal plane, mm (one random direction per request)
sag   hands lower than believed, mm (negative = higher)
zero  rotary joint zero error, uniform within +-mrad     play  rotary output play, mrad
mu    true object friction / friction the planner believed
"""
import argparse, copy, json, multiprocessing as mp, os, sys, time, traceback
os.environ["OMP_NUM_THREADS"] = "1"
sys.path.insert(0, os.getcwd())
import numpy as np
from fable import execute, g7, servo as fable_servo
from robot import home_domain as domain

CONDITIONS = {
    "base": {}, "pos5": dict(pos=5), "pos10": dict(pos=10), "pos20": dict(pos=20),
    "sag6": dict(sag=6), "sag15": dict(sag=15), "zero5": dict(zero=5), "zero10": dict(zero=10),
    "play15": dict(play=15), "mu70": dict(mu=.7), "mu50": dict(mu=.5),
    "tuned": dict(pos=3, sag=2, zero=2, mu=.85),
    "mid": dict(pos=5, sag=3, zero=5, play=15, mu=.7),
    "firstbuild": dict(pos=10, sag=6, zero=5, play=15, mu=.7),
    "sag1": dict(sag=1), "sag2": dict(sag=2), "sag3": dict(sag=3), "sag4": dict(sag=4),
    "high3": dict(sag=-3), "high6": dict(sag=-6)}
ORIGINAL = fable_servo.loop
KEEP = ("end_mm heading_deg tilt_deg drift_mm carry_fraction first_loss rise_mm open_result free "
        "interference dock_mm saturated_fraction peak_tilt_deg").split()


def loop_with(p, seed):
    def loop(b, m, v, c, home=0.):
        s = ORIGINAL(b, m, v, c, home)
        u = np.random.default_rng([seed, 4242]).uniform(-1., 1., len(s.q))
        rotary = np.arange(len(s.q)) % 6 != 0
        if p.get("zero"):
            s.sensor.zero = s.sensor.zero + rotary * u * p["zero"] * 1e-3
        if p.get("play"):
            s.play = np.where(rotary, p["play"] * 1e-3, s.play)
        return s
    return loop


def world_of(room, p, seed):
    w = copy.deepcopy(room)
    a = np.random.default_rng([seed, 777]).uniform(0, 2 * np.pi)
    e = p.get("pos", 0) * 1e-3
    for k in ("x", "wall", "front"):
        w[k] = w[k] + e * np.cos(a)
    w["y"] += e * np.sin(a)
    w["z"] += p.get("sag", 0) * 1e-3
    w["mu"] *= p.get("mu", 1.)
    return w, round(float(np.degrees(a)), 1)


def job(a):
    case, names, out = a
    base = {k: case[k] for k in ("task", "cell", "seed", "block", "index")}

    def write(rec):
        with open(out, "a") as f:
            f.write(json.dumps(rec) + "\n")
    try:
        room = domain.conditions(dict(case, mode="M"))
        t = time.time()
        skill = g7.skill_for(dict(case, mode="M"), room, {})
        prog = skill.plan() if skill is not None else None
        plan_s = round(time.time() - t, 2)
    except Exception:
        return write(dict(base, cond="plan", error=traceback.format_exc()[-800:]))
    if prog is None:
        return write(dict(base, cond="plan", refused=1, plan_s=plan_s))
    for name in names:
        p = CONDITIONS[name]
        rec = dict(base, cond=name, plan_s=plan_s, duration=prog.duration, screen_mm=1000 * prog.screen)
        t = time.time()
        try:
            q = copy.deepcopy(prog)
            q.c = dict(q.c, mode="A")
            world, angle = world_of(q.c["room"], p, case["seed"])
            row = {}
            fable_servo.loop = loop_with(p, case["seed"])
            execute.run(q.c, q, row, world=world)
            m = row.get("metrics", {})
            rec.update(passed=int(row["outcome"] == "pass"), events=row["events"], cause=row.get("cause"),
                       angle=angle, metrics=g7.plain({k: m.get(k) for k in KEEP}))
        except Exception:
            rec.update(passed=0, events=["error"], error=traceback.format_exc()[-800:])
        finally:
            fable_servo.loop = ORIGINAL
        write(dict(rec, sim_s=round(time.time() - t, 1)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--cells", default="same,item", help="same, item, room, both")
    ap.add_argument("--tasks", default="")
    ap.add_argument("--per-task", type=int, default=1, help="requests per task and cell")
    ap.add_argument("--conditions", default="base,pos5,pos10,pos20,sag6,sag15,zero5,zero10,play15,mu70,mu50,tuned,mid,firstbuild")
    a = ap.parse_args()
    tasks = set(filter(None, a.tasks.split(",")))
    names = a.conditions.split(",")
    done = set()
    if os.path.exists(a.out):
        for line in open(a.out):
            z = json.loads(line)
            done.add((z["block"], z["index"], z["cond"]))
    jobs = []
    for cell in a.cells.split(","):
        seen = {}
        for r in g7.requests():
            if r["cell"] != cell or (tasks and r["task"] not in tasks):
                continue
            seen[r["task"]] = seen.get(r["task"], 0) + 1
            if seen[r["task"]] > a.per_task or (r["block"], r["index"], "plan") in done:
                continue
            todo = [n for n in names if (r["block"], r["index"], n) not in done]
            if todo:
                jobs.append((r, todo, a.out))
    print(len(jobs), "requests,", sum(len(j[1]) for j in jobs), "runs", flush=True)
    with mp.get_context("spawn").Pool(a.workers, maxtasksperchild=4) as pool:
        for _ in pool.imap_unordered(job, jobs):
            pass


if __name__ == "__main__":
    main()
