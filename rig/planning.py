"""Planning alone: where its time goes, and whether the compiled planner finds the same thing. Entry points for simq.

    python -m simq smoke --entry rig.planning:profile --params '{"block": "homesone", "index": 6}'
    python -m rig.planning jobs --cells room,both --indices 0-59 [--pack 5] > jobs.jsonl
    python -m simq submit --batch NAME --track pkg1 --entry rig.planning:both --jobs jobs.jsonl
    python -m rig.planning report NAME

No physics runs here. Requests are the public G7 ones, named by block and index as in score/error_test_runs.csv.
``both`` plans every request of a job with fable's planner and with rig/planner.py and compares the whole outcome: the
program's recipe, notes, effort, clearance and checks, or the refusal, with every count, witness and the state of the
random numbers.
"""
import argparse
import cProfile
import gc
import hashlib
import io
import json
import pstats
import time

from simq.parts import keep


def request(p):
    from fable import g7
    case, = [r for r in g7.requests() if (r["block"], r["index"]) == (p["block"], p["index"])]
    return dict(case, mode="M")


def skill_for(p):
    from fable import g7
    from robot import home_domain
    case = request(p)
    return case, g7.skill_for(case, home_domain.conditions(case), {})


def sha(x):
    from fable.g7 import plain
    return hashlib.sha256(json.dumps(plain(x), sort_keys=True).encode()).hexdigest()


def outcome(skill, prog):
    """Everything a plan or a refusal consists of, as plain values and hashes."""
    from fable.g7 import plain
    out = dict(planned=prog is not None, calls=skill.p.calls, summary=plain(skill.summary()), witnesses=sha(getattr(skill, "witness", None)),
               rng=sha(skill.p.rng.bit_generator.state))
    if prog is not None:
        out.update(recipe=sha(prog.recipe()), check=sha(prog.check), notes=plain(prog.notes),
                   **{k: plain(getattr(prog, k)) for k in ("duration", "effort", "gap", "screen")})
    return out


def plan(p, fast):
    from rig import planner
    case, skill = skill_for(p)
    gc.collect()
    t, cpu = time.perf_counter(), time.process_time()
    how = planner.accelerate(skill) if fast else "reference"
    prog = skill.plan()
    return dict(how=how, plan_s=round(time.perf_counter() - t, 4), cpu_s=round(time.process_time() - cpu, 4)), outcome(skill, prog), case


def both(p):
    """p["requests"]: list of block and index. Returns one row for each."""
    from rig import check
    rows = []
    for n, r in enumerate(p["requests"]):
        got = {}
        for fast in (False, True) if n % 2 else (True, False):
            got[fast] = plan(r, fast)
        (ref, a, case), (new, b, _) = got[False], got[True]
        rows.append(keep(dict(r, task=case["task"], cell=case["cell"], same=a == b, differences=check.differences(a, b)[:10], how=new["how"],
                         planned=a["planned"], calls=a["calls"], recipe=a.get("recipe"), outcome=sha(a),
                         plan_s=[ref["plan_s"], new["plan_s"]], cpu_s=[ref["cpu_s"], new["cpu_s"]])))
    return dict(rows=rows)


def profile(p):
    """cProfile of planning; "fast": true for the compiled planner. The profiler itself slows small functions most."""
    from rig import planner
    case, skill = skill_for(p)
    how = planner.accelerate(skill) if p.get("fast") else "reference"
    prof = cProfile.Profile()
    t = time.perf_counter()
    prof.enable()
    prog = skill.plan()
    prof.disable()
    plan_s = time.perf_counter() - t
    s = io.StringIO()
    pstats.Stats(prof, stream=s).sort_stats("tottime").print_stats(28)
    found = skill.summary()
    return dict(p, how=how, task=case["task"], cell=case["cell"], plan_s=round(plan_s, 2), planned=prog is not None, calls=skill.p.calls,
                tried=found.get("tried"), stages=found.get("stages"), top=s.getvalue().splitlines())


def save(name, path):
    """The compared requests as a small data file."""
    from simq import store
    lines = store.results(name)
    keep = "index task cell how same planned calls outcome plan_s".split()
    rows = sorted(({k: r[k] for k in keep} for x in lines if x["status"] == "done" for r in x["record"]["rows"]), key=lambda r: r["index"])
    head = dict(what="rig/planner.c and rig/planner.py against fable's planner: same program or same refusal, with every count, witness, note "
                     "and random state. outcome is the hash of all of it; plan_s is reference, then compiled. No physics runs here.",
                block=lines[0]["params"]["requests"][0]["block"], batch=name, commit=lines[0]["commit"], machine=lines[0]["machine"],
                same=sum(r["same"] for r in rows), of=len(rows))
    with open(path, "w") as f:
        f.write(json.dumps(head, indent=1)[:-2] + ',\n "rows": [\n  ' + ",\n  ".join(map(json.dumps, rows)) + "\n ]\n}\n")


def report(name):
    from simq import store
    lines = store.results(name)
    rows = [r for x in lines for r in (x["record"]["rows"] if x["status"] == "done" else x.get("parts", []))]
    for x in lines:
        if x["status"] != "done":
            print("NOT DONE", x["params"], (x.get("error") or "")[-300:])
    tasks = {}
    for r in rows:
        if not r["same"]:
            print("DIFFERS", r["block"], r["index"], r["task"], r["cell"], r["differences"][:3])
        tasks.setdefault((r["how"], r["task"]), []).append(r)
    print(f"{'planner':14}{'task':10}{'n':>4}{'same':>6}{'refused':>9}{'before s':>10}{'after s':>9}{'ratio':>7}{'worst before':>14}{'after':>8}")
    for (how, task), z in [*sorted(tasks.items()), (("", "all"), rows)]:
        a, b = (sum(r["plan_s"][k] for r in z) for k in (0, 1))
        print(f"{how:14.13}{task:10}{len(z):4}{sum(r['same'] for r in z):6}{sum(not r['planned'] for r in z):9}{a:10.1f}{b:9.2f}{a / b:7.1f}"
              f"{max(r['plan_s'][0] for r in z):14.1f}{max(r['plan_s'][1] for r in z):8.2f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    j = sub.add_parser("jobs")
    j.add_argument("--block", default="homesone")
    j.add_argument("--cells", default="room,both")
    j.add_argument("--tasks", default="")
    j.add_argument("--first", type=int, default=300, help="indices below this one")
    j.add_argument("--pack", type=int, default=5, help="requests per job")
    r = sub.add_parser("report")
    r.add_argument("batch")
    r.add_argument("--save", metavar="FILE", help="also write the rows, as in rig/planner_check.json")
    a = ap.parse_args()
    if a.do == "report":
        report(a.batch)
        return save(a.batch, a.save) if a.save else None
    from fable import g7
    rows = [dict(block=r["block"], index=r["index"]) for r in g7.requests(a.tasks.split(",") if a.tasks else None, a.cells.split(","))
            if r["block"] == a.block and r["index"] < a.first]
    for n in range(0, len(rows), a.pack):
        print(json.dumps(dict(requests=rows[n:n + a.pack])))


if __name__ == "__main__":
    main()
