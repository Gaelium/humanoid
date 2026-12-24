"""The baseline table from finished batches: counts of requests with Wilson 95% intervals, and the ranking of causes.

A job that failed, ran out of time or died left no record. It counts as a failure in every condition in its parameters.

    python -m score.table BATCH [BATCH ...]                 simq batches or files of result lines
    python -m score.table BATCH --out score/results/X.json  also the numbers and one compact row per run
    python -m score.table compare A B                       a paired test of two controllers, see score/compare.py
    python -m score.table base03                            the baseline by the rules of today; made from base02 by score/grazes.py join

Rows that must not be mixed with the others are refused unless --allow names them: "legacy" runs, runs with only the article
"offset", runs on another "stepper" than c, and runs from the old "start" that gave the joint zeros away (all before 23 December).
canister45 is another scene and has a table of its own (python -m plant.clear table).

"study" runs are no scores (score/verdict.py, STUDY RUNS): those that say so, and all with the options retry, look or eye. They are refused too. With --allow study
they get a table of their own below the other one, under names that begin with STUDY, and are in none of its counts.

"[guarded here]" beside a controller: its planner was patched in and ran in the scorer's process, where it can read what is hidden
(score/closed.py). Such a row is no result, and compare refuses it.

Two intervals: "95%" takes the requests as independent and answers for more requests of these 15 tasks. "by task" draws whole tasks again
(score/compare.py) and answers for other tasks of this kind. The tasks differ a lot, so it is the wider one, and the one to quote when
somebody asks how good the robot is at household tasks.
WARNING. "by task" rests on 15 tasks and is still too narrow near 100% (in invented worlds with 90% delivered it held the truth in 87 to 100%
of the trials, not in 95), and for a step that helps only one or two tasks (77 to 79%, see score/compare.py). When all runs of all tasks were
delivered the draws see nothing, so the row then gives a one-sided bound: ">=78%" with 15 tasks, because 15 tasks that all work would still be
seen in 2.5% of the draws if only 78% of such tasks worked. "<=22%" is the same for none at all.

Hard hits (verdict.HIT_N) count in the headline since 23 December 2026, 13:00 UTC, and the table says how many runs that rule took from it. When
some of the runs are older and hold no list of hits, all are judged by the rule before, and the table says so. score/grazes.py can scan an old batch.

"gentle" beside the headline is no headline: how many of its runs would remain if a press above verdict.PRESS_N failed them, that is more
force than that between a held article and whatever supports it, as a hand grips it, carries it or sets it down (score/press.py). "not rec." means that a run of the row does
not know it, as in every batch before 24 December 2026; that is no zero. The lines above the table say where the presses were, and in how many runs of the
headline the article was moved, slid or stands turned. Only strict asks for the first two. The heading of cup, mug, bowl and plate every verdict asks for, that
of spoon, bin, block and scrubber none.
python -m score.press BATCH lists the presses run by run, and python -m score.why BATCH says what went wrong first in the runs that the errors spoil.

The headline is delivered with touch (score/verdict.py). Its interval and the causes belong to it. Every request is counted, refused ones too. "doubt" counts headline successes in
which the contact model overlapped by more than 5 mm (deep_contact). --touch-n recomputes everything for another limit.
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
from statistics import median
import sys

from fable.compare import wilson

from rig import record

from . import compare, conditions, controllers, observe, press, sets, verdict

ODD = dict(legacy=lambda r: bool(r["request"].get("legacy")), offset=lambda r: r["request"]["offset"] != "scene",
           stepper=lambda r: r["executed"] and r["stepper"] != "c" and "broke" not in r["metrics"],
           start=lambda r: r["request"]["start"] != "held", study=verdict.study)
STUDIES = ("STUDY RUNS, NO SCORES. What follows is in no headline and is never put beside one: the rules by which these runs are judged can still be got round with their options "
           "(score/verdict.py, STUDY RUNS)")
ROOMS = (("familiar", (True,)), ("unfamiliar", (False,)), ("all", (True, False)))


def lines(name):
    """The last result line of every job: a job that was tried again has more than one."""
    if not Path(name).is_file():
        from simq import store
        return store.results(name)
    last = {}
    for i, x in enumerate(Path(name).read_text().splitlines()):
        if x.strip():
            x = json.loads(x)
            last[(x.get("batch"), x["job"]) if "job" in x else i] = x
    return list(last.values())


def unfinished(names):
    """Jobs of these batches that have no last word yet."""
    from simq import store
    names = [n for n in names if not Path(n).is_file()]
    if not names or not (store.HOME / "results").exists():
        return 0
    marks = ",".join("?" * len(names))
    return store.connect().execute(f"select count(*) from jobs where batch in ({marks}) and status not in ('done','error','timeout')", names).fetchone()[0]


def origin(names):
    """Where the parts of a batch come from that score/grazes.py has joined."""
    made = [x["made"] for n in names for x in lines(n) if x.get("made")]
    return dict(rows=sorted({tuple(z["rows"]) for z in made}), hits=sorted({tuple(h) for z in made for h in z["hits"]}), judged=sorted({z["judged"] for z in made}), jobs=len(made)) if made else None


def options(p):
    return dict(p.get("options", {}), **({"planner": p["planner"]} if p.get("planner") else {}))


def named(n):
    """A condition by its name; one that only the failed job knew keeps the name alone."""
    return conditions.CONDITIONS[n].record() if n in conditions.CONDITIONS else dict(dict.fromkeys(record.CONDITION), name=n)


def failed(x):
    """Records for a job that left none."""
    p = x["params"]
    legacy = bool(p.get("legacy"))
    request = dict(sets.identity(p["set"], p["index"]), legacy=legacy, claim=p.get("claim"), start=p.get("start", "plan" if legacy else "held"),
                   offset=p.get("offset", "article" if legacy else "scene"), salt=None, **({"study": True} if p.get("study") else {}))
    return [record.check(dict(format=record.RUN, source="sim", request=request, controller=p["controller"], options=options(p),
                              body=p.get("body", "outboard155"), hand=p.get("hand", "broad"), stepper=p.get("stepper", "c"),
                              condition=named(n), executed=False, delivered_with_touch=False, delivered=False,
                              strict=False, cause="controller" if "Leak: " in (x.get("error") or "") else "simulation", refusal="other", events=["error"], event_s={}, hashes={}, plan_s=0., sim_s=0.,
                              duration_s=0., metrics=dict(broke="job", error=f"{x['status']}: {(x.get('error') or '')[-300:]}")))
            for n in p["conditions"]]


def strange(name, x):
    """Why a line is no result of score.run:one, as a sentence."""
    if "canister45" in (x["params"].get("set"), *(x.get("record") or ())):
        return (f"{name} ran on canister45, a scene in which the canister can be moved. Its numbers are never put beside those of another set. "
                f"It has a table of its own: python -m plant.clear table {name}")
    return f"{name} has no results of score.run:one, but of {x.get('entry') or 'something else'}"


def load(names, allow=()):
    """-> (runs, jobs without a result). A run that appears twice is an error, not an average."""
    runs, bad, seen, odd = [], [], set(), Counter()
    for name in names:
        for x in lines(name):
            if x["status"] != "done":
                bad.append(dict(params=x["params"], status=x["status"], error=(x.get("error") or "")[-300:]))
            try:
                found = x["record"]["runs"] if x["status"] == "done" else failed(x)
            except (KeyError, TypeError, FileNotFoundError):        # another entry, or a set that only its own entry knows
                raise ValueError(strange(name, x)) from None
            for r in found:
                key = (who(r), r["condition"]["name"], r["request"]["set"], r["request"]["index"])
                if key in seen:
                    raise ValueError(f"{key} is there twice")
                seen.add(key)
                r["request"].setdefault("offset", x["params"].get("offset", "article" if r["request"].get("legacy") else "scene"))
                r["request"].setdefault("start", "plan")
                odd.update(k for k, is_odd in ODD.items() if k not in allow and is_odd(r))
                runs.append(dict(r, commit=x.get("commit"), machine=x.get("machine")))
    if odd:
        raise ValueError("Not in one table with ordinary runs: " + ", ".join(f"{n} of {len(runs)} runs are odd in {k}" for k, n in odd.items())
                         + ". Say --allow " + ",".join(odd) + " if you mean them")
    return runs, bad


def who(r):
    more = [f"{k}={json.dumps(v)}" for k, v in sorted(r["options"].items())]
    more += [r["body"]] * (r["body"] != "outboard155") + [r["hand"]] * (r["hand"] != "broad")
    return " ".join(["STUDY"] * verdict.study(r) + [r["controller"], *more])


def beyond(runs):
    """What became of the requests that no pose of this body was found to reach (plant/unreachable.json, package 3). They are in every count above and below: this only
    names them. None when the runs hold none of them."""
    path = Path(__file__).resolve().parents[1] / "plant/unreachable.json"
    known = json.loads(path.read_text()) if path.exists() else {}
    rs = [r for r in runs if known and (r["request"]["set"], r["body"]) == (known["set"], known["body"]) and str(r["request"]["index"]) in known["requests"]]
    return dict(requests=sorted({r["request"]["index"] for r in rs}), of=len({(r["request"]["set"], r["request"]["index"]) for r in runs}), runs=len(rs),
                delivered=sum(r["delivered_with_touch"] for r in rs), why=known["why"]) if rs else None


def named_apart(z):
    return (f"{len(z['requests'])} of the {z['of']} requests ask for what no pose of this body was found to reach: {', '.join(map(str, z['requests']))} (plant/unreachable.json; a search, no proof). "
            f"The headline counts them like all others: {z['delivered']} of their {z['runs']} runs are delivered")


def cell(rs):
    n = len(rs)
    out = dict(n=n, ran=sum(r["executed"] for r in rs), with_touch=sum(r["delivered_with_touch"] for r in rs),
               delivered=sum(r["delivered"] for r in rs), strict=sum(r["strict"] for r in rs),
               doubt=sum(r["delivered_with_touch"] and "deep_contact" in r["events"] for r in rs),
               gentle=sum(map(verdict.gentle, rs)) if all(map(verdict.knows_press, rs)) else None,
               broke=sum("broke" in r["metrics"] or "error" in r["events"] for r in rs),
               unplanned=sum("broke" in r["metrics"] and not r["executed"] for r in rs), guarded_here=sum(r["metrics"].get("closed") == controllers.HERE for r in rs))
    again, extra = [r for r in rs if (r["metrics"].get("attempts") or 1) > 1], sorted(r["metrics"].get("extra_s") or 0. for r in rs)
    out.update(again=len(again), again_delivered=sum(r["delivered_with_touch"] for r in again), extra_median_s=median(extra), extra_max_s=extra[-1])
    return dict(out, wilson95=[round(x, 4) for x in wilson(out["with_touch"], n)], causes=dict(Counter(
        r["cause"] for r in rs if not r["delivered_with_touch"]).most_common()))


def peaks(runs):
    """Highest force of a deliberate touch and of any fingertip touch, in N, how many runs had one, how many went over the limit,
    and in how many the force alone costs the headline."""
    seen = [(r["metrics"].get("observed") or {}) for r in runs]
    feel, tip = ([z[k] for z in seen if z.get(k) is not None] for k in ("feel_N", "tip_N"))
    return dict(limit_N=verdict.TOUCH_N, feel_runs=len(feel), feel_peak_N=max(feel, default=None),
                tip_runs=len(tip), tip_peak_N=max(tip, default=None), over_limit=sum(x > verdict.TOUCH_N for x in tip),
                force_alone=sum(r["delivered"] and not r["delivered_with_touch"] for r in runs))


def even(runs):
    """One rule for all runs -> (runs, None), or (runs by the rule before hard hits counted, a sentence) when some do not know their hits."""
    ran = [r for r in runs if r["executed"]]
    if all(map(verdict.knows_hits, ran)):
        return runs, None
    return [verdict.by_the_old_rule(r) for r in runs], unknown(ran)


def unknown(ran):
    return (f"HARD HITS NOT COUNTED: {sum(not verdict.knows_hits(r) for r in ran)} of {len(ran)} executed runs hold no list of them, so every headline here is by the rule before 23 December 2026, "
            f"13:00 UTC, which lets a hit without 20 ms of contact in one piece pass at any force (python -m score.grazes --help scans such a batch)")


def hard(runs):
    """How many executed runs went over the limit for hits, and which of them would have made the headline without that rule."""
    ran = [r for r in runs if r["executed"]]
    taken = defaultdict(list)
    for r in ran:
        if verdict.headline(r, hits=False) and not r["delivered_with_touch"]:
            taken[f"{who(r)}, {r['condition']['name']}"].append(r["request"]["index"])
    peaks = [max(z["peak_N"] for z in verdict.hard_hits(r)) for r in ran if verdict.hard_hits(r)]
    return dict(limit_N=verdict.HIT_N, runs=len(ran), known=sum(map(verdict.knows_hits, ran)), over_limit=len(peaks), peak_N=max(peaks, default=None),
                taken=sum(map(len, taken.values())), taken_from={k: sorted(v) for k, v in taken.items()})


def hitting(p):
    where = "; ".join(f"{k}: {', '.join(map(str, v))}" for k, v in p["taken_from"].items())
    return (f"hit limit {p['limit_N']:g} N for every other forbidden contact, at any physics step, however short: {p['over_limit']} of {p['runs']} executed runs went over it"
            + f", highest peak {p['peak_N'] or 0:.0f} N" * bool(p["over_limit"]) + f"\nTHE RULE FOR HARD HITS TOOK {p['taken']} RUNS FROM THE HEADLINE" + f" ({where})" * bool(where))


def presses(runs):
    """How hard articles were pressed on their support, over all executed runs that know it, and what that would take from the headline."""
    ran = [r for r in runs if r["executed"]]
    seen = [(r, r["metrics"]["press"]) for r in ran if verdict.knows_press(r)]
    mine = [(r, p) for r, p in seen if "furniture" not in p]
    over = [(r, p) for r, p in mine if p["peak_N"] > verdict.PRESS_N]
    taken = defaultdict(list)
    for r, _ in over:
        if r["delivered_with_touch"]:
            taken[f"{who(r)}, {r['condition']['name']}"].append(r["request"]["index"])
    top = max(mine, key=lambda x: x[1]["peak_N"], default=None)
    return dict(limit_N=verdict.PRESS_N, runs=len(ran), known=len(seen), furniture=len(seen) - len(mine), over_limit=len(over), bump_only=sum(p["push_N"] <= verdict.PRESS_N for _, p in over),
                parts={k: sum(p["parts"].get(k, {}).get("peak_N", 0.) > verdict.PRESS_N for _, p in mine) for k in press.PARTS},
                work_N=max((p["parts"]["work"]["peak_N"] for _, p in mine if "work" in p["parts"]), default=None),
                peak_N=top and top[1]["peak_N"], hardest=top and dict(run=f"{who(top[0])}, {top[0]['condition']['name']}, {top[0]['request']['task']} {top[0]['request']['index']}",
                                                                     **{k: top[1].get(k) for k in ("phase", "thing", "t", "over_ms")}),
                taken=sum(map(len, taken.values())), taken_from={k: sorted(v) for k, v in taken.items()})


def pressing(p):
    if p["known"] < p["runs"]:
        head = f"PRESS NOT RECORDED in {p['runs'] - p['known']} of {p['runs']} executed runs (python -m score.press shows what the old audit saw)"
        if not p["known"]:
            return head
    else:
        head = f"press limit {p['limit_N']:g} N, force between a held article and what supports it, without its weight, at any physics step, however short"
    where = "; ".join(f"{k}: {', '.join(map(str, v))}" for k, v in p["taken_from"].items())
    top = p["hardest"]
    return (head + f": {p['over_limit']} of {p['known'] - p['furniture']} runs with a loose article went over it"
            + f" (while gripping {p['parts']['grasp']}, on the way {p['parts']['way']}, setting down {p['parts']['place']}; in {p['bump_only']} of them it only bumped, and the hands never pushed that hard)" * bool(p["over_limit"])
            + (f", hardest press {p['peak_N']:.1f} N" + f" ({top['run']}: {top['phase']} on {top['thing']}, above the limit for {top['over_ms']:g} ms)" * (top["phase"] is not None) if top else "")
            + (f"; apart from that up to {p['work_N']:.1f} N while pressing and wiping, which scrubber and palmbrush ask for" if p.get("work_N") is not None else "")
            + f"\n\"gentle\" leaves out {p['taken']} runs of the headline" + f" ({where})" * bool(where) + ". It is a column, no verdict")


def handled(runs):
    """What became of the article in the runs of the headline: moved before the grip, slid in the hand between grip and release, and its heading in the end."""
    won = [r for r in runs if r["delivered_with_touch"]]
    out = {}
    for name, limit, value in (("moved_mm", press.MOVED_MM, lambda r: r["metrics"].get("prior_mm")), ("slid_mm", press.SLID_MM, lambda r: r["metrics"].get("drift_mm")),
                               ("turned_deg", press.OFF_DEG, off)):
        seen = [(value(r), r) for r in won if value(r) is not None]
        top = max(seen, key=lambda x: x[0], default=None)
        out[name] = dict(limit=limit, runs=len(seen), over=sum(v > limit for v, _ in seen), most=top and top[0], where=top and f"{who(top[1])}, {top[1]['condition']['name']}, {top[1]['request']['task']} {top[1]['request']['index']}")
    return out


def off(r):
    return press.heading(r["request"]["task"], r["metrics"].get("heading_deg"))


def handling(z):
    words = dict(moved_mm=("moved more than {:g} mm before the grip", "mm"), slid_mm=("slid more than {:g} mm in the hand", "mm"), turned_deg=("ended more than {:g} degrees off a goal that has a heading", "degrees"))
    return "in the runs of the headline the article " + "; ".join(
        words[k][0].format(x["limit"]) + f" in {x['over']} of {x['runs']}" + (f", the most {x['most']:.1f} {words[k][1]} ({x['where']})" if x["runs"] else "") for k, x in z.items())


def summary(runs):
    groups = defaultdict(list)
    for r in runs:
        groups[who(r), r["condition"]["name"]].append(r)
    out = []
    for (name, condition), rs in groups.items():
        for rooms, kinds in ROOMS:
            part = [r for r in rs if r["request"]["familiar"] in kinds]
            if part:
                tasks = {t: cell([r for r in part if r["request"]["task"] == t]) for t in dict.fromkeys(r["request"]["task"] for r in part)}
                row = cell(part)
                wide = compare.over_tasks([z["with_touch"] for z in tasks.values()], [z["n"] for z in tasks.values()], row["wilson95"], 0.)
                out.append(dict(controller=name, condition=condition, rooms=rooms, **row, tasks95=wide and [round(x, 4) for x in wide], tasks=tasks))
    return out


def ranking(rows):
    """Causes over all runs of one controller, with the number of runs that went wrong."""
    total = defaultdict(Counter)
    for z in rows:
        if z["rooms"] == "all":
            total[z["controller"]].update(z["causes"])
    return {k: dict(v.most_common()) for k, v in total.items()}


def pairs(runs):
    """Camera against known room on the same requests: {condition: [both, only known, only camera, neither]}."""
    got = defaultdict(dict)
    for r in runs:
        if who(r) in ("known", "camera"):
            got[r["condition"]["name"], r["request"]["set"], r["request"]["index"]][r["controller"]] = r["delivered_with_touch"]
    out = defaultdict(lambda: [0, 0, 0, 0])
    for (condition, *_), z in got.items():
        if len(z) == 2:
            out[condition][2 * (not z["known"]) + (not z["camera"])] += 1
    return dict(out)


def touching(p):
    show = lambda x: "none" if x is None else f"{x:.1f} N"
    return (f"touch limit {p['limit_N']:g} N per hand; deliberate touches in {p['feel_runs']} runs, highest peak {show(p['feel_peak_N'])}; "
            f"any fingertip touch in {p['tip_runs']} runs, highest peak {show(p['tip_peak_N'])}, {p['over_limit']} runs over the limit\n"
            f"a deliberate touch is sent down at {1e3 * observe.SLOW:g} mm/s at most, really lands at {1e3 * observe.FALL:g} and sweeps at {1e3 * observe.SWEEP:g} at most, "
            f"with jaws within {1e3 * observe.REAL:g} mm of the planned opening\n"
            f"the limit holds for every touch, however short, so \"with touch\" can be lower than \"delivered\": "
            f"{p['force_alone']} runs are delivered and miss the headline by force alone, by a touch or by a hit")


def by_task(z):
    if not z["tasks95"]:
        return "-"
    low, high = (100 * x for x in z["tasks95"])
    return f" >={low:.0f}%" if z["with_touch"] == z["n"] else f" <={high:.0f}%" if not z["with_touch"] else f"{low:3.0f}-{high:<3.0f}%"


def marked(z):
    """The controller of a row, with the mark of a planner that was patched in."""
    n = z["guarded_here"]
    return z["controller"] + (f" [{controllers.HERE}" + f" {n}/{z['n']}" * (n < z["n"]) + "]" if n else "")


def text(rows, runs, bad, open_jobs=0, note=None):
    """``note``: the sentence of ``even``."""
    ran = [r for r in runs if r["executed"]]
    note = note or (None if all(map(verdict.knows_hits, ran)) else unknown(ran))
    wide = max(len("controller"), *(len(marked(z)) for z in rows)) + 2
    commits = sorted({(r["commit"] or "?")[:9] for r in runs})
    out = [f"{len(runs)} simulated runs, sets {sorted({r['request']['set'] for r in runs})}, commits {commits}, "
           f"{len(bad)} jobs without a result" + ", counted as failures" * bool(bad), touching(peaks(runs)), note or hitting(hard(runs)), pressing(presses(runs)), handling(handled(runs)),
           *([named_apart(z)] if (z := beyond(runs)) else []), "steppers " + ", ".join(f"{k} {n}" for k, n in Counter(r["stepper"] for r in runs if r["executed"]).items())
           + "; planned in " + ", ".join(f"{k} {n}" for k, n in Counter(r["metrics"].get("closed") or "the scorer's process" for r in runs).most_common())
           + "; planners " + ", ".join(f"{k} {n}" for k, n in Counter(r["metrics"].get("fast") or "not recorded" for r in runs).most_common()),
           "2nd: runs with a second attempt, and how many of them the headline counts as delivered; extra: median and most seconds "
           "beyond the program", *([f"NOT COMPLETE: {open_jobs} jobs are not finished"] if open_jobs else []), "",
           f"{'controller':{wide}s}{'condition':17s}{'rooms':12s}{'with touch':>10s}{'gentle':>10s}  {'95%':10s}{'by task':9s}{'2nd':>8s}{'extra s':>11s}{'delivered':>10s}{'strict':>8s}{'doubt':>6s}{'refused':>8s}{'broke':>6s}  causes of the rest"]
    for z in rows:
        lo, hi = z["wilson95"]
        causes = ", ".join(f"{k} {v}" for k, v in z["causes"].items())
        second = f"{z['again']}, {z['again_delivered']}" if z["again"] else "0"
        tasks = by_task(z)
        out.append(f"{marked(z):{wide}s}{z['condition']:17s}{z['rooms']:12s}{z['with_touch']:>5d}/{z['n']:<4d}{'not rec.' if z['gentle'] is None else z['gentle']:>10}  "
                   f"{100 * lo:3.0f}-{100 * hi:<3.0f}%  {tasks:9s}{second:>8s}{z['extra_median_s']:>6.1f}{z['extra_max_s']:>5.1f}{z['delivered']:>8d}{z['strict']:>8d}{z['doubt']:>6d}{z['n'] - z['ran'] - z['unplanned']:>8d}{z['broke']:>6d}  {causes}")
    out += ["", "delivered with touch, of n, by task: familiar + unfamiliar rooms"]
    heads = list(dict.fromkeys((z["controller"], z["condition"]) for z in rows))
    mark = {(z["controller"], z["condition"]): marked(z) for z in rows if z["rooms"] == "all"}
    find = {(z["controller"], z["condition"], z["rooms"]): z["tasks"] for z in rows}
    for i, h in enumerate(heads):
        out.append(f"  [{i + 1}] {mark[h]}, {h[1]}")
    out.append(f"{'':11s}" + "".join(f"{f'[{i + 1}]':>14s}" for i in range(len(heads))))
    for t in dict.fromkeys(r["request"]["task"] for r in runs):
        parts = []
        for h in heads:
            z = [find.get((*h, rooms), {}).get(t) for rooms in ("familiar", "unfamiliar")]
            parts.append(" + ".join(f"{x['with_touch']}/{x['n']}" if x else "-" for x in z).rjust(14))
        out.append(f"{t:11s}" + "".join(parts))
    out += ["", "ranking of causes over all conditions listed"]
    out += [f"  {k}: " + ", ".join(f"{c} {n}" for c, n in v.items()) for k, v in ranking(rows).items()]
    out += [f"  same requests, {k}: delivered by both {a}, only with the known room {b}, only with the camera {c}, by neither {d}"
            for k, (a, b, c, d) in pairs(runs).items()]
    return "\n".join(out)


def compact(r):
    m, seen = r["metrics"], r["metrics"].get("observed") or {}
    hits = m.get("hits")
    return dict(controller=who(r), condition=r["condition"]["name"], **{k: r["request"][k] for k in ("set", "index", "task", "cell")},
                **{k: r[k] for k in ("executed", "delivered_with_touch", "delivered", "strict", "cause", "refusal", "events")},
                stepper=r["stepper"], start=r["request"]["start"], offset=r["request"]["offset"], broke=m.get("broke"), end_s=m.get("end_s"),
                early=m.get("early"), cut_short=m.get("cut_short"), stopped=m.get("stopped"), attempts=m.get("attempts"), extra_s=m.get("extra_s"), stage=m.get("stage"), end_mm=m.get("end_mm"), feel_N=seen.get("feel_N"), tip_N=seen.get("tip_N"),
                press_N=verdict.press_N(r) if r["executed"] else None, press_ms=(m.get("press") or {}).get("over_ms"), press=m.get("press"), prior_mm=m.get("prior_mm"), closing_mm=m.get("closing_mm"),
                drift_mm=m.get("drift_mm"), heading_off_deg=off(r), accident_s=seen.get("accident_s"), hits=hits and m["hit_count"] if hits is not None else None, hit_N=max((z["peak_N"] for z in hits or ()), default=None),
                first_hit=hits[0] if hits else None, drop_mm=(seen.get("drop") or {}).get("fall_mm"), interference=m.get("interference"), final=r["hashes"].get("final"))


def main():
    if sys.argv[1:2] == ["compare"]:
        return compare.main(sys.argv[2:])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batches", nargs="+")
    ap.add_argument("--touch-n", type=float, help="another fingertip limit in N")
    ap.add_argument("--allow", default="", help=f"kinds of odd rows to let in, of {','.join(ODD)}")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    try:
        runs, bad = load(a.batches, a.allow.split(","))
    except ValueError as error:
        raise SystemExit(str(error))
    if a.touch_n is not None:
        verdict.TOUCH_N = a.touch_n
        for r in runs:
            r["delivered_with_touch"] = verdict.delivered_with_touch(r)
    (runs, note), (studies, other) = (even([r for r in runs if verdict.study(r) == is_]) for is_ in (False, True))
    lost, bad = ([x for x in bad if verdict.study(x["params"]) == is_] for is_ in (True, False))
    rows, open_jobs = summary(runs), unfinished(a.batches)
    if runs or not studies:
        print(text(rows, runs, bad, open_jobs, note))
    if studies:
        print("\n" * 2 * bool(runs) + STUDIES)
        print(text(summary(studies), studies, lost, open_jobs, other))
    for x in [*bad, *lost]:
        print("NO RESULT", x)
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        data = dict(batches=a.batches, commits=sorted({r["commit"] or "" for r in runs}), machines=sorted({r["machine"] or "" for r in runs}),
                    touch=peaks(runs), hits=note or hard(runs), press=presses(runs), handled=handled(runs), unreachable=beyond(runs), **({"made": z} if (z := origin(a.batches)) else {}), simulated=True, table=rows, causes=ranking(rows), jobs_without_result=bad,
                    **({"studies": dict(about=STUDIES, table=summary(studies), jobs_without_result=lost)} if studies else {}))
        body = json.dumps(data, indent=1)[:-2] + ',\n "runs": [\n' + ",\n".join(json.dumps(compact(r)) for r in [*runs, *studies]) + "\n]}\n"
        json.loads(body)
        a.out.write_text(body)


if __name__ == "__main__":
    main()
