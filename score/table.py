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

Hard hits (verdict.HIT_N) count in the headline since 23 December 2026, 13:00 UTC, and the table says how many runs that rule took from it. Since 24 December
it also asks that the article was carried to its goal and not pushed (score/way.py), stood near it as the hand opened, and that no brush or scrubber was pressed above verdict.TOOL_N in any phase. The table
says what these rules took. "delivered" and "strict" ask for none of that. When some of the runs are older and lack what a rule asks for, all are judged by the newest rules that every run can be judged by, and the
table says so. score/grazes.py can scan an old batch for hits. How an article was moved can't be found out afterwards: such a batch has to run again, unless it kept its ticks (metrics.track, score.way.again).
What still wins the headline without being worth it stands in score/verdict.py.

The line on computing time holds the longest step and the total of all steps, because a controller that computes for 24 s in slices of 30 ms shows no long step.

"gentle" beside the headline is no headline: how many of its runs would remain if a press above verdict.PRESS_N failed them, that is more
force than that between a held article and whatever supports it, as a hand grips it, carries it or sets it down (score/press.py). "not rec." means that a run of the row does
not know it, as in every batch before 24 December 2026; that is no zero. The lines above the table say where the presses were, and in how many runs of the
headline the article was moved, slid or stands turned. Only strict asks for the first two. The heading of cup, mug, bowl and plate every verdict asks for, that
of spoon, bin, block and scrubber none.
python -m score.press BATCH lists the presses run by run, and python -m score.why BATCH says what went wrong first in the runs that the errors spoil.

A line that begins with ASSUMED says what a planner switch of these runs takes for true without having seen it (score/controllers.py, ASSUMES). It goes with every number quoted from them.
The lines from LEFT OUT on, below everything else, say what the simulation of the drawn wrist leaves out (bodies.LEFT_OUT). They stand there when a run had that wrist, and go with every count of it.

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
    return dict(p.get("options", {}), **{k: p[k] for k in ("planner", "wrist") if p.get(k)})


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


def assumed(runs):
    """What the planner switches of these runs take for true without having seen it (score/controllers.py, ASSUMES)."""
    return sorted({x for r in runs for x in controllers.assumes(r["options"], r["controller"])})


def left_out(runs):
    """What stands under every count with the drawn wrist: lines, none for a list without it."""
    n = sum((r["options"].get("wrist") or {}).get("mass") == "drawn" for r in runs)
    if not n:
        return []
    import bodies
    return [f"LEFT OUT of the {n} runs with the drawn wrist. Nothing of it is built, and all of this makes a real one worse:", *(f"  {x}" for x in bodies.LEFT_OUT)]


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


def newest(runs):
    """The newest rules by which all executed runs can be judged (verdict.rules)."""
    return min((verdict.rules(r) for r in runs if r["executed"]), default=verdict.NOW)


def even(runs):
    """One rule for all runs -> (runs, None), or (the runs by the newest rules that all of them can be judged by, a sentence)."""
    rule = newest(runs)
    if rule == verdict.NOW:
        return runs, None
    return [verdict.by(r, rule) for r in runs], unknown([r for r in runs if r["executed"]])


def unknown(ran):
    if not all(map(verdict.knows_hits, ran)):
        return (f"HARD HITS NOT COUNTED: {sum(not verdict.knows_hits(r) for r in ran)} of {len(ran)} executed runs hold no list of them, so every headline here is by the rule before 23 December 2026, "
                f"13:00 UTC, which lets a hit without 20 ms of contact in one piece pass at any force, and an article that was pushed to its goal (python -m score.grazes --help scans such a batch)")
    return (f"PUSHES NOT COUNTED: {sum(not verdict.knows_way(r) for r in ran)} of {len(ran)} executed runs don't know how the article came to its place or how hard it was pressed, so every headline here is by the "
            f"rules before 24 December 2026, which let an article that was pushed to its goal pass, and a brush at any force outside the phase Wipe (score/way.py)")


def hard(runs):
    """How many executed runs went over the limit for hits, and which of them would have made the headline without that rule."""
    ran = [r for r in runs if r["executed"]]
    taken = defaultdict(list)
    for r in ran:
        if verdict.headline(r, rule=0) and not verdict.headline(r, rule=1):
            taken[f"{who(r)}, {r['condition']['name']}"].append(r["request"]["index"])
    peaks = [max(z["peak_N"] for z in verdict.hard_hits(r)) for r in ran if verdict.hard_hits(r)]
    return dict(limit_N=verdict.HIT_N, runs=len(ran), known=sum(map(verdict.knows_hits, ran)), over_limit=len(peaks), peak_N=max(peaks, default=None),
                deep=sum("deep_contact" in r["events"] for r in ran if verdict.hard_hits(r)), taken=sum(map(len, taken.values())), taken_from={k: sorted(v) for k, v in taken.items()})


def hitting(p):
    where = "; ".join(f"{k}: {', '.join(map(str, v))}" for k, v in p["taken_from"].items())
    return (f"hit limit {p['limit_N']:g} N for every other forbidden contact, at any physics step, however short: {p['over_limit']} of {p['runs']} executed runs went over it"
            + f", highest peak {p['peak_N'] or 0:.0f} N" * bool(p["over_limit"]) + f", in {p['deep']} of them the contact model also overlapped by more than {verdict.DEEP_MM:g} mm (deep_contact)" * bool(p["deep"]) + f"\nTHE RULE FOR HARD HITS TOOK {p['taken']} RUNS FROM THE HEADLINE" + f" ({where})" * bool(where))


def most(values, runs):
    """-> (the highest value, whose it is); None where nobody has one."""
    top = max(((v, i) for i, v in enumerate(values) if v is not None), default=None)
    return (None, None) if top is None else (top[0], f"{who(r := runs[top[1]])}, {r['condition']['name']}, {r['request']['task']} {r['request']['index']}")


def carrying(runs):
    """How the article came to its place: how many executed runs pushed it, let it go too far from its goal or bore down on a brush, and what these rules took from the headline."""
    ran = [r for r in runs if r["executed"]]
    known, lost = [r for r in ran if verdict.knows_way(r)], defaultdict(list)
    for r in known:
        if verdict.headline(r, rule=1) and not r["delivered_with_touch"]:
            lost[f"{who(r)}, {r['condition']['name']}"].append(r["request"]["index"])
    won, way = [r for r in known if r["delivered_with_touch"]], lambda k: lambda r: r["metrics"]["way"][k]
    far, turned, scraped, low, tool = (most([f(r) for r in won], won) for f in (way("pushed_mm"), way("turned_deg"), way("scrapes"), way("slid_mm"), verdict.tool_N))
    return dict(limit_mm=verdict.PUSH_MM, limit_deg=verdict.TURN_DEG, drag_limit_mm=verdict.DRAG_MM, low_limit_mm=verdict.LOW_MM, scrape_limit=verdict.SCRAPES, far_limit_mm=verdict.OFF_MM, tool_limit_N=verdict.TOOL_N, runs=len(ran), known=len(known), pushed=sum(map(verdict.pushed, known)), bore=sum(map(verdict.bore, known)), far=sum(map(verdict.far, known)),
                taken=sum(map(len, lost.values())), taken_from={k: sorted(v) for k, v in lost.items()},
                most_mm=far[0], most_mm_in=far[1], most_deg=turned[0], most_deg_in=turned[1], most_scrapes=scraped[0], most_scrapes_in=scraped[1], most_low_mm=low[0], most_low_in=low[1], tool_N=tool[0], tool_in=tool[1])


def coming(p):
    where = "; ".join(f"{k}: {', '.join(map(str, v))}" for k, v in p["taken_from"].items())
    return (f"push limit {p['limit_mm']:g} mm for an article that was set down, and for a brush, drawer or door that was let go, {p['limit_deg']:g} degrees for a dish; {p['drag_limit_mm']:g} mm for dragging between lift and set-down, {p['scrape_limit']} scrapes on the way, "
            f"{p['low_limit_mm']:g} mm over its support or without a hold in the whole run; {p['far_limit_mm']:g} mm from the goal as the hand opens; brush and scrubber {p['tool_limit_N']:g} N in every phase: "
            f"{p['pushed']} of {p['runs']} executed runs pushed or dragged it, {p['far']} let it go too far away, {p['bore']} pressed too hard\nTHESE RULES TOOK {p['taken']} RUNS FROM THE HEADLINE" + f" ({where})" * bool(where)
            + ", and none from delivered or strict, which don't ask for them"
            + (f"; the most in a run of the headline {p['most_mm']:.1f} mm ({p['most_mm_in']}), {p['most_deg']:.1f} degrees, {p['most_scrapes']} scrapes, {p['most_low_mm']:.1f} mm in the whole run" if p["most_mm"] is not None else "")
            + (f", {p['tool_N']:.1f} N on a brush or scrubber" if p["tool_N"] is not None else ""))


def computing(runs):
    """Wall time that the controllers took on this computer, or None when no run tells it."""
    ran = [r for r in runs if r["executed"]]
    known = [r for r in ran if r["metrics"].get("steps_s") is not None]
    if not known:
        return None
    step, all_ = most([r["metrics"]["step_max_ms"] for r in known], known), most([r["metrics"]["steps_s"] for r in known], known)
    share = most([r["metrics"]["steps_s"] / r["metrics"]["end_s"] if r["metrics"].get("end_s") else None for r in known], known)
    make = most([r["metrics"].get("make_s") for r in known], known)
    looked = [r for r in known if r["metrics"].get("looks_s")]
    look = most([max(r["metrics"]["looks_s"]) for r in looked], looked)
    return dict(runs=len(ran), known=len(known), make_max_s=make[0], make_in=make[1], step_max_ms=step[0], step_max_in=step[1], steps_max_s=all_[0], steps_max_in=all_[1], steps_median_s=median(r["metrics"]["steps_s"] for r in known), share_max=share[0], share_in=share[1],
                looks=sum(len(r["metrics"]["looks_s"]) for r in looked), look_max_s=look[0], look_in=look[1], charged_s=min((r["metrics"]["frames"]["charged_s"] for r in looked), default=None))


def clocked(z):
    if z is None:
        return "computing time of the controllers not recorded"
    return (f"computing time of the controllers on this computer, which the simulated robot does not wait for: longest step {z['step_max_ms']:.1f} ms ({z['step_max_in']}); all steps of a run together "
            f"{z['steps_median_s']:.1f} s in the median, {z['steps_max_s']:.1f} s at most ({z['steps_max_in']})" + (f", at most {100 * z['share_max']:.0f}% of the run's own time ({z['share_in']})" if z["share_max"] is not None else "")
            + (f"; before the first step {z['make_max_s']:.1f} s at most" if z["make_max_s"] is not None else "")
            + (f"; {z['looks']} further looks of the fixed camera, {z['look_max_s']:.2f} s at most ({z['look_in']}), for each of which the robot stands still {z['charged_s']:.1f} s" if z["looks"] else "")
            + f"; not recorded in {z['runs'] - z['known']} of {z['runs']} runs" * (z["known"] < z["runs"]))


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
                               ("turned_deg", press.OFF_DEG, off), ("low_mm", verdict.DRAG_MM, low)):
        seen = [(value(r), r) for r in won if value(r) is not None]
        top = max(seen, key=lambda x: x[0], default=None)
        out[name] = dict(limit=limit, runs=len(seen), over=sum(v > limit for v, _ in seen), most=top and top[0], where=top and f"{who(top[1])}, {top[1]['condition']['name']}, {top[1]['request']['task']} {top[1]['request']['index']}")
    return out


def low(r):
    """mm that a loose article was moved over its support in all, before the first lift too."""
    return None if r["request"]["task"] in (*verdict.WIPED, "drawer", "cupboard") else (r["metrics"].get("way") or {}).get("slid_mm")


def off(r):
    return press.heading(r["request"]["task"], r["metrics"].get("heading_deg"))


def handling(z):
    words = dict(moved_mm=("moved more than {:g} mm before the grip", "mm"), slid_mm=("slid more than {:g} mm in the hand", "mm"), turned_deg=("ended more than {:g} degrees off a goal that has a heading", "degrees"),
                 low_mm=("made more than {:g} mm of its way over its support, also before the grip", "mm"))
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
    rule = newest(ran)
    note = note or (None if rule == verdict.NOW else unknown(ran))
    wide = max(len("controller"), *(len(marked(z)) for z in rows)) + 2
    commits = sorted({(r["commit"] or "?")[:9] for r in runs})
    out = [f"{len(runs)} simulated runs, sets {sorted({r['request']['set'] for r in runs})}, commits {commits}, "
           f"{len(bad)} jobs without a result" + ", counted as failures" * bool(bad), touching(peaks(runs)), *([hitting(hard(runs))] if rule else []), note or coming(carrying(runs)), pressing(presses(runs)), handling(handled(runs)), clocked(computing(runs)),
           *([named_apart(z)] if (z := beyond(runs)) else []), *(f"ASSUMED: {x}" for x in assumed(runs)), "steppers " + ", ".join(f"{k} {n}" for k, n in Counter(r["stepper"] for r in runs if r["executed"]).items())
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
                first_hit=hits[0] if hits else None, way=m.get("way"), tool_N=verdict.tool_N(r), step_max_ms=m.get("step_max_ms"), step_max_at=m.get("step_max_at"), steps_s=m.get("steps_s"), make_s=m.get("make_s"), drop_mm=(seen.get("drop") or {}).get("fall_mm"), interference=m.get("interference"), final=r["hashes"].get("final"))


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
    if wrist := left_out([*runs, *studies]):
        print("\n".join(["", *wrist]))
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        data = dict(batches=a.batches, commits=sorted({r["commit"] or "" for r in runs}), machines=sorted({r["machine"] or "" for r in runs}),
                    touch=peaks(runs), hits=hard(runs) if newest(runs) else note, way=note or carrying(runs), computing=computing(runs), press=presses(runs), handled=handled(runs), unreachable=beyond(runs), assumes=assumed(runs), **({"made": z} if (z := origin(a.batches)) else {}), simulated=True, table=rows, causes=ranking(rows), jobs_without_result=bad,
                    **({"studies": dict(about=STUDIES, table=summary(studies), jobs_without_result=lost)} if studies else {}), **({"left_out": wrist} if wrist else {}))
        body = json.dumps(data, indent=1)[:-2] + ',\n "runs": [\n' + ",\n".join(json.dumps(compact(r)) for r in [*runs, *studies]) + "\n]}\n"
        json.loads(body)
        a.out.write_text(body)


if __name__ == "__main__":
    main()
