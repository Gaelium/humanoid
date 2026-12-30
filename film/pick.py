"""Applies the rules of film/shots.json to finished batches and writes down which requests they choose, so nobody picks by looks.

A pick is a file in work/films/sim/picks. It names the commit that fixed the rule, the batch with the hash of its result file,
and the requests. A pick is not changed any more: a rule that gives another answer later is an error, not an update.

The one thing that a rule may leave open is the name of a batch that has not run yet: "batch": null under "who", with the "steps" of package 3 that its
runs must have. ``fill`` writes that name once, after it has checked that the batch is what the entry asks for. It changes nothing else.
"""
from collections import Counter
import datetime
import hashlib
import json
import subprocess

from rig import record
from score import sets, table, verdict

from . import ROOT, SIM, named, safe, shoot, words

SHOTS = ROOT / "film" / "shots.json"


class Waits(Exception):
    """The clip cannot be made yet."""


def shots():
    return json.loads(SHOTS.read_text())


def deciding(plan, clip):
    """All of shots.json that decides which requests a clip shows, and in what: everything but what the batches are called. The name of a batch counts too, but for the
    entries with "steps", where it is the open field: there "list" counts, and runs takes no other batch."""
    c, left = plan["clips"].get(clip), lambda who: ("label", "aside", "pressed", "waits") + ("batch",) * ("steps" in who)
    return c and [{k: c.get(k) for k in ("kind", "of", "condition", "rule", "count_first", "count_task", "count_also", "uncounted", "room")}, [{k: v for k, v in who.items() if k not in left(who)} for who in (plan["who"].get(n, {}) for n in c["of"])]]


def fixed(clip=None):
    """-> (commit, date) that last changed the rules, or, for one clip, the commit since which its own rule stands as it is: filling in a batch does not make it
    younger. Raises while the rules are not committed as they stand."""
    git = lambda *a: subprocess.run(["git", "-C", str(ROOT), *a], capture_output=True, text=True)
    name = str(SHOTS.relative_to(ROOT))
    if git("diff", "--quiet", "HEAD", "--", name).returncode or not (said := [x.split() for x in git("log", "--format=%H %cI", "--", name).stdout.splitlines()]):
        raise SystemExit(f"{name} is not committed as it stands. The rules are fixed in a commit before a clip is drawn")
    since = said[0]
    if clip:
        now = deciding(shots(), clip)
        for x in said:
            if deciding(json.loads(git("show", f"{x[0]}:{name}").stdout), clip) != now:
                break
            since = x
    return tuple(since)


def fits_steps(steps, options):
    """Has a run the steps that an entry asks for, and no others?"""
    return {*words.switches(options)} == {*steps}


def rule(*batches):
    """The older rules (score/verdict.py, ``rules``) by which all runs of these batches are counted, or None when their own verdicts can be counted as they stand. 0: from before hard hits
    counted, 23 December 2026, 13:00 UTC. 1: from before 24 December, when some of the runs know how the object was moved and others don't. As in score/table.py one run that lacks what a rule asks for takes
    the others along. A run in which no robot moved knows everything."""
    known = {verdict.rules(r) for b in batches for r in table.load([b])[0] if r["executed"]}
    return min(known) if known and (min(known) == 0 or len(known) > 1) else None


def by_one_rule(sides, rule):
    """The same runs for counting, all judged by these older rules, or as they are for None."""
    return sides if rule is None else {n: {i: verdict.by(r, rule) for i, r in s.items()} for n, s in sides.items()}


def runs(who, condition):
    """{index: record} of one controller of a finished batch under one condition. A job without a result counts as a failure. "set" in who: which requests, where the batch holds several sets,
    because their numbers are the same."""
    if who.get("waits") and not who.get("batch"):
        raise Waits(who["waits"])
    batch = who["batch"]
    if who.get("list", batch) != batch:
        raise SystemExit(f"This entry is to be {who['list']}, which was fixed before its results, and film/shots.json names {batch}. Another list would be a choice")
    left = table.unfinished([batch])
    if left:
        raise Waits(f"{batch} has {left} jobs that are not finished")
    if "commit" in who and not table_path(batch).is_file():
        raise Waits(f"{batch} has not run yet")
    if why := next(filter(None, map(shoot.later, table.lines(batch))), None):
        raise SystemExit(why)
    got = [r for r in table.load([batch])[0] if r["controller"] == who["controller"] and r["condition"]["name"] == condition
           and (fits_steps(who["steps"], r["options"]) if "steps" in who else r["options"] == who.get("options", {})) and who.get("set") in (None, r["request"]["set"])]
    if len(of := sorted({r["request"]["set"] for r in got})) > 1:
        raise SystemExit(f"{batch} holds the requests of {' and '.join(of)}, and their numbers are the same. Say which: \"set\" beside the batch in film/shots.json, or /{of[0]} behind a --run")
    if other := {(k, r[k]) for r in got for k in ("body", "hand", "commit") if k in who and r[k] != who[k]}:
        raise SystemExit(f"{batch} holds runs of another {', '.join(f'{k} ({v})' for k, v in sorted(other))} than film/shots.json asks for")
    if not got:
        raise Waits(f"{batch} has no runs of {who['controller']} with {who['steps'] if 'steps' in who else who.get('options')} under {condition}")
    if len({json.dumps(r["options"], sort_keys=True) for r in got}) > 1:
        raise SystemExit(f"{batch} holds several versions of {who['controller']} with {who['steps']}: the rule does not say which")
    return {r["request"]["index"]: r for r in got}


def leading(rs, moved=False):
    """The most common cause among the runs that missed the headline; of equals the one named first in rig/record.py. moved: only among those in which the robot moved, because a
    robot that found no way at all stands still."""
    n = Counter(r["cause"] for r in rs.values() if not r["delivered_with_touch"] and (not moved or r["executed"]))
    return max(n, key=lambda c: (n[c], -record.CAUSES.index(c)), default=None)


def common(clip):
    """[how many of the runs that missed the headline have the leading cause, how many missed it] when the rule of this clip asks for that cause, else None. When the rule asks for runs in
    which the robot moved, both numbers are of those, and a third one says how many missed it in all."""
    want = {n: z for n, z in clip.get("rule", {}).get("first_where", {}).items() if isinstance(z, dict) and z.get("cause") == "leading"}
    if len(want) != 1 or len(clip["of"]) != 1:
        return None
    rs, moved = runs(shots()["who"][clip["of"][0]], clip["condition"]), want[clip["of"][0]].get("executed") is True
    every = [r for r in rs.values() if not r["delivered_with_touch"]]
    missed = [r["cause"] for r in every if not moved or r["executed"]]
    return [missed.count(leading(rs, moved)), len(missed)] + [len(every)] * moved


def fits(r, want, top):
    """Does one run meet the conditions of a rule? "hit" and "unseen" name a part of the room."""
    m = r["metrics"]
    for key, value in want.items():
        if key == "hit":            # as score/verdict.py: a hit between two looks of the monitor is in no interference
            ok = value in (m.get("interference") or [x for z in verdict.hard_hits(r)[:1] for x in (z["part"], z["thing"])])
        elif key == "unseen":
            ok = value in (m.get("unseen") or ())
        elif key == "cause" and value == "leading":
            ok = r["cause"] == top
        elif key in ("executed", "delivered_with_touch", "delivered", "strict", "cause"):
            ok = r[key] == value
        else:
            raise ValueError(f"A rule cannot ask for {key}")
        if not ok:
            return False
    return True


def first_of(rule):
    """The first request of a task in the development set, of familiar rooms, of unfamiliar ones, or of either. It is known before anything has run."""
    return next(i for i, r in enumerate(sets.dev()) if r["task"] == rule["first_of"] and rule.get("familiar") in (None, sets.identity(sets.DEV, i)["familiar"]))


def choose(rule, sides):
    """Request indices the rule picks. sides: {name: {index: record}}, all of one condition."""
    first = next(iter(sides.values()))
    shared = [i for i in sorted(first) if all(i in s for s in sides.values())]
    if set(rule) <= {"first_of", "familiar"} and "first_of" in rule:
        if first_of(rule) not in shared:
            raise Waits(f"request {first_of(rule)} is not in the batch")
        return [first_of(rule)]
    if set(rule) <= {"first", "familiar"} and "first" in rule:
        lost = [i for i in range(rule["first"]) if i not in shared]
        if lost:
            raise Waits(f"requests {lost} are not in the batch")
        return [i for i in range(rule["first"]) if rule.get("familiar") in (None, first[i]["request"]["familiar"])]
    if set(rule) != {"first_where"}:
        raise ValueError(f"Unknown rule {rule}")
    want = dict(rule["first_where"])
    task = want.pop("task", None)
    if set(want) - set(sides):
        raise ValueError(f"The rule names {sorted(set(want) - set(sides))}, the clip shows {sorted(sides)}")
    top = {n: leading(s, want.get(n, {}).get("executed") is True) for n, s in sides.items()}
    found = [i for i in shared if task in (None, first[i]["request"]["task"]) and all(fits(sides[n][i], z, top[n]) for n, z in want.items())][:1]
    # one side may hold only a part of the set. A request that it lacks, and that fits as far as the others say, could be the first one
    lost = [i for i in sorted(set().union(*sides.values()) - {*shared}) if i < min(found, default=10**6) and task in (None, next(s[i] for s in sides.values() if i in s)["request"]["task"])
            and all(fits(sides[n][i], z, top[n]) for n, z in want.items() if i in sides[n])]
    if lost:
        raise Waits(f"request {lost[0]} may be the first that fits, and not every batch has it")
    return found


LIST = 30               # requests: what is run less often than this is a trial and no count


def lists_of(who):
    """Finished lists that hold runs of this very body, hand and controller, whoever made them and with whatever entry. The clips of an entry that is "unscored" are not true any more then."""
    from simq import store
    same = [who["batch"], who["controller"], who["body"], who["hand"]]
    rows = store.connect().execute("select batch, params from jobs where status = 'done' and batch != ? and json_extract(params, '$.controller') = ? and coalesce(json_extract(params, '$.body'), 'outboard155') = ? "
                                   "and json_extract(params, '$.hand') = ? and json_extract(params, '$.set') is not null", same).fetchall()
    n = Counter(b for b, _ in {(x["batch"], p["index"]) for x in rows for p in [json.loads(x["params"])] if table.options(p) == who["options"]})
    return sorted(b for b, k in n.items() if k >= LIST and not table.unfinished([b]))


def count(rs, first, task=None):
    """[delivered, of] over the first requests of the set, or over those of one task among them, by the headline."""
    part = [r for i, r in rs.items() if i < first and task in (None, r["request"]["task"])]
    return [sum(r["delivered_with_touch"] for r in part), len(part)]


def by_rooms(rs, first, task=None):
    """The same count apart: [[delivered, of] in familiar rooms, [delivered, of] in unfamiliar ones]"""
    return [count({i: r for i, r in rs.items() if r["request"]["familiar"] is kind}, first, task) for kind in (True, False)]


def apart(name, plan):
    """{who: every count that the cards of a clip give, told apart by rooms: dict(count, also, whole, beyond)}. A pick is never changed, so this is worked out when a clip is drawn, and film/check.py does it again.
    also: under the second condition. whole: over all requests, where a card has them because of an aside. beyond: dict(count, rooms) of the requests that the same list holds from other sets than the one that is counted, by the same
    controller on the same robot under the same errors; only for the robot as drawn, whose card has no checked claim that speaks of other requests"""
    clip, out = plan["clips"][name], {}
    by, first, task = rule(*sorted({plan["who"][n]["batch"] for n in clip["of"]})), clip["count_first"], clip.get("count_task")
    ruled = lambda who, condition: by_one_rule({"": runs(who, condition)}, by)[""]
    for n in clip["of"]:
        if n in clip.get("uncounted", ()):
            continue
        who = plan["who"][n]
        out[n] = dict(count=by_rooms(ruled(who, clip["condition"]), first, task))
        if other := clip.get("count_also"):
            out[n]["also"] = by_rooms(ruled(who, other), first, task)
            sets_ = {r["request"]["set"] for r in table.load([who["batch"]])[0]} - {who.get("set", plan["set"])}
            rest = {(s, i): r for s in sorted(sets_) for i, r in ruled(dict(who, set=s), clip["condition"]).items()}
            if rest:
                two = [[sum(r["delivered_with_touch"] for r in z), len(z)] for kind in (True, False) for z in [[r for r in rest.values() if r["request"]["familiar"] is kind]]]
                out[n]["beyond"] = dict(count=[sum(x) for x in zip(*two)], rooms=two)
        if who.get("aside"):
            out[n]["whole"] = by_rooms(ruled(who, clip["condition"]), 10**6)
    return out


def aside(who, condition):
    """The limit that a card names beside a count. "{gentle}" in it is worked out here and never typed in: how many of the delivered runs pressed no object on its support with more than
    verdict.PRESS_N. A batch from before that measure takes it from the batches "pressed", which made the very same runs once more: same request and options, same final state. Waits while
    the press of one delivered run is not known."""
    said = who.get("aside", "")
    if "{gentle}" not in said:
        return said
    good, press = {i: r for i, r in runs(who, condition).items() if r["delivered_with_touch"]}, {}
    for r in (r for b in who["pressed"] for r in table.load([b])[0] if r["controller"] == who["controller"] and r["condition"]["name"] == condition):
        i = r["request"]["index"]
        if i in good and verdict.knows_press(r) and all(r[k] == good[i][k] for k in ("options", "executed")) and r["request"]["set"] == good[i]["request"]["set"] and r["hashes"]["final"] == good[i]["hashes"]["final"]:
            press[i] = verdict.press_N(r)
    if lost := sorted({*good} - {*press}):
        raise Waits(f"{', '.join(who['pressed'])} do not say how hard the object was pressed in {len(lost)} of the {len(good)} delivered runs: requests {lost}")
    return said.format(gentle=sum(n <= verdict.PRESS_N for n in press.values()))


def answer(name, plan):
    """What the rule of a clip gives today. -> [[run, ...], ...], every run with its final state and its count"""
    clip = plan["clips"][name]
    sides = {n: runs(plan["who"][n], clip["condition"]) for n in clip["of"]}
    chosen = choose(clip["rule"], sides)
    if not chosen:
        raise Waits("no request fits the rule")
    for n in clip["of"]:
        if plan["who"][n].get("unscored") and (lists := lists_of(plan["who"][n])):
            raise SystemExit(f"{n} is called not scored yet, and {', '.join(lists)} has counted this body, hand and controller: give the count in film/shots.json and draw the clip again")
    batches = sorted({plan["who"][n]["batch"] for n in clip["of"]})
    by = rule(*batches)
    counted, beside = by_one_rule(sides, by), {}
    if other := clip.get("count_also"):         # the same requests by the same controller with other errors
        beside = {n: dict(also=dict(condition=other, count=count(s, clip["count_first"], clip.get("count_task")))) for n, s in by_one_rule({n: runs(plan["who"][n], other) for n in clip["of"]}, by).items()}
    ref = lambda n, i: dict(who=n, batch=plan["who"][n]["batch"], controller=plan["who"][n]["controller"], options=sides[n][i]["options"],
                            index=i, condition=clip["condition"], final=sides[n][i]["hashes"].get("final"), **{k: plan["who"][n][k] for k in ("set",) if k in plan["who"][n]},
                            **dict(count=[0, 0], uncounted=True, **{k: plan["who"][n][k] for k in ("unscored",) if k in plan["who"][n]}) if n in clip.get("uncounted", ()) else dict(count=count(counted[n], clip["count_first"], clip.get("count_task")), **{k: clip[k] for k in ("count_task",) if k in clip}, **beside.get(n, {})))
    return [[ref(n, i) for n in clip["of"]] for i in chosen]


def jobs(name, plan):
    """Parameters of bodies.trial:one for an entry that names its commit, and so for runs that nobody has made yet: one job for every request that a rule of its clips chooses. No result is
    needed for that."""
    who = plan["who"][name]
    if "commit" not in who:
        raise SystemExit(f"{name} names no commit, so its runs come from a list of the queue")
    wanted = {}
    for c in plan["clips"].values():
        if name in c["of"] and c["kind"] != "design":
            wanted.setdefault(first_of(c["rule"]), set()).add(c["condition"])
    options = dict(who["options"])
    planner, wrist = options.pop("planner", {}), options.pop("wrist", None)          # in a job both stand beside the options, see score.table.options
    return [dict(set=plan["set"], index=i, controller=who["controller"], conditions=sorted(z), body=who["body"], hand=who["hand"], contacts="all", planner=planner, options=options, **({"wrist": wrist} if wrist else {})) for i, z in sorted(wanted.items())]


def run(name, priority=None):
    """Put the runs of such an entry into the queue, in the commit that it names. The rule has to be committed, and a batch that has begun is not added to."""
    from simq import store
    plan = shots()
    fixed()
    who = plan["who"].get(name) or {}
    todo = jobs(name, plan)
    if store.connect().execute("select count(*) from jobs where batch = ?", [who["batch"]]).fetchone()[0]:
        raise SystemExit(f"{who['batch']} is in the queue already")
    shoot.submit(who["batch"], "bodies.trial:one", todo, f"runs for the clips of {name}: the rule is in film/shots.json", who["commit"], priority)


def make(name, plan=None):
    plan = plan or shots()
    clip = plan["clips"][name]
    if clip["kind"] == "arm":                   # package 4's own list and rule
        from . import mock
        return mock.choose(name)
    commit, date = fixed(name)
    chosen, batches = answer(name, plan), sorted({plan["who"][n]["batch"] for n in clip["of"]})
    source = lambda b: hashlib.sha256((table_path(b)).read_bytes()).hexdigest()
    return dict(clip=name, kind=clip["kind"], speed=clip.get("speed", 1), rule=clip["rule"], condition=clip["condition"], count_first=clip["count_first"], **{k: clip[k] for k in ("count_task",) if k in clip},
                rules_commit=commit, rules_date=date, rule_first={b: first for b, (_, first) in ages(date, batches).items()}, results={b: source(b) for b in batches},
                runs=chosen)


def table_path(batch):
    from simq import store
    return store.HOME / "results" / f"{batch}.jsonl"


def began(batch):
    """When the first run of a batch began, in seconds since 1970."""
    return min(x["ended"] - x["wall_s"] for x in table.lines(batch))


def ages(date, batches):
    """{batch: (when its first run began, whether the rule of this date was there before)}"""
    rule = datetime.datetime.fromisoformat(date)
    return {b: (datetime.datetime.fromtimestamp(t, rule.tzinfo).isoformat(timespec="seconds"), rule.timestamp() < t) for b, t in ((b, began(b)) for b in batches)}


def how(z):
    """How a pick chose its runs, for the note beside the clip: the rule, its commit, and whether it was there before the results. An older pick does not say
    that itself, so it is read from its batches."""
    seen = ages(z["rules_date"], z["results"])
    age = "; ".join(f"The rule is {'older' if first else 'younger'} than the runs of {b}: committed {z['rules_date']}, first run began {t}" for b, (t, first) in seen.items())
    return dict(rule=z["rule"], commit=z["rules_commit"], date=z["rules_date"], rule_first={b: first for b, (_, first) in seen.items()}, first_run={b: t for b, (t, _) in seen.items()}, age=age)


def suits(plan, name, batch):
    """Is this batch what the open entry asks for? -> what it holds, or SystemExit with the reason. Looks at what ran, never at who delivered."""
    who, tasks, needed = plan["who"][name], [r["task"] for r in sets.dev()], {}
    for c in plan["clips"].values():                        # what the clips count, and so every request that a rule can pick first
        if name in c["of"] and "condition" in c:            # one that is not counted needs its own run alone, and choose asks for that
            needed.setdefault(c["condition"], set()).update(i for i, task in enumerate(tasks[:c["count_first"]]) if name not in c.get("uncounted", ()) and c.get("count_task") in (None, task))
    if left := table.unfinished([batch]):
        raise SystemExit(f"{batch} has {left} jobs that are not finished")
    for condition in sorted(needed):
        try:
            got = runs(dict(who, batch=batch), condition)
        except Waits as why:
            raise SystemExit(str(why)) from None
        lost = [i for i in sorted(needed[condition]) if i not in got]
        if lost or {r["request"]["set"] for r in got.values()} != {sets.DEV}:
            raise SystemExit(f"{batch} is not all that the clips count of {sets.DEV} under {condition}: {len(lost)} of {len(needed[condition])} requests are missing")
        if any(not verdict.knows_hits(r) for r in got.values()):
            raise SystemExit(f"{batch} was scored by the old rule for hits. The clips of package 3 take a batch that the new scorer ran")
    return dict(who=name, batch=batch, controller=who["controller"], steps=[*words.switches(next(iter(got.values()))["options"])], commits=sorted({x["commit"] for x in table.lines(batch)}))


def fill(pairs):
    """Write the names of finished batches into the open fields of shots.json: ["all=NAME", "feel=NAME"]. A field that is filled stays as it is."""
    plan = shots()
    for pair in pairs:
        name, _, batch = pair.partition("=")
        who = plan["who"].get(name)
        if not batch or not who or "steps" not in who:
            raise SystemExit(f"{pair!r}: write WHO=BATCH, with WHO one of {', '.join(n for n, w in plan['who'].items() if 'steps' in w)}")
        if who.get("list", batch) != batch:
            raise SystemExit(f"{name} is to be {who['list']}, which was fixed before its results. Another list would be a choice")
        if who["batch"] not in (None, batch):
            raise SystemExit(f"{name} is {who['batch']} already. The first batch stays: another one after its results are known would be a choice")
        print(json.dumps(suits(plan, name, batch)))
        who["batch"] = batch
    SHOTS.write_text(json.dumps(plan, indent=1) + "\n")
    print("Commit film/shots.json, then: python -m film pick")


def keep(pick, folder=None):
    """Write a pick once. The commit may move on as long as the rule and its answer stay. What a batch is called is no part of a pick:
    film/draw.py reads the label from shots.json, so it can change when a batch has been checked."""
    folder = safe(folder or SIM / "picks")
    folder.mkdir(parents=True, exist_ok=True)
    path = safe(folder / f"{named(pick['clip'])}.json")
    if path.exists():
        old = json.loads(path.read_text())
        for r in (r for row in old["runs"] for r in row):
            r.pop("label", None)
        moved = [k for k in pick if k not in ("rules_commit", "rules_date", "rule_first") and old.get(k) != pick[k]]
        if moved:
            raise SystemExit(f"{path} was picked before with another {', '.join(moved)}. A pick is not changed; give the clip a new name in shots.json")
        return old
    path.write_text(json.dumps(pick, indent=1) + "\n")
    return pick


def picked(name):
    path = SIM / "picks" / f"{named(name)}.json"
    if not path.exists():
        raise SystemExit(f"Nothing picked for {name} yet: python -m film pick {name}")
    return json.loads(path.read_text())


def main(names):
    plan = shots()
    for name in names or plan["clips"]:
        if plan["clips"][name].get("kind") == "design":
            print(f"{name}: shows the model, so there is no run to pick")
            continue
        try:
            p = keep(make(name, plan))
        except Waits as why:
            print(f"{name}: waits, {why}")
            continue
        late = [b for b, first in how(p)["rule_first"].items() if not first]
        print(f"{name}: requests {[r[0]['index'] for r in p['runs']]}, rule of {p['rules_commit'][:9]} ({p['rules_date']})" + f", younger than the runs of {', '.join(late)}" * bool(late))
