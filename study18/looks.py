"""The pictures of the looks of sight: loader, scorer and the line to beat. Simulated, camera controller, used requests only (study18/lists.py). A look is found again in tenths of a second and without the simulator.

    python -m study18.looks collect BATCH ...        index.json and truth/truth.json from the finished lists
    python -m study18.looks count [find|check]       the counts of the present form of control/sight.py. This is the line to beat
    python -m study18.looks keep                     writes them to study18/present.json: {half: {title: [hands wrong, hands, believed looks wrong, believed looks]}}
    python -m study18.looks again [find|check]       the same, with every fit made anew from the frames (minutes)
    python -m study18.looks rates BATCH ...          the believed looks and moved hands of finished lists whose requests were not chosen for a bad look, from their records alone. For the size of things: r8-sight, p3r-joint

WHERE. work/study18-looks beside the worktrees, not in git: index.json, runs/ID.npz, programs/ID.pkl, and apart from them truth/truth.json. The loader opens the first three and nothing else. The true offsets, the name of the condition,
the kind of hand (gloss, thick, thin) and how the run ended stand in truth.json alone, and only ``score`` opens it. A form that is to be tried must not: ask the loader for runs, give ``play`` your form, and hand what comes out to ``score``.

    from study18 import looks
    out = {r.id: looks.play(r, form) for r in looks.load("find")}
    looks.score(out)

A FORM is a function form(look, goals, state) -> {hand: offset in m that it believes}: where the camera sees the hand less where the joints say it is. ``goals``: the corrections in force, {hand: m}, ``state``: a dict of its own that lasts for
the run. ``play`` does with it what Sight.before does: the first believed look at one hand of two holds for both, a later one takes the place of an earlier one. ``present`` is the form of today.

A LOOK has what control/sight.py gets, and no more: image (384 x 512, mm along the axis of the camera, 0 where nothing came), at (Reach or Enter), arms, plan, trim, shift and q (joints as planned, corrections, joints as sent), open, base,
read (what the encoders say), model (the robot and the believed room at the joints as sent: names, type, size, place and turn of every box), and the fits and notes that were made. look.cloud() are its points in the start frame of the base.
run.given() is (program, specification, kinematics) as the controller got them, run.world(look) the planner's model built anew.
settings["bulk"] is by how much the hand of the model is larger than the robot's own: the trial of a hand that isn't built as its model says. find() takes it. A form may hand it on to the shapes, but may not decide by it.

WHAT THE DATA CAN'T SAY.
  The frame at Enter was taken with the hand where the present form had put it. Another form would have put it a few mm elsewhere. The offset to be found is nearly the same there, the points are not.
  A form that turns down a look at Reach which the present one believed would look again at the next stop, if there is one. That frame doesn't exist. ``play`` counts such runs (again).
  How much of a correction the arm can make (share) is taken from the run as it was, 1 where no correction was in force.
  Nothing here says whether the run would have been delivered. 35 of the 39 requests on the simple robot were chosen for a refused look or a lost run: no count over them is a rate.

THE SCORE. For each hand that grips, at the first tick of the phase in which its jaws begin to close: the correction in force plus the true offset at that moment, the length in mm (off). True offset: where the hand is less where the sent
joints put it, in the terms of the first frame (plant/frames.py, true). It holds at the article: with a turned camera a hand that is nearer is seen less far off, and that part of the error is the camera's. WRONG: more than 4 mm. For a believed look: what was
found less what was true at that frame. A PERFECT LAST LOOK: the correction would be exactly the true offset at the last frame. What is wrong even then no form can mend at the stops of today, on what was run: 91 of 376 hands on the
simple robot, 37 of 202 on the drawn one (all six and all three conditions). In 13 and 7 of them the arm couldn't make the whole correction (share). In the others the offset itself changes after the last look: the hand goes on by 20 to 450 mm, and the
errors of the joints and their play show otherwise in another pose (sink, hand b, 9 mm; cup 7; mug 5; bin, spoon and block of the simple robot below 1. Middle of 6 to 42 hands). THE MOMENT: a hand that has just stopped is still up to a few mm behind.
Counted at the first tick of the phase after the grip instead, 190 of 376 and 106 of 202 become 190 and 95, so the picture doesn't hang on it. Height is what the option feel may still correct where it can touch the table, so sideways and height stand beside the length.
"""
from collections import defaultdict
import contextlib
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from control import sight

from . import lists
from .record import HOME

WRONG = 4.          # mm
ROBOTS = "simple", "drawn"


class Model:
    """What ``find`` wants of a model: names, and in place of m and v itself."""

    def __init__(self, names, type, size, xpos, xmat):
        self.names, self.type, self.size, self.xpos, self.xmat = names, type, size, xpos, xmat
        self.m = self.v = self
        self.index = {n: i for i, n in reversed(list(enumerate(names)))}

    def shapes(self, names):
        """[(type, place, turn, size)], as control.sight.shapes gives them"""
        return [(int(self.type[i]), self.xpos[i].copy(), self.xmat[i].reshape(3, 3).copy(), self.size[i].copy()) for i in (self.index.get(n) for n in names) if i is not None]


def find(cloud, model, tag, bulk=0.):
    """control.sight.find itself, on the model of a stored look or on a real one"""
    if not isinstance(model, Model):
        return sight.find(cloud, model, tag, bulk)
    with patch.object(sight, "shapes", lambda m, v, names: m.shapes(names)):
        return sight.find(cloud, model, tag, bulk)


class Look(SimpleNamespace):
    def cloud(self):
        from robot import home_view
        return home_view.calibration("right").cloud(self.image) + (self.base, 0., 0.)


class Run:
    """One run of one request. ``id`` says nothing about the condition."""

    def __init__(self, id, home=HOME):
        self.id, self.home = id, home
        with np.load(home / "runs" / f"{id}.npz") as f:
            z = json.loads(f["meta"].tobytes().decode())
            held = {k: f[k] for k in ("images", "xpos", "xmat", "type", "size")}
        self.names, self.settings, self.segments, self.phases = z.pop("names"), z.pop("settings"), z.pop("segments"), z.pop("phases")
        self.set, self.index, self.task, self.robot, self.body, self.hand, self.program = (z[k] for k in ("set", "index", "task", "robot", "body", "hand", "program"))
        self.looks = []
        for n, x in enumerate(z["looks"]):
            for part in (x, x["read"]):
                part.update({k: {h: np.array(v) for h, v in part[k].items()} for k in ("plan", "trim", "shift", "goals", "now", "q") if k in part})
            fits = {k: f and dict(f, offset=np.array(f["offset"])) for k, f in x.pop("fits").items()}
            self.looks.append(Look(**x, fits=fits, run=self, image=held["images"][n], model=Model(self.names, held["type"], held["size"], held["xpos"][n], held["xmat"][n]), settings=self.settings))

    def given(self):
        from score import inside
        return inside.unpack((self.home / "programs" / f"{self.program}.pkl").read_bytes())

    @contextlib.contextmanager
    def world(self):
        """The model of the planner, built anew from the program: call set() as control.sight.Sight.see does"""
        import bodies
        from fable.world import World
        with bodies.using(self.body, self.hand):
            yield World(self.given()[0].c)

    def grips(self):
        """{hand: name of the segment in which its jaws begin to close}"""
        return {k: next(s["name"] for s in self.segments if k in s["grip"]) for k in "ab" if any(k in s["grip"] for s in self.segments)}


def index(home=HOME):
    return json.loads((home / "index.json").read_text())


def load(half=None, robot=None, home=HOME):
    """Every run with a look, one after the other. ``half``: find or check, by the request."""
    for x in index(home):
        if x["looks"] and half in (None, x["half"]) and robot in (None, x["robot"]):
            yield Run(x["run"], home)


# --- forms ------------------------------------------------------------------------------------------------
def believed(look, k, f, goals):
    """The test of today: control.sight.Sight.see, on the settings of the run"""
    s = look.settings
    return f is not None and f["points"] >= s["points"] and f["rest"] <= s["rest"] and f["firm"] >= s["firm"] and np.linalg.norm(f["offset"]) <= s["most"] \
        and (k not in goals or np.linalg.norm(f["offset"] + goals[k][:3]) <= s["change"])


def present(look, goals, state, fits=None):
    if fits is None:
        cloud = look.cloud()
        fits = {k: find(cloud, look.model, k, look.settings["bulk"]) for k in look.arms}
    return {k: fits[k]["offset"] for k in look.arms if believed(look, k, fits[k], goals)}


def stored(look, goals, state):
    """The same, with the fits that the run made"""
    return present(look, goals, state, look.fits)


def play(run, form):
    """-> dict(goals: {hand: m, the correction in force at the grip}, found: what was believed at each look, again: a look at Reach was turned down that the present form had believed)"""
    goals, found, state, again = {}, [], {}, False
    for look in run.looks:
        out = {k: np.asarray(v, dtype=float) for k, v in form(look, {k: v.copy() for k, v in goals.items()}, state).items()}
        found.append(out)
        again |= look.at == "Reach" and not goals and not out and any(x["used"] for x in look.notes)
        if not goals and len(look.arms) == 2 and len(out) == 1:
            out = {k: v for v in out.values() for k in look.arms}
        goals.update({k: -v for k, v in out.items()})
    return dict(goals=goals, found=found, again=again)


# --- the score: the only place that reads what was true ---------------------------------------------------------
def truth(home=HOME):
    return json.loads((home / "truth" / "truth.json").read_text())


def errors(out, home=HOME):
    """({(run, hand): row} of the hands that grip, [row] of the believed looks). ``out``: {run id: what play gave}"""
    all_, hands, looks_ = truth(home), {}, []
    for id, z in out.items():
        run, t = Run(id, home), all_[id]
        what = dict(run=id, set=run.set, index=run.index, task=run.task, robot=run.robot, condition=t["condition"], variant=t["variant"], why=t["why"], ok=t["ok"])
        mine = {x["phase"]: x for x in reversed(run.phases)}
        for k, name in run.grips().items():
            there = next((x for x in t["true"]["phases"] if x["phase"] == name), None)
            if there is None or k not in run.looks[0].arms:             # the run ended before, or sight never cares for this hand
                continue
            now = mine[name]["now"].get(k) if name in mine else None
            true, goal = np.array(there["hands"][k]["true_mm"]), 1e3 * np.asarray(z["goals"].get(k, np.zeros(3)))[:3]
            share, seen = np.ones(3) if now is None else np.array(now[:3]), np.array(t["true"]["looks"][-1]["hands"][k]["true_mm"])
            rest = goal * share + true
            hands[id, k] = dict(what, hand=k, best=float(np.linalg.norm(true - share * seen)), off=float(np.linalg.norm(rest)), side=float(np.hypot(*rest[:2])), high=float(abs(rest[2])), was=float(np.linalg.norm(true)), moved=k in z["goals"], rest=rest)
        for look, there, found in zip(run.looks, t["true"]["looks"], z["found"]):
            for k, v in found.items():
                rest = 1e3 * v[:3] - there["hands"][k]["true_mm"]
                looks_.append(dict(what, hand=k, at=look.at, off=float(np.linalg.norm(rest)), rest=rest))
    return hands, looks_


def told(rows, looks_, title):
    if not rows and not looks_:
        return
    off = np.array([x["off"] for x in rows] or [np.nan])
    wrong, bad = sum(x["off"] > WRONG for x in rows), sum(x["off"] > WRONG for x in looks_)
    at = {a: [x for x in looks_ if x["at"] == a] for a in ("Reach", "Enter")}
    print(f"{title:46} hands that go in off by more than {WRONG:g} mm {wrong:3} of {len(rows):3}, without any look {sum(x['was'] > WRONG for x in rows):3}, with a perfect last one {sum(x['best'] > WRONG for x in rows):3}; middle {np.median(off):4.1f} (sideways {np.median([x['side'] for x in rows] or [np.nan]):4.1f}, height "
          f"{np.median([x['high'] for x in rows] or [np.nan]):4.1f}), nine in ten below {np.percentile(off, 90):4.1f}, most {off.max():4.1f} | believed looks off by more than {WRONG:g} mm {bad:3} of {len(looks_):3} ("
          + ", ".join(f"{a} {sum(x['off'] > WRONG for x in some)} of {len(some)}" for a, some in at.items()) + ")")


def score(out, home=HOME, quiet=False):
    """Prints the counts and gives them back: {title: (hands wrong, hands, believed looks wrong, believed looks)}"""
    hands, looks_ = errors(out, home)
    rows, counts = list(hands.values()), {}
    order = lambda names: sorted(names, key=lambda c: (lists.SIX.index(c) if c in lists.SIX else 9))

    def line(title, take):
        a, b = [x for x in rows if take(x)], [x for x in looks_ if take(x)]
        if a or b:
            counts[title] = sum(x["off"] > WRONG for x in a), len(a), sum(x["off"] > WRONG for x in b), len(b)
            if not quiet:
                told(a, b, title)
    for robot in ROBOTS:
        plain = lambda x, robot=robot: x["robot"] == robot and not x["variant"]
        line(f"{robot}, all", plain)
        line(f"{robot}, moved camera or no error", lambda x: plain(x) and not x["condition"].endswith("-turned"))
        line(f"{robot}, turned camera", lambda x: plain(x) and x["condition"].endswith("-turned"))
        for c in order({x["condition"] for x in rows if plain(x)}):
            line(f"{robot}, {c}", lambda x: plain(x) and x["condition"] == c)
        for k in "ab":
            line(f"{robot}, hand {k}", lambda x: plain(x) and x["hand"] == k)
    line("simple, requests not chosen for trouble", lambda x: x["robot"] == "simple" and not x["variant"] and x["why"] == "plain")
    for v in lists.VARIANTS:
        for c in order({x["condition"] for x in rows if x["variant"] == v}):
            line(f"simple, {v}, {c}", lambda x: x["variant"] == v and x["condition"] == c)
    if not quiet:
        print(f"{len(out)} runs of {len({(x['set'], x['index']) for x in rows})} requests; {sum(not any(r == id for r, _ in hands) for id in out)} runs ended before a hand gripped; in {sum(z['again'] for z in out.values())} runs this form turned "
              "down a look at Reach that the present one believes. Simulated, 22 N on round articles, 11 N on dishes, 16 N on bins, 20 N on cartons, nothing can break")
    return counts


# --- from the lists to the files --------------------------------------------------------------------------------
def rows(batch):
    """The last line of every job, read one by one"""
    from simq import store
    last = {}
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for x in map(json.loads, f):
            last[x["job"]] = x
    return list(last.values())


def collect(*batches, home=HOME):
    half, index_, true, lost = lists.halves(), [], {}, []
    for batch in batches:
        for x in rows(batch):
            p = x["params"]
            if x["status"] != "done":
                lost.append((p["set"], p["index"], x["status"]))
                continue
            for r in x["record"]["runs"]:
                z = r.get("study18")
                if z is None:
                    lost.append((p["set"], p["index"], r["condition"]["name"], r["refusal"] or r["cause"]))
                    continue
                if hashlib.sha256((home / "runs" / f"{z['run']}.npz").read_bytes()).hexdigest() != z["sha256"] or hashlib.sha256((home / "programs" / f"{z['program']}.pkl").read_bytes()).hexdigest() != z["given"]:
                    raise ValueError(f"The file of {p['set']} {p['index']} {r['condition']['name']} is not the one that the job wrote")
                if z["run"] in true:
                    raise ValueError(f"Two runs {z['run']}")
                index_.append(dict(run=z["run"], program=z["program"], set=p["set"], index=p["index"], task=r["request"]["task"], robot=z["keep"]["robot"], half=half[p["set"], p["index"]], looks=z["looks"]))
                true[z["run"]] = dict(condition=r["condition"]["name"], variant=z["keep"].get("variant"), draw=p.get("draw", 0), why=z["keep"]["why"], stored=z["keep"]["stored"], batch=batch, commit=x["commit"], ok=bool(r["delivered_with_touch"]),
                                      cause=r["cause"], final=r["hashes"].get("final"), true=z["true"])
    (home / "truth").mkdir(parents=True, exist_ok=True)
    (home / "index.json").write_text(json.dumps(sorted(index_, key=lambda x: x["run"]), indent=0))
    (home / "truth" / "truth.json").write_text(json.dumps(dict(sorted(true.items()))))
    print(f"{len(index_)} runs with {sum(x['looks'] for x in index_)} looks of {len({(x['set'], x['index']) for x in index_})} requests; without pictures: {lost or 'none'}")


def rates(*batches):
    """What the present form did in finished lists of round 8, whose requests a rule had drawn and not a bad look. From their records, without a frame: (believed looks wrong, believed looks, hands that sight moved and that are wrong at the last
    look, such hands, of them wrong without any look). By plant/strange8.py: the last look stands in for the grip."""
    from plant import strange8
    for batch in batches:
        counts, names = defaultdict(lambda: [0] * 5), set()
        for x in rows(batch):
            if x["status"] != "done" or not (x["params"].get("options") or {}).get("sight"):
                continue
            for r in x["record"]["runs"]:
                used, hands = [z["off"] for z in strange8.looks(r) if z["used"]], strange8.goes(r)
                if not strange8.looks(r):
                    continue
                names.add((x["params"]["set"], x["params"]["index"]))
                c = r["condition"]["name"]
                for title in (c, "turned camera" if c.endswith("-turned") else "moved camera or no error"):
                    for n, v in enumerate((sum(v > WRONG for v in used), len(used), sum(a > WRONG for a, _ in hands.values()), len(hands), sum(b > WRONG for _, b in hands.values()))):
                        counts[title][n] += v
        print(f"{batch}, {len(names)} requests with a look")
        for title, (bad, n, wrong, of, without) in counts.items():
            print(f"  {title}: believed looks off by more than {WRONG:g} mm {bad} of {n}; hands moved by sight and off by more than that at the last look {wrong} of {of}, without any look {without}")


if __name__ == "__main__":
    what, *more = sys.argv[1:] or ["help"]
    if what == "collect":
        collect(*more)
    elif what == "rates":
        rates(*more)
    elif what == "keep":
        kept = {half or "both": score({r.id: play(r, stored) for r in load(half)}, quiet=True) for half in ("find", "check", None)}
        (Path(__file__).parent / "present.json").write_text("{\n" + ",\n".join(f' "{half}": {{\n' + ",\n".join(f"  {json.dumps(title)}: {json.dumps([int(n) for n in v])}" for title, v in counts.items()) + "\n }" for half, counts in kept.items()) + "\n}\n")
    elif what in ("count", "again"):
        for half in more or ("find", "check", None):
            print(f"\n######## {half or 'both halves'}")
            score({r.id: play(r, stored if what == "count" else present) for r in load(half)})
    else:
        print(__doc__)
