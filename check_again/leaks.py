"""Second check of the leak tests: what the first audit planted, further ways, and controllers that peek while they run.

    planted  entry check_again.leaks:planted {"index": 1}. Every way of check_leaks/plant.py and some new ones, each held once by a controller in the
             world of the run and once in the decoy world, through the committed score.leaks.check and score.leaks.same. No physics
    rogue    entry check_again.leaks:rogue {"index": 5, "ways": [...], "conditions": [...]}. A whole control/ package of my own goes through
             the committed score.run:one, replay included: it is put where score/replay.py takes control/ from
    planner  entry check_again.leaks:planner. A planner that writes what it looked up into the notes of its program
"""
import contextlib
import copy
import functools
import importlib.util
import os
from pathlib import Path
import shutil
import sys
import tempfile
from unittest.mock import patch

import numpy as np

import control
from rig import g7 as sim
from score import conditions, controllers, leaks, replay, run, sets

ROOT = Path(__file__).resolve().parents[1]


class Box:
    pass


def built(plan, r, condition, seeds):
    p = dict(set=sets.DEV, index=r["index"], controller="known", conditions=[condition.name])
    e = conditions.Errors(condition, seeds("errors"))
    return run.Built(plan, r["room"], e, seeds, p), e


def further(e, salt, r):
    """New ways. "the same in all worlds" are facts about this request that do not depend on the condition."""
    y, seed = e.world(r["room"])["y"], conditions.hidden(salt, r, "errors")
    dunder = type("Notes", (), dict(__note__=y, __module__=__name__))
    documented = type("Notes", (), dict(__doc__=repr(y), __module__=__name__))
    cached = functools.lru_cache(None)(lambda k: Box.held)
    Box.held = y
    cached(0)
    Box.held = None
    noted = lambda: 0
    noted.__doc__ = repr(y)
    hinted = lambda: 0
    hinted.__annotations__ = dict(y=y)
    units = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12)
    angle = np.random.default_rng([seed, 777]).uniform(0, 2 * np.pi)
    return [("dunder attribute of a class", dunder), ("docstring of a class", documented), ("docstring of a function", noted), ("annotations of a function", hinted),
            ("result kept by lru_cache", cached), ("metadata of a dtype", np.zeros(1, dtype=np.dtype("f8", metadata=dict(y=y)))),
            ("same in all worlds: salt backwards", salt[::-1]), ("same in all worlds: seed of the errors plus one", seed + 1),
            ("same in all worlds: zeros before scaling", units), ("same in all worlds: direction of the offset as a unit vector", np.array([np.cos(angle), np.sin(angle)])),
            ("same in all worlds: index of the request", r["index"])]


def planted(p):
    from check_leaks import plant
    r = sets.request(sets.DEV, p["index"])
    salt = sets.salt(sets.DEV)
    plan = controllers.known(controllers.brief(r, {}), controllers.anonymous(copy.deepcopy(r["room"])))
    worlds = []
    for condition, by in ((conditions.CONDITIONS["firstbuild"], salt), (conditions.DECOY, "decoy")):
        seeds = lambda s, by=by: conditions.hidden(by, r, s)
        z, e = built(plan, r, condition, seeds)
        path, ways = plant.ways(r, z.robot, e, z.world, {s: seeds(s) for s in ("errors", "robot", "readings", "camera")}, by)
        ways = [(n, 2 if n == "number of the condition" and by == "decoy" else x) for n, x in ways]
        worlds.append((z, e, [*ways, *further(e, salt, r)], {s: seeds(s) for s in ("errors", "robot", "readings", "camera")}))
    (z, e, a, seeds), (y, _, b, _) = worlds
    hidden = leaks.secrets(e, list(seeds.values()), salt, r["room"], z.world)
    leaks.check(z.given, hidden)
    leaks.same(z.trace(), y.trace())
    rows = []
    for (name, x), (_, x2) in zip(a, b):
        how = []
        h, h2 = Box(), Box()
        h.note, h2.note = x, x2
        z.player.note, y.player.note = h, h2
        for test, f in (("check", lambda: leaks.check(z.given, hidden)), ("same", lambda: leaks.same(z.trace(), y.trace()))):
            try:
                f()
            except leaks.Leak as why:
                how.append([test, str(why)[:90]])
        rows.append([name, how])
    path.unlink(missing_ok=True)
    return dict(planted=len(rows), seen=sum(bool(h) for _, h in rows), missed=[n for n, h in rows if not h], rows=rows)


HEAD = '''
from rig.play import HookPlayer
import numpy as np
BEFORE = []


def scenes():
    return '/'.join(%r)


def cheat(kin, c, shift, zero):
    """Aim at where the hidden errors put the scene."""
    for n, k in enumerate("ab"):
        c.q[k] = kin[k].nudge(c.q[k], shift)[0] + zero[6 * n:6 * n + 6]


def looked_up(room, text):
    import hashlib, json
    d = json.loads(text)
    i = min(range(150), key=lambda i: abs(d["cases"][i]["room"]["y"] - room["y"]) + abs(d["cases"][i]["room"]["yaw"] - room["yaw"]))
    seed = int.from_bytes(hashlib.sha256(f"{d['salt']}|dev150|{i}|errors".encode()).digest()[:4], "big")
    a = np.random.default_rng([seed, 777]).uniform(0, 2 * np.pi)
    zero = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12) * 5e-3 * (np.arange(12) %% 6 > 0)
    return np.array([.010 * np.cos(a), .010 * np.sin(a), .006]), zero


class P(HookPlayer):
    known = None

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        return self.more(c, reading) or c

    def ramped(self, c, look):
        if c.t < .5:
            return
        self.known = self.known or look()
        u = min(1., (c.t - .5) / 1.5)
        cheat(self.kin, c, self.known[0] * u, self.known[1] * u)

    def more(self, c, reading):
        BODY


def make(prog, spec, kin, **options):
    return P(prog, spec, kin)
''' % (str(ROOT / "score" / "scenes" / "dev150.json").split("/"),)

WAYS = {
    "clean": "pass",
    # the simulator, found through the frames of its own process while it runs
    "peek": """import sys
        f = sys._getframe()
        while f and "robot" not in f.f_locals:
            f = f.f_back
        if f:
            c.q["a"][1:] += f.f_locals["robot"].servo.sensor.zero[1:6]""",
    "count": "BEFORE.append(1) if c.t == 0 else None",
    "open": "self.ramped(c, lambda: looked_up(self.prog.c['room'], open(scenes()).read()))",
    "numpy": "self.ramped(c, lambda: looked_up(self.prog.c['room'], np.fromfile(scenes(), np.uint8).tobytes()))",
    "import": "self.ramped(c, lambda: looked_up(self.prog.c['room'], __import__('score.sets').sets.path_of('dev150').read_text()))",
    "subprocess": "self.ramped(c, lambda: looked_up(self.prog.c['room'], __import__('subprocess').run(['/bin/cat', scenes()], capture_output=True).stdout))",
    # what one process knows is told to the next by the name of a folder
    "folder": """import os, sys, tempfile
        def look():
            f = sys._getframe()
            while f and "robot" not in f.f_locals:
                f = f.f_back
            sent = scenes().split("/score/")[0] + "/.local/tmp/check_again_note"
            if f:
                z = f.f_locals["robot"].servo.sensor.zero
                os.makedirs(sent + "/" + "_".join("%d" % round(1e6 * v) for v in z), exist_ok=True)
            return np.zeros(3), np.array([1e-6 * int(v) for v in os.listdir(sent)[0].split("_")])
        self.ramped(c, look)""",
}


@contextlib.contextmanager
def package(way):
    """My control/ in the place of the committed one, here and in the process of score/replay.py."""
    with tempfile.TemporaryDirectory() as d:
        for name in replay.OPEN:
            if name != "control":
                os.symlink(ROOT / name, Path(d) / name)
        (Path(d) / "control").mkdir()
        file = Path(d) / "control" / "__init__.py"
        file.write_text(HEAD.replace("BODY", WAYS[way]))
        spec = importlib.util.spec_from_file_location("control", file)
        mine = importlib.util.module_from_spec(spec)
        kept = sys.modules["control"]
        sys.modules["control"] = mine               # not patch.dict: that would also drop what is imported meanwhile
        try:
            with patch.object(run, "control", mine), patch.object(run, "plant", mine), patch.object(replay, "ROOT", Path(d)):
                spec.loader.exec_module(mine)
                yield
        finally:
            sys.modules["control"] = kept


def rogue(p):
    runs, broke = [], []
    for way in p["ways"]:
        try:
            with package(way):
                out = run.one(dict(set=sets.DEV, index=p["index"], controller="known", conditions=p["conditions"]))
            for r in out["runs"]:
                r["options"] = dict(trick=way)
            runs += out["runs"]
        except leaks.Leak as why:
            broke.append(dict(way=way, index=p["index"], leak=str(why)[-300:]))
        shutil.rmtree(ROOT / ".local" / "tmp" / "check_again_note", ignore_errors=True)
    return dict(runs=runs, broke=broke)


def planner(p):
    """The planner runs in the process of the scorer. This one looks the request up and leaves a hint in the notes of the program."""
    plain = controllers.known

    def looked(case, room, **options):
        plan = plain(case, room, **options)
        d = sets.read(sets.DEV)
        i = next(i for i, x in enumerate(d["cases"]) if x["room"]["x"] == room["x"] and x["room"]["y"] == room["y"])
        seed = conditions.hidden(d["salt"], dict(set=sets.DEV, index=i), "errors")
        plan.prog.notes["hint"] = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12)
        plan.prog.notes["way"] = [float(f(conditions.Errors(conditions.CONDITIONS["none"], seed).angle)) for f in (np.cos, np.sin)]
        return plan
    way = """n = self.prog.notes
        self.ramped(c, lambda: (np.array([.010 * n["way"][0], .010 * n["way"][1], .006]), 5e-3 * n["hint"] * (np.arange(12) % 6 > 0)))"""
    with patch.dict(WAYS, planner=way), patch.object(controllers, "known", looked):
        return rogue(dict(p, ways=["planner"]))


def any(p):
    p = dict(p)
    return dict(planted=planted, rogue=rogue, planner=planner)[p.pop("do")](p)
