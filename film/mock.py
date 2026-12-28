"""Clip 6: tries of the mock arm, package 4's simulated AM-ARM200 behind the program that will move the real one.

The list is film/clip6.json, written by python -m film list REHEARSALS FAULTS. Its rule stands in arm/collect.py since before any run of these batches had begun (arm/results/clip6.json
is the list of the first clips), that of the plate in film/shots.json; ``found`` applies it once more to the results and takes no other answer. Every replay runs the code of the commit of its record (film/replay.py, tried):

    a try on made-up time    is done again. Its final state and its whole log have to be those of the record, or there is no clip
    an injected fault        ran on the wall clock, so it can only be redrawn from its log. Every frame says so, with the largest difference up to the stop.
                             Whether it stopped as it should is worked out from what the log and the mock arm wrote down, see stopped. These notes of the mock arm lie beside
                             the log, and no record holds a hash of them, so the list does: a film is false when they change

One arm says little about the program, and a calibrated mock arm says little about the real one, so frames and card also give the present forecast for the real arm (arm/results/forecast.json): what the
same program does on possible arms with errors that nobody can know yet. A film whose program is not that of the forecast is not drawn, and film/check.py finds a finished one.

Every frame says MOCK ARM, so a try whose record or log says anything else gives no clip: logged looks each time a take is made, drawn or checked.

film/draw.py brings the layout, film/words.py speaks about the home robot only, and film/proof.py checks every sentence that is made here.
"""
import json
import subprocess

import mujoco as mj
import numpy as np

from rig import record
from score import table
from simq import store

from . import MUJOCO, REAL, ROOT, SIM, WORK, beside, clip, draw, match, named, pick, proof, safe, shoot, view
from .clip import AMBER, FPS, GREEN, GREY, INK, RED, TEAL, W, WHITE, put

LIST, RULE, FORECAST = ROOT / "film" / "clip6.json", "arm/collect.py", "arm/results/forecast.json"
PLATE = "The mock plate, by the rule of block and spoon: in the rehearsal batch the job of that object with the lowest seed, its first try. It stands in film/shots.json."
HIDDEN = ("The hidden arm of block, spoon and plate is the next one after the arms of the present forecast: the highest number in arm_seeds of arm/results/forecast.json plus one. All its errors and its servos are "
          "drawn by arm.predict.draw from the ranges of that forecast. It is calibrated by touches, and its first try with each object is shown, whatever comes of it.")
NOTES = ("events.jsonl", "truth.jsonl")         # what the mock arm writes beside the log of a fault: when it came, when the torque went, and where the object was
NEAR_MM, TOUCH_N = 20., 10.                     # arm/trial.py: how far off its goal an object may end, and the limit for feeling the table
WORST_MRAD, WORST_MM = 10., 2.                  # a log that is redrawn worse than this, up to the stop, gives no clip: the true one needed 6.1 mrad and 0.7 mm
FORMAT = "film-try/4"                           # of a take. An older one is made again
SLOW, SLOW_S = .1, .3                           # speed from the fault until this long after the torque went off
STEPS = {"approach": "move over the object", "reach": "lower the open jaw", "+feel table": "feel for the table", "back off": "lift the jaw off the table", "close": "close the jaw",
         "lift": "lift", "carry": "carry", "lower": "set it down", "open": "open the jaw", "leave": "take the jaw away", "home": "go back to the start"}
FAULTS = dict(thermal=("servo 3 reports 90 degrees C", "Servo 3 reported 90 degrees C"))        # what arm/mockbridge.py makes up. Another kind needs its words first
STOPS = dict(thermal=(dict(thermal=[3]), "overtemp", "servo 3 at 90 C"))        # what is put in, and the reason that the program has to give in its log
USUAL_READ_S = .018                             # arm/simbus.py: what one reading of all seven servos takes on a mock arm that nobody changed
LATE_S = .7                                     # arm/faults.py: a fault has to switch the torque off within this
OPTIONS = dict(feel="the jaw feels for the table before it grips")              # package 4's switches in words. Another one needs its words first
CARD_S = 13.                                    # an end card stays at most this long: it has more to say than those of the home robot
READ_S = 2.5                                    # a caption about a short moment stays this long
STIFF = 32.                                     # arm/predict.py: the gain that the factory sets, for the gain of a hidden arm in words
ABOVE = .7                                      # a push on the object comes from above when at least this part of it points down, 45 degrees
HANDLE = dict(spoon="o0")                       # the shape that is the handle of an object, arm/simbus.py
SOON_S = 1.                                     # a table that the program finds this soon after the slow descent began, without a touch: known, attempts.jsonl, package 4, commit 89fb315
FRICTION = "Friction in the joints looks like a touch when the slow descent begins, a known weakness of this step"
OLDER = "This mock arm has the older, simpler servos. The forecast for the real arm is made with servos after published measurements"
BIG, SMALL = (1290, 822), (590, 266)


# --- which tries ----------------------------------------------------------------------------------
def beside_log(log):
    """The hashes of the notes beside a log; None for one that is not there."""
    return {n: shoot.sha(path) if (path := shoot.Path(log).with_name(n)).is_file() else None for n in NOTES}


def short(log):
    """How film/clip6.json names a log: from the folder that holds the worktrees, not from the root of this laptop."""
    return str(shoot.Path(log).relative_to(WORK)) if shoot.Path(log).is_relative_to(WORK) else str(log)


def first_try(lines, thing):
    """The job of this object with the lowest seed. -> (its line, its entry in the list)"""
    x = min((x for x in lines if x["record"]["object"] == thing), key=lambda x: x["record"]["seed"])
    z, r = x["record"], x["record"]["runs"][0]
    return x, dict(z["first_try"], hidden_arm=z["seed"], worked=r["delivered"], cause=r["cause"], batch=x["batch"], commit=x["commit"], options=r["options"])


def jobs():
    """The rehearsal that HIDDEN asks for, as jobs for arm.run:milestone. The roll of the wrist, which no touch can show, goes into its zero error: arm/run.py would add it once more after the calibration."""
    from arm import predict, simbus, trial
    z = json.loads((ROOT / FORECAST).read_text())
    if z["code"] != trial.plays_hash() or z["status"] != "uncalibrated":
        raise SystemExit(f"{FORECAST} is not the forecast of the present program before the calibration: {z['code'][:8]}, {z['status']}")
    seed = max(z["arm_seeds"]) + 1
    drawn = predict.draw(z["ranges"], seed)
    condition = dict({k: v for k, v in drawn.items() if k not in ("name", "zero_mrad", "roll_mrad")}, zero=simbus.errors(drawn, seed)["zero"][:6])
    return [dict(object=o, seed=seed, condition=condition, arms=len(z["arm_seeds"])) for o in ("block", "spoon", "plate")]


def collect(rehearsals, faults):
    """Write the list for these finished batches, by package 4's rule. The first film that shows a list fixes it: commit it before you draw."""
    from arm import collect as package4
    for batch in (rehearsals, faults):
        if table.unfinished([batch]):
            raise SystemExit(f"{batch} is not finished")
    out = package4.clip6(rehearsals, faults)
    out["clips"]["6-mock-plate"] = first_try(table.lines(rehearsals), "plate")[1]
    for entry in out["clips"].values():
        if entry["final"] is None:
            entry["beside"] = beside_log(entry["log"])
        entry["log"] = short(entry["log"])
    out.update(plate=PLATE, forecast=FORECAST)
    safe(LIST).write_text(json.dumps(out, indent=1) + "\n")
    print(f"{LIST}: {', '.join(e['log'] for e in out['clips'].values())}\nCommit it, then: python -m film pick {' '.join(out['clips'])}")


def forecast(path, thing, r):
    """What the simulator expects of the real arm with this program, before anybody has calibrated it: tries on possible arms, each with errors drawn from what nobody can know yet
    (arm/predict.py). The card of one hidden arm, which was calibrated, has to say it. It has to be the forecast of the very program of this try, by its hash."""
    z = json.loads((ROOT / path).read_text())
    if z["code"] != r["hashes"]["code"]:
        raise SystemExit(f"{path} is the forecast of the arm's program {z['code'][:8]}, and this try was played by {r['hashes']['code'][:8]}: newer tries are needed")
    if z["status"] != "uncalibrated":
        raise SystemExit(f"{path} is {z['status']}: film/mock.py has words only for a forecast before the calibration")
    o = z["objects"][thing]
    return dict(file=path, code=z["code"], batches=z["batches"], arms=len(o["per_arm"]), worked=o["worked"], tries=o["of"], strict=o["without_touching_the_table"], unturned=o["worked_and_not_turned"])


def like_those(z, path):
    """Is this rehearsal the one that HIDDEN asks for, and so are its servos those of the forecast beside it? Else SystemExit. A count of an arm with the older, simpler servos (gain 0 in arm/simbus.py) next to
    a forecast that was made with measured ones would tell a stranger more than was tried."""
    from arm import simbus
    asked, ranges = next(x for x in jobs() if x["object"] == z["object"]), json.loads((ROOT / path).read_text())["ranges"]
    gears = {k: z["condition"].get(k, v) for k, v in simbus.GEARS.items()}
    if out := [f"{k} {v:g}" for k, v in gears.items() if not ranges[k][0] <= v <= ranges[k][1]]:
        raise SystemExit(f"Hidden arm {z['seed']} has servos that the forecast of {path} does not have: {', '.join(out)}. Its count can't stand beside that forecast: python -m film rehearse")
    if {k: z.get(k) for k in asked} != asked:
        raise SystemExit(f"The rule asks for hidden arm {asked['seed']} with the errors that python -m film rehearse gives, and this rehearsal is of arm {z['seed']}")


def found(name):
    """One clip of the list. -> (its entry, the record of the try, the count that the try belongs to). The rule is applied here a second time."""
    listed = json.loads(LIST.read_text())
    entry, what = dict(listed["clips"][name], log=str(WORK / listed["clips"][name]["log"])), pick.shots()["clips"][name]["rule"]["first_try"]
    lines = table.lines(entry["batch"])
    if table.unfinished([entry["batch"]]) or any(x["status"] != "done" for x in lines) or not lines:
        raise pick.Waits(f"{entry['batch']} is not finished")
    if what == "injected fault":
        from arm.faults import KINDS
        runs = [(x, r) for x in lines for r in x["record"]["runs"]]
        x, r = min(((x, r) for x, r in runs if r["metrics"]["fault"]["moment"] == "carrying"), key=lambda z: [*KINDS].index(z[1]["metrics"]["fault"]["kind"]))
        f = r["metrics"]["fault"]
        own = dict(f["film"], final=None, fault=f["kind"], moment=f["moment"], stopped_after_ms=f["to_stop_ms"], stop=r["metrics"]["stop"], ok=f["ok"])
        of = dict(ok=sum(r["metrics"]["fault"]["ok"] for _, r in runs), of=len(runs), kinds=len({r["metrics"]["fault"]["kind"] for _, r in runs}), moments=len({r["metrics"]["fault"]["moment"] for _, r in runs}))
    else:
        x, own = first_try(lines, what)
        z, r = x["record"], x["record"]["runs"][0]
        of = dict(worked=z["worked"], tries=z["tries"], strict=sum(k["strict"] for k in z["runs"]), expected_rate=z["expected_rate"], per_arm=z["per_arm"],
                  right=sum(k["record"]["within_15_points"] for k in lines), predictions=len(lines))
    own.update(batch=entry["batch"], commit=x["commit"], options=r["options"])
    if other := {z.get("source", "mock") for z in (listed, r)} - {"mock"}:
        raise SystemExit(f"{name}: {LIST.name} or the record says {', '.join(map(str, other))}, and this clip says MOCK ARM on every frame")
    if not entry.get("final") and {*(entry.get("beside") or {})} != {*NOTES}:
        raise SystemExit(f"{name}: {LIST.name} has no hashes of {' and '.join(NOTES)} beside the log. Write it again: python -m film list REHEARSALS FAULTS")
    own["log"] = str(WORK / own["log"])
    if own != (told := {k: v for k, v in entry.items() if k != "beside"}):        # logged looks after the notes
        raise SystemExit(f"{name}: the rule gives {short(own['log'])} of {own['batch']}, and {LIST.name} says {short(entry['log'])}, or they differ in {[k for k in {*own, *told} if own.get(k) != told.get(k)]}")
    if what != "injected fault":
        of["forecast"] = forecast(listed["forecast"], what, r)
        like_those(z, listed["forecast"])
    return entry, r, of


def rule(name):
    """-> (the rule in words, the commit that wrote it, its date): for the fault into package 4's code, for the tries, whose hidden arm film/shots.json names, into that file"""
    text = json.loads(LIST.read_text())["rule"]
    if name != "6-mock-fault":
        return f"{PLATE if name == '6-mock-plate' else text} {pick.shots()['clips'][name]['rule']['hidden_arm']}", *pick.fixed(name)
    said = subprocess.run(["git", "-C", str(ROOT), "log", "--reverse", "--format=%H %cI", "-S" + json.dumps(text)[1:-1], "--", RULE], capture_output=True, text=True).stdout.split()
    if not said:
        raise SystemExit(f"No commit has the rule of {LIST.name} in {RULE}")
    return text, said[0], said[1]


def choose(name):
    """A pick, as film/pick.py keeps it."""
    entry, r, _ = found(name)
    text, commit, date = rule(name)
    source = shoot.sha(pick.table_path(entry["batch"]))
    ref = dict(who="arm", batch=entry["batch"], index=r["request"]["index"], entry=entry)
    return dict(clip=name, kind="arm", speed=1, rule=text, rules_commit=commit, rules_date=date, rule_first={b: first for b, (_, first) in pick.ages(date, [entry["batch"]]).items()},
                results={entry["batch"]: source}, runs=[[ref]])


# --- the replay -----------------------------------------------------------------------------------
def folder(name, entry):
    return SIM / "takes" / named(entry["batch"]) / named(name)


def logged(p):
    """The rows of the log of a try, or Differs: when it is not the log of the record, when the notes of the mock arm beside a fault's log are not those of the list, or when record
    or log do not say that they are of the mock arm."""
    entry, log = p["entry"], shoot.Path(p["entry"]["log"])
    if not log.is_file():
        raise shoot.Differs(f"{log} is gone")
    if shoot.sha(log) != entry["sha256"]:
        raise shoot.Differs(f"{log} is not the log of the record any more")
    if entry["final"] is None and (lost := [n for n, digest in beside_log(log).items() if digest is None or digest != (entry.get("beside") or {}).get(n)]):
        raise shoot.Differs(f"{' and '.join(lost)} beside {log} {'are' if len(lost) > 1 else 'is'} missing or not what the list was made from")
    rows = record.read_stream(log)
    if other := [f"the {what} says {z.get('source')!r}" for what, z in (("record", p["record"]), ("log", rows[0])) if z.get("source") != "mock"]:
        raise shoot.Differs(f"{p['clip']} says MOCK ARM on every frame, but {' and '.join(other)}: no clip")
    if rows[0]["commit"] != p["commit"]:
        raise shoot.Differs(f"{log} was written by the code of {rows[0]['commit'][:9]}, and the record is of {p['commit'][:9]}")
    return rows


def stale(take, p):
    """Why the take of a clip can't be drawn, although it is of the right record; [] when it can. shoot makes a take again for every reason that draw gives, so
    neither sends anybody back to the other."""
    if take.get("format") != FORMAT:
        return ["an older version of the tool made it"]
    if take["record"]["metrics"].get("outcome") == "missed" and "jaw" not in take["about"]:
        return ["it does not know what the jaw did to the object that it missed"]
    return [f"the list has another {k} now" for k in sorted({*p["entry"], *take["entry"]}) if take["entry"].get(k) != p["entry"].get(k)] + [f"the count of the batch is {p['of']} now, not {take['of']}"] * (take["of"] != p["of"])


def kept(p):
    """Is there a take of this clip already that can be drawn as it is? A take of another record is never replaced without somebody looking at it."""
    out = shoot.Path(p["out"])
    if not (out / "take.json").exists():
        return False
    take = json.loads((out / "take.json").read_text())
    if take["record"] != p["record"]:
        raise shoot.Differs(ANOTHER.format(out))
    return not stale(take, p) and all((out / f).is_file() and shoot.sha(out / f) == digest for f, digest in take["files"].items())


ANOTHER = "{} holds a take of another record. Move that folder away by hand, then run python -m film shoot again"


def order(name):
    """The parameters of a queue job for one clip."""
    entry, r, of = found(name)
    if [entry] != [z["entry"] for row in pick.picked(name)["runs"] for z in row]:
        raise SystemExit(f"{name} was picked from another list")
    return dict(clip=name, entry=entry, record=r, of=of, commit=entry["commit"], root=str(store.export(entry["commit"])), out=str(folder(name, entry)))


def compare(p, said):
    """What a replay has other than the record, and how many values were compared. A redrawn log is held against its own limits."""
    z, r = said["replay"], p["record"]
    if p["entry"]["final"]:
        old = dict({k: r["metrics"][k] for k in z["numbers"]}, final=r["hashes"]["final"], listed=p["entry"]["final"], worked=r["delivered"], stop=r["metrics"]["stop"], outcome=r["metrics"]["outcome"], log=True)
        new = dict(z["numbers"], final=z["final"], listed=z["final"], worked=z["worked"], stop=z["stop"], outcome=z["outcome"], log=z["log"]["same"])
        return [k for k in old if old[k] != new[k]], len(old) + z["log"]["rows"]
    b, f = said["about"]["bridge"], r["metrics"]["fault"]
    off = dict(joints=z["worst_mrad"] > WORST_MRAD, object=b["held_mm"] > WORST_MM, torque_off=abs(1e3 * (b["torque_off"] - b["injected"]) + f["applied_ms"] - f["to_torque_off_ms"]) > .2, worked=z["worked"] != r["delivered"])
    return [k for k, bad in off.items() if bad], z["readings"]


def job(p):
    """simq entry. Leaves the take in p["out"], or raises film.shoot.Differs and leaves nothing."""
    out, entry = safe(p["out"]), p["entry"]
    shoot.only_a_take(out)
    rows = logged(p)
    if not kept(p):
        with shoot.placed(out) as tmp:
            said = shoot.replay("tried", dict(root=p["root"], clip=entry), tmp)
            logged(p)                           # nobody changed them meanwhile
            wrong, n = compare(p, said)
            if wrong:
                raise shoot.Differs(f"The replay of {p['clip']} at {p['commit'][:9]} differs from the record in {shoot.listed(wrong)}: no take is kept")
            take = dict(format=FORMAT, simulated=True, clip=p["clip"], entry=entry, commit=p["commit"], mujoco=MUJOCO, same_final_state=True if entry["final"] else None, compared=dict(values=n), **said,
                        log={k: rows[0][k] for k in ("source", "controller")}, ends=[x for x in rows if x["kind"] in ("event", "end")], test=rows[0]["test"], marks=[(x["name"], x["t"]) for x in rows if x["kind"] == "mark"], record=p["record"], of=p["of"], files={f: shoot.sha(tmp / f) for f in ("model.mjb", "take.npz")})
            (tmp / "take.json").write_text(json.dumps(take, indent=1))
    take = json.loads((out / "take.json").read_text())
    return dict(out=str(out), final=entry["final"], **{k: take[k] for k in ("same_final_state", "compared", "replay", "about")})


class Take(draw.Take):
    """A take of the mock arm: its model in colours, its positions, and what is said about it."""

    def __init__(self, folder):
        dict.__init__(self, json.loads((folder / "take.json").read_text()) if (folder / "take.json").exists() else {})
        if self.get("format") != FORMAT or {self["record"]["source"], self["log"]["source"]} != {"mock"} or self["mujoco"] != MUJOCO or mj.__version__ != MUJOCO or (self["same_final_state"] is not True if self["entry"]["final"] else "bridge" not in self["about"]):
            raise SystemExit(f"{folder} is not a compared replay of a try of the mock arm. Make it: python -m film shoot {folder.name}")
        self.load(folder)
        beside.paint(self.m)
        self.m.vis.headlight.ambient[:], self.m.vis.headlight.diffuse[:], self.m.vis.headlight.specular[:] = .38, .35, .1
        self.marked = []                        # no red rings: nothing goes wrong here that is not told in words
        self.thing = [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == self.m.body("object").id]
        self.robot = [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] and g not in self.thing]
        self.said = said(self)

    def corners(self, t, geoms):
        """The corners of the boxes around these parts, (8 n, 3)"""
        v, eight = self.at(t), np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
        return np.concatenate([v.geom_xpos[g] + (self.m.geom_aabb[g, :3] + eight * self.m.geom_aabb[g, 3:]) @ v.geom_xmat[g].reshape(3, 3).T for g in geoms])


# --- words ----------------------------------------------------------------------------------------
def errors(e):
    """What is wrong with the hidden arm and its scene: known to the viewer, not to the arm's program."""
    degrees = lambda x: f"{np.degrees(x):.1f} degrees"
    aside, joints = 1e3 * float(np.hypot(e["dx"], e["dy"])), max(map(abs, e["zero"][:6]))
    out = [f"object {aside:.1f} mm beside its place"] * bool(aside) + [f"table {1e3 * abs(e['raise_m']):.1f} mm {'higher' if e['raise_m'] > 0 else 'lower'}"] * bool(e["raise_m"])
    out += [f"joints read up to {degrees(joints)} wrong after the calibration"] * bool(joints) + [f"jaw {degrees(abs(e['zero'][6]))}"] * bool(e["zero"][6]) + [f"slack {degrees(e['play'])}"] * bool(e["play"])
    out += [f"grip friction at {100 * e['mu']:.0f}%"] * (e["mu"] != 1) + [f"joint friction at {100 * e['friction']:.0f}%"] * (e["friction"] != 1) + [f"servos {1e3 * e['delay']:.0f} ms late"] * bool(e["delay"])
    out += [f"servo stiffness {100 * e['gears']['gain'] / STIFF:.0f}%"] * bool(e["gears"]["gain"])
    out += [f"load readings noisy by {100 * e['noise']:.1f}%"] * bool(e["noise"])
    return out + [f"one look at all servos takes {1e3 * e['read']:.0f} ms"] * (abs(e.get("read", USUAL_READ_S) - USUAL_READ_S) > 1e-9)


def servos(e):
    """Which servos the hidden arm has, for every end card: nobody may take the older, simpler ones for those of the forecast."""
    g = e["gears"]
    return f"Its servos follow published measurements: {100 * g['gain'] / STIFF:.0f}% as stiff as set in the factory, {np.degrees(1e-3 * g['gear_mrad']):.1f} degrees of play and {100 * g['gear_load']:.0f}% of the load as friction in the gears, at most {g['big_Nm']:.1f} N m from the large ones" if g["gain"] else OLDER


def controller(r):
    """The program that moved the arm, and what was switched on in it."""
    on = {k: v for k, v in r["options"].items() if v}
    if unknown := [k for k, v in on.items() if v is not True or k not in OPTIONS]:
        raise SystemExit(f"film/mock.py has no words for the option {', '.join(unknown)}")
    return f"Controller {r['controller']}, " + ("; ".join(f"option {k}: {OPTIONS[k]}" for k in on) or "no options")


def stopped(take):
    """Did the arm stop on its fault as it should? By what was written down while it happened, never by the record's own "ok": the mock arm noted when the fault was put
    in, when the torque went off and whether anything came after it, and the program's log says where it was and why it stopped. True only if the right fault came while the
    arm carried, the program gave that very reason, the torque was off soon after it and stayed off, and no goal was sent any more."""
    b, (fault, reason, detail) = take["about"]["bridge"], STOPS[take["entry"]["fault"]]
    say = next((x for x in take["ends"] if x["kind"] == "event" and x["name"] == "stop"), {})
    during = next((n for n, t in reversed(take["marks"]) if t <= b["injected"]), None)
    put_in = [e["t"] for e in b["events"] if e["event"] == "fault" and e["faults"] == fault]
    on_again = [e for e in b["events"] if e["event"] == "torque" and e["on"] and e["t"] > b["torque_off"]]
    return put_in[:1] == [b["injected"]] and during == "carry" and (say.get("reason"), say.get("detail"), say.get("torque_cut"), take["ends"][-1].get("stop")) == (reason, detail, True, reason) \
        and 0. <= b["torque_off"] - b["injected"] <= LATE_S and not on_again and not b["writes_after"]


def still_no_arm():
    """Has any real arm moved? By the logs of real tries and the films of them, on the day of the drawing."""
    known, _, damaged = match.trials(match.folders())
    films = REAL.is_dir() and any(REAL.iterdir())
    return "This is not the real arm" if known or damaged or films else "No real arm has moved yet"


def percent(share):
    """Never 100% or 0% for what is a little less or more"""
    return next(f"{text}%" for n in range(9) if float(text := f"{100 * share:.{n}f}") not in (0, 100) or share in (0, 1))


def bump(table):
    """When the hand met the table by accident: the first look of the contact with the highest force. None when there was none, or when it is the end of a touch that was meant."""
    late = [k for k, (_, _, meant) in enumerate(table) if not meant]
    k = max(late, key=lambda k: table[k][1], default=None)
    while k and table[k][0] - table[k - 1][0] < .051:
        k -= 1
        if table[k][2]:
            return None
    return None if k is None else table[k][0]


def pressed(take):
    """What a finger did from above to the object that the jaw missed, while the jaw closed: (s when it began, the highest force in N, on what), or None"""
    when, thing = dict((n, t) for n, t in take["marks"]), take["test"]["object"]
    pushes = [x for x in take["about"].get("jaw", ()) if when["close"] <= x["start"] < when["home"] and x["down"] >= ABOVE]
    top = max(pushes, key=lambda x: x["peak_N"], default=None)
    return top and (pushes[0]["start"], top["peak_N"], "handle" if top["on"] == HANDLE.get(thing) else thing)


def said(take):
    """All that a clip says about its try, by where it stands."""
    r, e, m, of, thing, back = take["record"], take["entry"], take["record"]["metrics"], take["of"], take["test"]["object"], take["test"]["pick"] == take["test"]["goal"]
    out = dict(arm="AM-ARM200 model with the stock hinge jaw", controller=controller(r), errors=errors(e["scene"]["errors"]), servos=servos(e["scene"]["errors"]), steps=[(t, STEPS.get(n, n)) for n, t in take["marks"]], end=still_no_arm(), told=[])
    if e["final"]:
        out.update(title=f"A small arm lifts a {thing} and sets it back" if back else f"A small arm moves a {thing} to the green ring", verdict="WORKED" if r["delivered"] else "DID NOT WORK",
                   asked=f"The {thing} has to stand again in the green ring where it stood before, at most {NEAR_MM:.0f} mm off its middle, and the jaw has to let go." if back else
                   f"The {thing} has to end on the green ring as it lay or stood before, at most {NEAR_MM:.0f} mm off its middle, and the jaw has to let go.",
                   prediction=f"{percent(of['expected_rate'])} of the tries work", count=f"{of['worked']} of {of['tries']} tries worked, {of['strict']} of {of['tries']} without touching the table by accident",
                   source=f"Batch {e['batch']}, hidden arm {e['hidden_arm']}, try {r['request']['index'] + 1} of {of['tries']}, commit {e['commit'][:9]}. A replay in MuJoCo {MUJOCO} that ends in the same state and "
                          f"writes the same log as the recorded try. {of['right']} of the {of['predictions']} predictions of this batch came within 15 points")
        out["reason"] = [f"The {thing} was lifted {m['lift_mm']:.1f} mm and ended {m['off_mm']:.1f} mm from the middle of its goal, {NEAR_MM:.0f} mm is allowed"]
        if m["touch_N"]:
            first = next(t for t, _, meant in take["about"]["table"] if meant)         # when they met, not when the step began
            out["told"].append((first, max(first + READ_S, max(t for t, _, meant in take["about"]["table"] if meant)), f"The jaw touches the table, to feel where it is: up to {m['touch_N']:.1f} N, {TOUCH_N:.0f} N is allowed", False))
            out["reason"].append(f"The jaw felt for the table with up to {m['touch_N']:.1f} N, {TOUCH_N:.0f} N is allowed")
        when = dict((n, t) for n, t in take["marks"])
        if m.get("felt_mm") is not None and not m["touch_N"]:                          # the loads looked like a table that the jaw had not reached
            out["told"].append((when["back off"], when["back off"] + READ_S, "The program believes that the jaw stands on the table. It has not touched it", True))
            out["reason"].append(f"The program took the table for {abs(m['felt_mm']):.1f} mm {'higher' if m['felt_mm'] > 0 else 'lower'} than planned, although the jaw had not touched it")
            out["reason"] += [FRICTION] * (when["back off"] - when["+feel table"] <= SOON_S)
        if m["outcome"] == "missed":
            if push := pressed(take):
                out["told"].append((push[0], push[0] + READ_S, f"One finger presses on the {push[2]} from above while the jaw closes: up to {push[1]:.1f} N", True))
                out["reason"].append(f"While the jaw closed, one finger pressed on the {push[2]} from above, with up to {push[1]:.1f} N")
            out["told"].append((when["home"], when["home"] + READ_S, "The jaw closed on nothing", True))
            out["reason"].append("The jaw closed on nothing")
        if m["table_N"]:
            tail = all(on or n and take["about"]["table"][n - 1][2] and t - take["about"]["table"][n - 1][0] < .051 for n, (t, _, on) in enumerate(take["about"]["table"]))
            out["reason"].append(f"That touch ended a moment too late: its last {m['table_N']:.1f} N count as an accident, and the strict score allows none" if tail else f"The hand also touched the table by accident, with {m['table_N']:.1f} N")
            if (at := bump(take["about"]["table"])) is not None:
                out["told"].append((at, at + READ_S, f"The hand touches the table by accident: up to {m['table_N']:.1f} N", True))
        out["told"].sort()
        out["told"] = [(a, min(b, after), *more) for (a, b, *more), after in zip(out["told"], [x[0] for x in out["told"][1:]] + [np.inf])]          # a caption goes when the next one comes
        if thing == "plate" and r["delivered"] and not m["unturned"]:
            out["reason"].append(f"It also turned by {abs(m['rolled_deg']):.0f} degrees about its own axis. That counts as standing. By the older rule this try did not work")
        if not r["delivered"]:
            out["reason"].append(f"Cause in the record: {r['cause']}")
        w = of["forecast"]
        out.update(others=f"{w['worked']} of {w['tries']} tries, {w['unturned']} by the older rule" if w["unturned"] != w["worked"] else f"{w['worked']} of {w['tries']} tries work, on {w['arms']} possible arms",
                   wider=[f"The forecast for the real arm, before it is calibrated: {w['worked']} of {w['tries']} tries with the {thing} work, on {w['arms']} possible arms with errors that nobody can know yet"])
        out["wider"] += [f"By the older rule, in which a plate must not turn about its own axis, it is {w['unturned']}"] * (w["unturned"] != w["worked"]) + [f"Without touching the table by accident it is {w['strict']}"] * (w["strict"] != w["worked"])
        out["source"] += f". Forecast: {w['file']}, batch {', '.join(w['batches'])}, program {w['code'][:8]}"
        out["counted"] = [f"This hidden mock arm, drawn like those of the forecast, worked in {of['worked']} of {of['tries']} tries with the {thing}, in {of['strict']} of them without touching the table by accident",
                          f"After its calibration and before its first try the simulator had predicted {percent(of['expected_rate'])}, from {sum(of['per_arm'])} of {of['tries'] * len(of['per_arm'])} tries of {len(of['per_arm'])} possible arms"]
        return out
    f, b, z = m["fault"], take["about"]["bridge"], take["replay"]
    now, was = FAULTS[e["fault"]]
    late, joint = f"{f['to_torque_off_ms']:.1f} ms", f"{np.degrees(1e-3 * z['worst_mrad']):.2f} degrees"
    out.update(title=f"A fault while a small arm carries a {thing}", verdict="STOPPED AS IT SHOULD" if stopped(take) else "DID NOT STOP AS IT SHOULD", asked=f"While the arm carries the {thing}, a fault is put in: {now}.",
               fault=f"{e['fault']}: {now}", injected=f"put in at {b['injected']:.2f} s", torque_off=f"torque off at {b['torque_off']:.2f} s", redrawn=f"Not bit-equal: the run went by the wall clock. No joint is more than {joint} off up to the stop",
               count=f"{of['ok']} of {of['of']} faults stopped the arm as they should",
               told=[(b["injected"], b["torque_off"], f"The fault: {now}", True), (b["torque_off"], np.inf, f"Torque is off, {late} after the fault. The arm has no brakes: it falls", True)],
               reason=[f"{was} at {b['injected']:.2f} s, a fault that was put in on purpose", f"The program stopped, and torque was off {late} later, at {b['torque_off']:.2f} s", f"The arm has no brakes, so it fell, and the {thing} fell {b['drop_mm']:.0f} mm"],
               counted=[f"{of['ok']} of {of['of']} faults of this list stopped the mock arm as they should: {of['kinds']} kinds, each at {of['moments']} moments"],
               source=f"Batch {e['batch']}, commit {e['commit'][:9]}, MuJoCo {MUJOCO}. The run went by the wall clock and is redrawn from its log, so it can't be bit-equal. Largest difference up to the stop: {joint} "
                      f"({z['worst_mrad']:.1f} mrad) in a joint, {b['held_mm']:.1f} mm for the {thing}. The log ends at the stop: the fall is simulated again, up to {b['fell_mm']:.1f} mm off")
    return out


# --- cameras --------------------------------------------------------------------------------------
FIRST = (60, -26)                               # from the front and the side, over the object towards the arm


def edges(take):
    """Points on the four edges of the table, [(13, 3)]"""
    g = take.m.geom("table").id
    (x, y, z), (a, b, c) = take.at(0.).geom_xpos[g], take.m.geom_size[g]
    s = np.linspace(-1, 1, 13)[:, None]
    return [np.array([x, y, z + c]) + np.hstack([s * a, k * b + 0. * s, 0. * s]) for k in (-1, 1)] + [np.array([x, y, z + c]) + np.hstack([k * a + 0. * s, s * b, 0. * s]) for k in (-1, 1)]


def edge(take, cam, size):
    """Is an edge of the table in the picture: three points in a row that nothing hides?"""
    frm, v, who = view.eye(cam.lookat, cam.distance, (cam.azimuth, cam.elevation)), take.at(0.), np.zeros(1, dtype=np.int32)

    def free(p):
        spot, ray = view.project(p, cam, *size), p - frm
        return spot is not None and all(.03 * n <= x <= .97 * n for x, n in zip(spot, size)) and mj.mj_ray(take.m, v, frm, ray, None, 1, -1, who) >= 1. - .01 / np.linalg.norm(ray)
    return any(all(row[k:k + 3]) for row in ([free(p) for p in line] for line in edges(take)) for k in range(11))


def share(take, looks, at, distance, direction):
    """As view.seen, for the arm: the part of the points that can be seen, half of a point of the object that the hand covers. at: None for the camera that goes with the object"""
    score, last, who = 0., None, np.zeros(1, dtype=np.int32)
    for t, p, what in looks:
        if t != last:
            v, last = take.at(t), t
            frm = view.eye(at if at is not None else v.body("object").xpos, distance, direction)
        ray = p - frm
        far, g = mj.mj_ray(take.m, v, frm, ray, None, 1, -1, who), int(who[0])
        mine = g in take.thing if what == "article" else g in take.robot and what == "arm"
        score += 1. if g < 0 or far >= 1. - .012 / np.linalg.norm(ray) or mine else .5 if g in take.robot else .7 if g in take.thing else 0.
    return score / len(looks)


def cameras(take):
    """Both by the rule of film/view.py, never by looks. The large picture stands still and holds the whole arm, the object, the goal and an edge of the table at all times. The small one goes with the object."""
    start = next(t for n, t in take["marks"] if n == "close")
    jaws, ring = [g for g in take.robot if take.m.body(take.m.geom_bodyid[g]).name in ("Fixed_Jaw", "Moving_Jaw")], np.array(take["about"]["goal"]) + .045 * np.array([[1., 0., .1], [0., 1., .1], [-1., 0., .1], [0., -1., .1]])
    looks, near, all_ = [], [], [ring]
    for t in (*np.linspace(0., take.end, 14), take.end, take.end):
        looks += [(t, p, "article") for p in take.corners(t, take.thing[:1])] + [(t, p, "goal") for p in ring] + [(t, take.at(t).geom_xpos[g].copy(), "arm") for g in take.robot]
        all_.append(take.corners(t, take.robot + take.thing))
    for t in (start, *np.linspace(start, take.end, 12)):
        near += [(t, p, "article") for p in take.corners(t, take.thing[:1])] + [(t, p, "tip") for g in jaws[-1:] + jaws[1:2] for p in take.corners(t, [g])]
    big = view.best_of([take], [(looks, np.concatenate(all_))], FIRST, BIG[0] / BIG[1], .7, fits=lambda cam: edge(take, cam, BIG), share=share)
    if not big:
        raise SystemExit("No camera shows the whole arm, the object, the goal and an edge of the table")
    box = .065 * np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
    return big, view.best_of([take], [(near, box)], FIRST, SMALL[0] / SMALL[1], .2, share=lambda z, k, at, distance, direction: share(z, k, None, distance, direction))


class Eye(draw.Eye):
    """A camera on the arm. follow: it goes with the object, always from the same side"""

    def __init__(self, take, cam, size, follow=False):
        super().__init__(take, cam, *size)
        self.follow = follow

    def dress(self, scene):
        super().dress(scene)
        light = scene.lights[scene.nlight]      # package 4's models have none, and without a shadow nobody sees how high the object is
        light.pos[:], light.dir[:], light.type, light.castshadow = (.25, -.55, 1.6), (-.15, .14, -.98), mj.mjtLightType.mjLIGHT_DIRECTIONAL, 1
        light.ambient[:], light.diffuse[:], light.specular[:], light.headlight = 0., .5, .1, 0
        scene.nlight += 1

    def picture(self, t):
        v = self.take.at(min(t, self.take.end))
        if self.follow:
            self.cam.lookat[:] = v.body("object").xpos
        out = np.array(super().picture(t))
        out[(out == 0).all(axis=-1)] = (44, 70, 86)             # nothing there: not black
        return clip.Image.fromarray(out)


# --- the picture ----------------------------------------------------------------------------------
class Clock:
    """(time of the run, speed in words) for every picture: real time. A fault stops the picture once, then goes by slowly."""

    def __init__(self, end, fault=None, until=None):
        self.end, self.fault, self.until = end, fault, until

    def __iter__(self):
        t, held = 0., self.fault is None
        while t <= self.end + 1e-9:
            if not held and t >= self.fault - 1e-9:
                held, t = True, self.fault
                yield from [(t, "picture stopped")] * round(draw.HOLD * FPS)
            slow = self.fault is not None and held and t < self.until
            yield t, draw.speed_text(SLOW if slow else 1)
            t += (SLOW if slow else 1.) / FPS
        yield self.end, draw.speed_text(1)


def column(d, take):
    """Beside the large picture, under the small one: what is off, what was predicted and what came of it, or the fault. -> the y below it: the bar begins at 976"""
    s, x, y, wide = take.said, 1314, 128 + SMALL[1] + 14, SMALL[0] - 8
    exact = take["entry"]["final"]
    rows = [("What is off, unknown to the arm", ", ".join(s["errors"]))]
    rows += [("Prediction, made before the first try", s["prediction"]), ("This rehearsal, one hidden arm", s["count"]), ("Forecast for the real arm so far", s["others"])] if exact else [("Injected fault", s["fault"]), ("When", f"{s['injected']}, {s['torque_off']}"), ("All faults of this list", s["count"]), ("Redrawn from its log", s["redrawn"])]
    if not take["entry"]["scene"]["errors"]["gears"]["gain"]:
        rows.insert(1, ("Servos of this mock arm", "older, simpler ones than in the forecast"))
    for head, text in rows:
        y = put(d, x, y, head, 26, TEAL if head != "Injected fault" else RED, True, width=wide)
        y = put(d, x, y, text, 26, width=wide, most=8) + (8 if exact else 10)
    if exact and y > 970:               # the arm of the fault list has one error only, so its column is short
        raise ValueError(f"The column beside the picture runs into the bar below it: {y} px")
    return y


def film(take, out, watch=None, stills=None):
    s = take.said
    (big, seen, tried), (small, seen2, tried2) = cameras(take)
    eyes = [Eye(take, big, BIG), Eye(take, small, SMALL, True)]
    b = take["about"].get("bridge")
    first = b and dict(t=b["injected"])
    good, gears = s["verdict"] in ("WORKED", "STOPPED AS IT SHOULD"), take["entry"]["scene"]["errors"]["gears"]

    def frame(t, speed):
        picture, d = clip.canvas()
        for eye, at in zip(eyes, ((0, 128), (1314, 128))):
            picture.paste(eye.picture(t), at)
        draw.header(d, s["title"], f"{s['arm']}. {s['controller']}", speed, f"{t:.1f} s of {take.end:.1f} s", also=("MOCK ARM",))
        draw.bar(d, t, take.end, first, 976, phases=take["marks"])
        column(d, take)
        off = b and t >= b["torque_off"] - 1e-6
        draw.pill(d, 20, 146, "Stopped, no torque" if off else f"Step: {next((x for at, x in reversed(s['steps']) if at <= t + 1e-6), 'start')}", 34, INK, WHITE)
        if off:
            draw.pill(d, 20, 206, "The log ends at the stop: this fall is simulated again", 28, INK, AMBER)
        if now := next((z for z in s["told"] if z[0] <= t + 1e-6 < z[1]), None):
            put(d, 24, 1010, f"{now[0]:.2f} s: {now[2]}", 40, RED if now[3] else TEAL, True, width=W - 48)
        else:
            put(d, 24, 1012, s["asked"], 32, GREY, width=W - 48)
        return picture

    def rows(less):
        """The end card, with letters that are ``less`` px smaller"""
        out = [(s["verdict"], 84, GREEN if good else RED, True), (". ".join(s["reason"]) + ".", 38 - less, WHITE, False), (". ".join(s["counted"]) + ".", 36 - less, WHITE, False), (". ".join(s.get("wider", ())) + ".", 36 - less, WHITE, True)]
        return [x for x in out if x[0] != "."] + [(f"{s['servos']}. {s['controller']}.", 30 - less // 2, *((GREY, False) if gears["gain"] else (WHITE, True))), (s["end"] + ".", 48 - less, AMBER, True), (s["source"] + ".", 26, GREY, False)]

    def ending(picture):
        for less, gap in [*((n, 24) for n in range(0, 11, 2)), (10, 14)]:
            try:
                return draw.card(picture, rows(less), good, gap)
            except ValueError as why:           # too high
                wrong = why
        raise wrong
    try:
        return draw.roll(out, Clock(take.end, b and b["injected"], b and b["torque_off"] + SLOW_S), frame, ending, watch, stills, card_s=draw.reading([x[0] for x in rows(0)[:-1]], CARD_S), event=b["injected"] if b else next((t for want in ("lift", "close") for n, t in take["marks"] if n == want), take.end),
                         cameras=[dict(azimuth=c.azimuth, elevation=c.elevation, distance=round(c.distance, 3), seen=round(k, 3), tried=n) for c, k, n in ((big, seen, tried), (small, seen2, tried2))])
    finally:
        for eye in eyes:
            eye.close()


def main(a):
    """python -m film draw 6-mock-block"""
    from .board import drawing
    if a.do != "draw" or a.run or a.speed != 1.:
        raise SystemExit(f"{a.clip} is a try of the mock arm: python -m film draw {a.clip}, at its own speed")
    z = pick.picked(a.clip)
    pick.fixed()
    p = order(a.clip)
    take = Take(shoot.Path(p["out"]))
    if take["record"] != p["record"]:
        raise SystemExit(ANOTHER.format(p["out"]))
    if why := stale(take, p):
        raise SystemExit(f"The take of {a.clip} is not the try that was picked, as it stands today: {'; '.join(why)}. Make it again: python -m film shoot {a.clip}")
    try:
        logged(p)
    except shoot.Differs as why:
        raise SystemExit(str(why)) from None
    if false := proof.tried(take, take.said):
        raise SystemExit(f"{a.clip} would say what its record does not bear out, or what film/proof.py has no rule for:\n  " + "\n  ".join(false))
    out, stills = draw.place(a.name or a.clip, a.clip, a), [float(x) for x in a.stills.split(",")] if a.stills else None
    with drawing(pick.shots()["quiet"]) as watch:
        done, more = film(take, out, watch, stills)
    board = dict(peak_gpu_c=watch.peak_c, least_free_mib=watch.least_free, waited_s=watch.held)
    if stills:
        return print(*done, json.dumps(dict(more, board=board)), sep="\n")
    e, r = take["entry"], take["record"]
    note = done.note(simulated=True, mock_arm=True, real=False, clip=a.clip, kind="arm", speed=1 if e["final"] else [1, SLOW], picked=pick.how(z), board=board, words={k: v for k, v in take.said.items() if k != "steps"},
                     runs=[dict(batch=e["batch"], commit=e["commit"], controller=r["controller"], options=r["options"], source=r["source"], log=e["log"], log_sha256=e["sha256"], beside=e.get("beside"), final=e["final"], same_final_state=take["same_final_state"], replay=take["replay"], bridge=take["about"].get("bridge"), count=take["of"])], **more)
    return print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "event_at", "card_at", "board")}))
