"""The trial runner: 20 tries per object, in the frozen order, only with a committed prediction.

    python -m arm.run bridge --owner-at-the-switch                              the arm's bridge, in its own terminal
    python -m arm.run try --prediction arm/predictions/ID.json --object block --out private/tries --owner-at-the-switch
    python -m arm.run try ... --hidden-arm 7                                    the same on a mock arm, no owner needed
    python -m arm.run score --prediction arm/predictions/ID.json --out private/tries

Each try is logged as robot-run/1 and appended to OUT/tries.jsonl as run/1. The next try is always the first one
without a line there: a bad try cannot be left out or repeated. Any key stops the arm while it moves. After a
stop the program ends; nothing reconnects by itself.

Every motion of the real arm has an id, PREDICTION-OBJECT-NN, which is also its log's file name and stands in both records with
the time it started, so that ``python -m film match`` can tie the owner's film to it. A motion that broke off before it had a
result keeps its log; the next one is NNb. ``score`` lists these.
"""
import argparse
from contextlib import contextmanager
import datetime
import getpass
import json
from pathlib import Path
import sys

import numpy as np

from rig import api, play, record
from . import link, player, predict, robot, setup, trial
from .robot import TAG
from .stopkey import StopKey

QUESTIONS = ("Did it lift the object clear of its support by 2 cm?", "Does the object rest within 2 cm of its goal mark?",
             "Does it stand or lie as it did at the start, with the jaws off it?")


def hold(arm):
    """End of a real try: keep the arm up until the owner has a hand on it."""
    arm.tell("Finished. Take hold of the arm, then press any key: its torque goes off.")
    open_m = float(np.clip(arm.reading.jaw[TAG], 0., arm.spec.jaws[TAG].max_open))
    c = api.Command(t=0., q={TAG: arm.asked}, jaw={TAG: api.Grip(open_m)}, phase="hold")
    try:
        while True:
            arm.step(c)
    except api.Stopped:
        pass


@contextmanager
def owner_arm(url, flag):
    """The real arm, guarded. Its bridge must be running already."""
    config = setup.owner_config()
    setup.guard(config, flag)
    wire = link.Link(url, getpass.getpass("Pairing code from the bridge's terminal: ").strip())
    arm = robot.ArmRobot(config, wire, trial.kinematics(config.jaw), owner=flag, hold=hold)
    try:
        yield arm
    finally:
        arm.close()


def guide(arm, q0, ask=input, tell=print):
    """Torque off: the owner brings the arm to the start pose by hand."""
    need = .8 * arm.limits.start_rad
    while True:
        off = arm.look().q[TAG] - q0
        far = {j.name: round(float(np.degrees(x)), 1) for j, x in zip(arm.spec.arms[TAG], off) if abs(x) > need}
        if not far:
            return
        tell(f"  still off, degrees: {far}")
        ask("  Move the arm towards the start pose and press Enter ")


def tries(out, prediction, kind):
    path = Path(out) / "tries.jsonl"
    done = [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []
    key = (Path(prediction).stem, kind)
    return path, [r for r in done if (r["request"]["set"], r["request"]["task"]) == key]


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds")


def free_id(folder, name):
    """An id is used once: after 03 broke off comes 03b, then 03c."""
    return next(name + s for s in ("", *"bcdefghijklmnopqrstuvwxyz") if not (Path(folder) / f"{name}{s}.jsonl").exists())


def filmed(trial, ask):
    """-> the film's name for the record, or why there is none"""
    print(f"  This trial's id. Write it on the card and give the film this name:\n{trial}", flush=True)
    why = ask("  Phone on its stand, card in view, film running, one take? Enter for yes, or type why there is no film ").strip()
    return f"skipped: {why}" if why else f"{trial}.mp4"


def watched(arm, c, q0, folder, trial, ask=input, **head):
    """Every motion of the real arm: the owner brings it to the start pose and starts the film, then any key stops it. -> (reason, what the record says of the trial)"""
    if arm.state == "disconnected":
        arm.connect_only()
    guide(arm, q0, ask)
    film = filmed(trial, ask)
    ask("  Hands off the arm and off the phone. Press Enter to start; after that ANY key stops the arm ")
    told = dict(trial=trial, film=film, started_at=now())
    log = trial_log(arm, Path(folder) / f"{trial}.jsonl", **head, **told)
    with StopKey(sys.stdin.fileno(), arm.key):
        why = play.run(arm, c, log)
        if arm.why[2] is not True and not arm.keep_cutting(20.):
            arm.tell(robot.CUT_POWER)
    log.end(arm.reading.t, outcome=c.outcome, stop=why)
    return why, dict(told, ended_at=now())


def trial_log(arm, path, controller, **head):
    return trial.ArmStream(path, trial.header(arm, controller, **head), arm)


def real_try(arm, test, sheet, at, folder, name, ask=input, options=None):
    c = player.make(at, arm.spec, arm.kin, **(options or {}))
    why, told = watched(arm, c, c.segs[0].path[0], folder, name, ask, controller="arm.player", test=test, sheet=sheet)
    return why, c, told


def next_try(a, config, p, ask=input):
    """One try -> its run/1 record, or None when all are done."""
    todo, options = p["objects"][a.object]["tests"], p["objects"][a.object]["options"]
    path, done = tries(a.out, a.prediction, a.object)
    n = len(done)
    if n >= len(todo):
        return None
    test, sheet = todo[n], trial.nominal_sheet() if p["sheet"] is None else np.array(p["sheet"])
    path.parent.mkdir(parents=True, exist_ok=True)
    name = free_id(path.parent, f"{Path(a.prediction).stem}-{a.object}-{n:02d}")
    how = "upright in the rack, its underside towards the arm" if a.object == "plate" else f"long side {'up' if test['turn'] else 'across'} the page"
    print(f"Try {n + 1} of {len(todo)}: {a.object} on {test['pick']}, {how}; goal {test['goal']}", flush=True)
    if config.source == "mock":
        condition, told = predict.draw(p["ranges"], a.hidden_arm), dict(trial=name, film="skipped: mock arm", started_at=now())
        r = trial.run(test, config, dict(condition, name="hidden"), 1000 * a.hidden_arm + n, sheet, a.hidden_arm, Path(a.prediction).stem, n,
                      path.parent / f"{name}.jsonl", None if a.fast else path.parent / name, options=options, head=dict(trial=name, started_at=told["started_at"]))
        r.update(told, ended_at=now())
    else:
        at = trial.place(test, sheet)
        ask("  Place the object, clear the table, one hand at the power switch. Enter ")
        with owner_arm(a.url, a.owner_at_the_switch) as arm:
            why, c, told = real_try(arm, test, sheet, at, path.parent, name, ask, options)
        said = [ask(f"  {q} y/n ").strip().lower() == "y" for q in QUESTIONS]
        worked = why == "done" and c.outcome == "finished" and all(said)
        phase = c.segs[min(c.k, len(c.segs) - 1)].phase
        r = dict(format=record.RUN, source="real", request=dict(set=Path(a.prediction).stem, index=n, task=a.object, cell="sheet", familiar=True, test=test),
                 controller="arm.player", options=options, body=arm.spec.name, hand=config.jaw, stepper="none", executed=True, delivered=worked, strict=worked,
                 condition=dict.fromkeys(record.CONDITION), cause=trial.cause_of(why, c.outcome, phase, worked), refusal=None,
                 events=[] if worked else [why if why != "done" else c.outcome], event_s={}, plan_s=0., sim_s=0., duration_s=arm.reading.t,
                 metrics=dict(owner_said=said, stop=why, detail=arm.why[1], torque_cut=arm.why[2], outcome=c.outcome, phase=phase),
                 hashes=dict(code=trial.plays_hash()), **told)
        r = record.check(record.clean(r))
    with open(path, "a") as f:
        f.write(json.dumps(r) + "\n")
    return r


def score(prediction, out, p):
    """Tries against the frozen numbers. Says "real" only for real tries."""
    rows = []
    for kind, o in p["objects"].items():
        path, done = tries(out, prediction, kind)
        with_result = {r.get("trial") for r in done}
        broken = sorted(x.stem for x in path.parent.glob(f"{Path(prediction).stem}-{kind}-*.jsonl") if x.stem not in with_result)
        if done or broken:
            k, n = sum(r["delivered"] for r in done), len(done)
            rows.append(dict(object=kind, source=sorted({r["source"] for r in done}), worked=k, tries=n, of=len(o["tests"]), broke_off_without_result=broken, expected_rate=o["expected_rate"],
                             within_15_points=abs(k / n - o["expected_rate"]) <= p["margin"] if n == len(o["tests"]) else None,
                             inside_twenty_tries_90=o["twenty_tries_90"][0] <= k <= o["twenty_tries_90"][1] if n == len(o["tests"]) else None,
                             prediction=p["status"]))
    return rows


def job(p):
    """simq entry: a rehearsal. A hidden mock arm does all tries of one object through the same runner, on made-up time."""
    import tempfile
    config = setup.mock_config()
    path = Path(p["prediction"])
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        a = argparse.Namespace(prediction=str(path), object=p["object"], out=tmp, hidden_arm=p["hidden_arm"], fast=True)
        pred = json.loads(path.read_text())
        if pred["code"] != trial.plays_hash():
            raise ValueError("prediction made with other code")
        runs = []
        while (r := next_try(a, config, pred)) is not None:
            runs.append(r)
        return dict(runs=runs, score=score(a.prediction, tmp, pred), hidden=runs[0]["condition"])


def milestone(p):
    """simq entry: the owner's step 4 played out on a hidden mock arm. p: object, seed, condition, arms.
    Calibrate it, correct its zeros, predict from the fit, then let it do the 20 tries and compare."""
    import tempfile
    from . import calibrate, fit
    from .bf.grid import recommended_placement
    place = np.random.default_rng([p["seed"], 9]).uniform(-1., 1., 3) * [.01, .01, .05]
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        why, zero = calibrate.hidden_arm(tmp, p["condition"], p["seed"], place_error=place)
        f = fit.fit(tmp)
    if why != ("done", "finished"):
        return dict(p, stopped=why)
    jobs = [j for j in predict.jobs(f, None, arms=p["arms"]) if j["object"] == p["object"]]
    told = predict.job(jobs[0])
    if not told["tests"]:
        return dict(p, ranges=jobs[0]["ranges"], refused=told["places_refused"])
    left = [z - f["measured"]["touch"]["zero"].get(n, dict(value=0.))["value"] * (f"zero_mrad.{n}" not in f["unknown"]) for n, z in zip(robot.K.JOINTS, zero)]
    true, sheet = calibrate.frames.planar(*place, 0.) @ recommended_placement("left")["T_base_S"], np.array(f["sheet"])
    runs = [trial.run(t, setup.mock_config(), dict(p["condition"], name="hidden", zero=left), 1000 * p["seed"] + i, sheet, name="arm-milestone",
                      index=i, true_sheet=true, options=told["options"]) for i, t in enumerate(told["tests"])]
    k, per = sum(r["delivered"] for r in runs), [a["worked"] for a in told["arms"]]
    rate = float(np.mean(per)) / len(runs)
    return dict(p, runs=runs, ranges=jobs[0]["ranges"], assumed=jobs[0]["assumed"], zero_left_mrad=(1e3 * np.array(left)).round(2).tolist(), expected_rate=round(rate, 3),
                per_arm=per, worked=k, tries=len(runs), within_15_points=abs(k / len(runs) - rate) <= predict.MARGIN)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("bridge", "try", "score"))
    ap.add_argument("--prediction")
    ap.add_argument("--object", choices=trial.OBJECTS)
    ap.add_argument("--out", default="private/tries")
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    ap.add_argument("--owner-at-the-switch", action="store_true")
    ap.add_argument("--hidden-arm", type=int, help="use a mock arm with errors drawn by this seed")
    ap.add_argument("--fast", action="store_true", help="mock arm only: made-up time, no bridge process")
    a = ap.parse_args()
    if a.do == "bridge":
        setup.owner_present = a.owner_at_the_switch
        setup.guard(setup.owner_config(), setup.owner_present)
        from .bridge.__main__ import main as bridge
        sys.argv = ["arm.bridge", "--ws-port", a.url.rsplit(":", 1)[1], "--watchdog-ms", "450"]
        return bridge()
    if a.do == "score":
        for r in score(a.prediction, a.out, json.loads(Path(a.prediction).read_text())):
            print(json.dumps(r))
        return None
    if a.hidden_arm is not None:
        config = setup.mock_config()
    else:
        config = setup.owner_config()
        setup.guard(config, a.owner_at_the_switch)
    p = predict.check(a.prediction, config, a.object)
    try:
        r = next_try(a, config, p)
    except api.Stopped as stop:                         # before torque came on: not a try
        raise setup.Refused(f"Stopped before the arm moved: {stop}. Torque off confirmed: {stop.torque_cut}")
    print("All tries are done; see score." if r is None else f"  {'worked' if r['delivered'] else 'did not work: ' + r['cause']} {r['metrics']}")
    return None


if __name__ == "__main__":
    main()
