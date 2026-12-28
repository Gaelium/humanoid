"""Plays the commands of a robot-run/1 log, from the mock or the real arm, into the simulated servos.

    python -m simq smoke --entry arm.replay:job --params '{"log": "/path/run.jsonl", "condition": {"play_mrad": 6}}'

The ticks that were sent are sent again at the times they were sent; the simulator's readings are compared with
the logged ones at the times those were taken. With the right error values the difference is small, so this is
the test of a fit as well: arm/fit.py's ranges should bring the simulator closer to the arm's own log.
"""
import json
from pathlib import Path

import numpy as np

from rig import play, record
from . import link, player, robot, setup, simbus, trial
from .bf.servo_log import ticks_to_rad


def replay(rows, errors=None, seed=0, scene=None):
    """errors: simbus.errors(...) or None for a perfect arm. scene: the true world of a try on the mock arm (arm/results/clip6.json), instead of
    what the log believes. The last goal stands until the moment at which the log says that torque went off. -> differences, and the outcome if the log has a test."""
    head = rows[0]
    spec, test = head["robot"], head.get("test")
    jaw = spec["name"].split("-")[2]
    config = setup.mock_config(jaw)
    for j, m in zip(config.profile["joints"], spec["mapping"]):
        j.update(m)                                             # the zeros the arm had, not today's
    reads = [r for r in rows if r["kind"] == "read" and r["fresh"]]
    sent = [r for r in rows if r["kind"] == "cmd" and r["raw"]]
    if not reads or not sent:
        raise ValueError("Nothing to replay: no reading or no command with ticks")
    decode = lambda raw: np.array([float(ticks_to_rad(x, m)) for x, m in zip(raw, spec["mapping"])])
    at = trial.place(test, np.array(head["sheet"])) if test else dict(object="block", pick=(.45, .2, 0.), goal=(.45, .2, 0.))
    scene = scene or dict(object=at["object"], size=at.get("size"), pick=at["pick"], errors=errors or simbus.errors({}, seed), seed=seed)
    clock = link.Clock()
    bus = simbus.SimBus(jaw=jaw, scene=scene, profile=config.profile, start=tuple(decode(reads[0]["raw"])), clock=clock)
    ids = [m["servoId"] for m in spec["mapping"]]
    clock.t = sent[0]["t"] - .05
    bus.open("mock", 0, ids)
    if limits := head.get("bridge"):                            # what this arm's servos were told, since 23 December 2026
        bus.set_torque_limit(limits["limit"], ids), bus.set_acceleration(limits["acceleration"], ids), bus.set_goal_speed(limits["speed"], ids)
    bus.write_positions(dict(zip(ids, reads[0]["raw"])))
    bus.set_torque(True, ids)
    diff, load, jaw_mm = [], [], []
    for r in sorted(sent + reads, key=lambda r: r["t"] if r["kind"] == "cmd" else r["t"] - r["age"]):
        clock.t = max(clock.t, r["t"] if r["kind"] == "cmd" else r["t"] - r["age"])
        if r["kind"] == "cmd":
            bus.write_positions(dict(zip(ids, r["raw"])))
            continue
        got = bus.read_positions(ids)
        a, b = decode([g.ticks for g in got]), decode(r["raw"])
        diff.append((a - b)[:6])
        load.append([g.load * m["sign"] - v for g, m, v in zip(got, spec["mapping"], [*r["load"]["a"], r["jaw_load"]["a"]])])
        kin = trial.kinematics(jaw)
        jaw_mm.append(1e3 * (kin.jaw.to_open(a[6]) - kin.jaw.to_open(b[6])))
    diff, load = np.array(diff), np.array(load)
    rms = lambda x: np.sqrt(np.mean(np.square(x), axis=0))
    out = dict(source=head["source"], readings=len(diff), seconds=round(reads[-1]["t"] - reads[0]["t"], 1),
               rms_mrad=(1e3 * rms(diff)).round(2), worst_mrad=round(float(1e3 * np.abs(diff).max()), 1),
               rms_load=rms(load).round(3), rms_jaw_mm=round(float(rms(np.array(jaw_mm))), 2))
    end = rows[-1] if rows[-1]["kind"] == "end" else {}
    if end.get("torque_off") is not None:           # the arm kept its last goal until then
        clock.t = max(clock.t, end["torque_off"])
        bus.set_torque(False, ids)
    elif end and end.get("stop") != "done":         # an older log, or nobody knew
        bus.set_torque(False, ids)
    if test:
        clock.t += 1.
        bus.advance()
        out["worked"], out["numbers"] = trial.judge(test["object"], list(bus.rows), at["goal"])
    return record.clean(out)


def again(clip):
    """One try on made-up time, a second time: the same test, sheet and options from its log, in the same true world. It is that try only if it ends in
    the very state that the record holds. -> (record of both hashes and the outcome, the simulated bus as it ended)"""
    head = record.read_stream(clip["log"])[0]
    config = setup.mock_config()
    c = player.make(trial.place(head["test"], np.array(head["sheet"])), robot.spec_for(config), {robot.TAG: trial.kinematics(config.jaw)}, **clip["options"])
    arm, bus = trial.direct(config, clip["scene"], c.segs[0].path[0])
    try:
        why = play.run(arm, c, None)
        list(bus.rows)
    finally:
        arm.close()
    final = trial.end_state(bus)
    return dict(final=final, recorded=clip["final"], same=final == clip["final"], stop=why, outcome=c.outcome), bus


def logged(name):
    """The path of a log. arm/results/clip6.json names it from the folder that holds the worktrees: one of those above this file, above that of an exported copy too."""
    return next((str(p / name) for p in Path(__file__).resolve().parents if (p / name).is_file()), name)


def job(p):
    """simq entry: replay a log that exists, or (no "log") make one on the mock arm behind the real bridge and replay
    it with the errors that arm had and with none. clip: an entry of arm/results/clip6.json, repeated or replayed as its kind allows."""
    import os
    import tempfile
    if "clip" in p:
        k = dict(p["clip"], log=logged(p["clip"]["log"]))
        return again(k)[0] if k["final"] else replay(record.read_stream(k["log"]), scene=k["scene"])
    if "scene" in p:
        return replay(record.read_stream(p["log"]), scene=p["scene"])
    if "log" in p:
        return replay(record.read_stream(p["log"]), simbus.errors(p.get("condition", {}), p.get("seed", 0)))
    out = []
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        for n, t in enumerate(p["tests"]):
            path = Path(os.environ.get("SIMQ_OUT", tmp)) / f"run{n}.jsonl"
            path.unlink(missing_ok=True)        # half a log from an attempt the queue stopped
            r = trial.run(t, setup.mock_config(), p["condition"], p["seed"] + n,
                          stream=path, folder=Path(tmp) / str(n), name="arm-replay", index=n)
            rows = record.read_stream(path)
            out.append(dict(test=t, record=r, with_its_errors=replay(rows, simbus.errors(p["condition"], p["seed"] + n), p["seed"] + n), without=replay(rows)))
    return json.loads(json.dumps(dict(runs=[o.pop("record") for o in out], replays=out)))
