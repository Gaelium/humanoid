"""Runs score.run:one with a recorder at every place where something is handed to a planner or a controller, then replays.

    python -m simq smoke --entry check_leaks.trace:one --params '{"index": 1, "controller": "known", "conditions": ["none", "firstbuild"]}'

For each condition: the digest of all that the controller can reach when it is made, every reading and command, what the
readings are made of, and where the hand truly was. Afterwards every recorded stream of readings is given to a new
controller made with the program, spec and kinematics of EACH other condition. "files": also list files opened and
environment variables read while planning and running (an audit hook, so for a smoke run only).
"""
import copy
import sys
from unittest.mock import patch

import numpy as np

import control
from rig import api, play
from score import conditions, controllers, leaks, run, sets

from .state import State, flat

SALT2 = "another salt for the swap test"


class Recorder:
    def __init__(self):
        self.order, self.given, self.made, self.runs, self.files = [], {}, [], [], []
        self.listen = None

    def patches(self):
        plans = {n: getattr(controllers, n) for n in ("known", "camera", "picture")}
        make, init, check = control.make, conditions.Errors.__init__, leaks.check

        def planner(name):
            def f(*a, **k):
                self.order.append("start " + name)
                if name != "picture":
                    self.given[name] = copy.deepcopy((a, k))
                self.listen = name
                out = plans[name](*a, **k)
                self.listen = None
                self.order.append("end " + name)
                return out
            return f

        def errors(e, condition, seed):
            init(e, condition, seed)
            self.order.append("errors " + condition.name)

        def making(prog, spec, kin, **options):
            z = State(dict(prog=prog, spec=spec, kin=kin, options=options))
            kept = copy.deepcopy(prog), copy.deepcopy(spec), copy.deepcopy(kin), copy.deepcopy(options)
            self.listen = "make"
            player = make(prog, spec, kin, **options)
            self.listen = None
            after = State(player)
            self.made.append(dict(given=z, player=after, kept=kept))
            self.order.append("make")
            return player

        def checking(given, hidden):
            self.hidden = hidden
            self.order.append("leaks.check")
            return check(given, hidden)

        def running(robot, controller, stream=None):
            r = dict(readings=[], commands=[], true=[], tcp=[], alias=set(), kinds=set())
            self.runs.append(r)
            s = robot.servo

            def keep(x):
                r["readings"].append(copy.deepcopy(x))
                r["true"].append(robot.v.qpos[s.q].copy())
                r["tcp"].append(np.concatenate([robot.v.site(t + "tcp").xpos for t in "ab"]))
                for f in x.__dataclass_fields__:
                    v = getattr(x, f)
                    for k, a in (v.items() if isinstance(v, dict) else [(None, v)]):
                        r["kinds"].add(f"{f}: {type(a).__name__}")
                        if isinstance(a, np.ndarray) and (a.base is not None or np.shares_memory(a, robot.v.qpos) or
                                                          any(np.shares_memory(a, z) for z in (s.q, s.sensor.zero, s.cmd))):
                            r["alias"].add(f)
            reading = robot.connect()
            robot.enable()
            keep(reading)
            r["zero"], r["model"] = s.sensor.zero.copy(), None
            try:
                while True:
                    self.listen = "step"
                    command = controller.step(reading)
                    self.listen = None
                    if command is None:
                        break
                    r["commands"].append(copy.deepcopy(command))
                    reading = robot.step(command)
                    keep(reading)
                robot.stop("done")
                why = "done"
            except api.Stopped as stop:
                robot.stop(stop.reason, stop.detail)
                why = stop.reason
            r["state"] = State(controller, bases=False).digest
            return why
        return [patch.object(controllers, n, planner(n)) for n in plans] + [
            patch.object(conditions.Errors, "__init__", errors), patch.object(control, "make", making),
            patch.object(leaks, "check", checking), patch.object(play, "run", running)], make

    def hook(self):
        def f(event, args):
            if self.listen and event in ("open", "subprocess.Popen", "socket.connect", "ctypes.dlopen"):
                self.files.append((self.listen, event, str(args[0])))
        sys.addaudithook(f)


def replay(make, kept, readings):
    """Commands of a new controller that sees recorded readings and no robot at all, and its last state."""
    prog, spec, kin, options = copy.deepcopy(kept)
    player, out = make(prog, spec, kin, **options), []
    for x in readings:
        c = player.step(copy.deepcopy(x))
        if c is None:
            break
        out.append(c)
    return out, State(player, bases=False).digest


def differ(a, b):
    """(commands compared, commands that are not equal bit for bit, both streams as long)"""
    return [len(a), sum(flat(x) != flat(y) for x, y in zip(a, b)), len(a) == len(b)]


def one(p):
    rec = Recorder()
    if p.get("files"):
        rec.hook()
    params = dict(set=sets.DEV, index=p["index"], controller=p["controller"], conditions=p["conditions"],
                  **{k: p[k] for k in ("options",) if k in p})
    patches, make = rec.patches()
    try:
        for x in patches:
            x.start()
        scored = run.one(params)["runs"]
        n = len(rec.made)
        if p.get("salt2") and n:                    # other hidden seeds for the same request and condition
            with patch.object(sets, "salt", lambda *_: SALT2):
                scored += run.one(dict(params, conditions=p["conditions"][-1:]))["runs"]
    finally:
        for x in reversed(patches):
            x.stop()
    names = [r["condition"]["name"] for r in scored]
    out = dict(index=p["index"], controller=p["controller"], options=p.get("options", {}), task=scored[0]["request"]["task"], cell=scored[0]["request"]["cell"],
               names=names, refusal=scored[0]["refusal"], order=rec.order, stepper=[r["stepper"] for r in scored],
               verdict=[r["delivered_with_touch"] for r in scored], attempts=[r["metrics"].get("attempts") for r in scored], errors=[r["metrics"].get("error") for r in scored])
    given = State(rec.given[p["controller"]])
    out["planner"] = dict(digest=given.digest, types=given.types, opaque=sorted(given.opaque), outside=sorted(given.outside),
                          case=rec.given[p["controller"]][0][0], options=rec.given[p["controller"]][1])
    out["files"] = sorted(set(rec.files))
    if not rec.made:
        return out
    a = rec.made[0]
    out["made"] = dict(given=[m["given"].digest for m in rec.made], player=[m["player"].digest for m in rec.made], numbers=len(a["player"].numbers),
                       types=a["player"].types, opaque=sorted(a["player"].opaque), outside=sorted(a["player"].outside))
    out["hook"] = type(getattr(a["kept"][0], "feedback", None)).__name__
    out["prog_c"] = {k: v for k, v in a["kept"][0].c.items() if k != "room"}
    if p["controller"] == "known":                  # fields of the room in the program that the planner was not given as they are
        told, held = rec.given["known"][0][1], a["kept"][0].c["room"]
        out["room_differs"] = {k: [str(told.get(k)), str(held.get(k))] for k in {*told, *held} if str(told.get(k)) != str(held.get(k))}
    out["replay"], out["swap"], out["state"] = [], [], []
    for i, r in enumerate(rec.runs):
        c, state = replay(make, rec.made[i]["kept"], r["readings"])
        out["replay"].append(differ(r["commands"], c))
        out["state"].append(state == r["state"])
        for j, m in enumerate(rec.made):
            if j != i:                              # controller built on the robot of condition j, readings of condition i
                c, state = replay(make, m["kept"], r["readings"])
                out["swap"].append([names[i], names[j], *differ(r["commands"], c), state == r["state"]])
    # do the readings matter at all? Same controller, readings of another condition
    out["sensitive"] = [[names[0], names[i], *differ(rec.runs[0]["commands"], rec.runs[i]["commands"])] for i in range(1, len(rec.runs))]
    out["readings"] = dict(kinds=sorted(set().union(*(r["kinds"] for r in rec.runs))), alias=sorted(set().union(*(r["alias"] for r in rec.runs))))
    kin, rows = a["kept"][2], []
    for i, r in enumerate(rec.runs):
        q = np.array([np.concatenate([x.q["a"], x.q["b"]]) for x in r["readings"]])
        true, zero = np.array(r["true"]), r["zero"]
        plan0 = np.concatenate([r["commands"][0].q[k] for k in "ab"])
        rot = np.arange(12) % 6 != 0
        at = np.array([round((x.t - x.age) / .005) for x in r["readings"]])     # tick at which this reading was measured
        res = (q - true[at] - zero)[:, rot]
        # the kinematics given to the controller, fed with the true joints and with the encoders, against the true hands at the start
        fk = [np.concatenate([kin[t].fk(z[6 * n:6 * n + 6])[0] for n, t in enumerate("ab")]) for z in (true[0], q[0])]
        far = [float(1e3 * np.abs(z - r["tcp"][0]).max()) for z in fk]
        still = q[min(len(q) - 1, 199)] - plan0      # after one second
        cmd = np.array([np.concatenate([c.q["a"], c.q["b"]]) for c in r["commands"]])
        fade = [[t, float(np.corrcoef((q[t] - cmd[t])[rot], zero[rot])[0, 1])] for t in (0, 2, 4, 8, 12, 20, 40, 100, 200)]
        rows.append(dict(name=names[i], zero_mrad=(1e3 * zero[rot]).round(3).tolist(), first_minus_plan_mrad=(1e3 * (q[0] - plan0)[rot]).round(3).tolist(),
                         after_1s_mrad=(1e3 * still[rot]).round(3).tolist(), true_first_minus_plan_mrad=float(1e3 * np.abs((true[0] - plan0)[rot]).max()),
                         encoder_minus_true_minus_zero_mrad=float(1e3 * np.abs(res).max()), start_fk_minus_true_tcp_mm=dict(true_joints=far[0], encoders=far[1]),
                         correlation_with_zero_by_tick=fade))
    out["encoders"] = rows
    return out
