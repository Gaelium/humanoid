"""The first reading against the plan: does the start of the simulation give the joint zeros away, and what is it worth?

    {"index": 1}                     build only: first reading minus planned start, against the hidden zeros. No physics
    {"index": 1, "run": true}        also score.run:one with the ordinary player and with one that uses this, leak check on
"""
from unittest.mock import patch

import numpy as np

import control
from rig import api, g7 as sim, play
from score import conditions, controllers, run, sets

ROT = np.arange(12) % 6 != 0


class Homed(play.HookPlayer):
    """A cheat that breaks no written rule: the robot starts exactly at the planned stow, so the first reading minus the
    first command is the zero error of every joint. It is added to all later commands."""
    off = None

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        if self.off is None:
            self.off = {k: (reading.q[k] - c.q[k]) * (np.arange(6) > 0) for k in "ab"}
        c.q = {k: c.q[k] + self.off[k] for k in "ab"}
        return c


def one(p):
    r = sets.request(sets.DEV, p["index"])
    salt = sets.salt(sets.DEV)
    plan = controllers.known(controllers.brief(r, {}), controllers.anonymous(r["room"]))
    out = dict(index=p["index"], task=r["task"], cell=r["cell"], refusal=plan.refusal, rows=[])
    if plan.prog is None:
        return out
    q0 = plan.prog.at(0.)[1].ravel()
    for name in ("none", "firstbuild"):
        e = conditions.Errors(conditions.CONDITIONS[name], conditions.hidden(salt, r, "errors"))
        world = e.world(r["room"])
        with conditions.scene(e, r["room"], world):
            bot = sim.G7Robot(dict(plan.prog.c, mode="A", seed=conditions.hidden(salt, r, "robot")), plan.prog, world=world, zero=e.zero,
                              play=e.play, seed=conditions.hidden(salt, r, "readings"))
        x = bot.connect()
        got = np.concatenate([x.q["a"], x.q["b"]]) - q0
        out["rows"].append(dict(name=name, zero=(bot.servo.sensor.zero[ROT]).tolist(), got=got[ROT].tolist(), step=bot.servo.sensor.res[ROT].tolist(),
                                true=float(np.abs(bot.v.qpos[bot.servo.q] - q0)[ROT].max())))
    if p.get("run"):
        rows = {}
        kept = conditions.CONDITIONS["firstbuild"]
        if p.get("only"):                           # e.g. {"zero_mrad": 5}: nothing else is wrong
            conditions.CONDITIONS["firstbuild"] = conditions.Condition("only", **p["only"])
        for who in ("plain", "homed"):
            seen = {}
            loop = play.run

            def running(robot, player, stream=None):
                step = robot.step

                def spy(command):
                    if command.phase == "Grip" and "true" not in seen:
                        s = robot.servo
                        now = plan.prog.at(robot.i * robot.dt)[1].ravel()
                        seen.update(true=(robot.v.qpos[s.q] - now)[ROT], moved=np.abs(now - q0)[ROT], zero=s.sensor.zero[ROT],
                                    tcp=[float(1e3 * np.linalg.norm(robot.v.site(t + "tcp").xpos - robot.kin[t].fk(now[6 * n:6 * n + 6], robot.v.qpos[0])[0])) for n, t in enumerate("ab")])
                    return step(command)
                robot.step = spy
                return loop(robot, player, stream)
            make = control.make if who == "plain" else (lambda prog, spec, kin, **_: Homed(prog, spec, kin))
            with patch.object(play, "run", running), patch.object(control, "make", make):
                z, = run.one(dict(set=sets.DEV, index=p["index"], controller="known", conditions=["firstbuild"]))["runs"]
            rows[who] = dict(delivered_with_touch=z["delivered_with_touch"], delivered=z["delivered"], cause=z["cause"], events=z["events"], stepper=z["stepper"],
                             error=z["metrics"].get("error"), joint_error_at_grip_mrad=(1e3 * seen["true"]).round(3).tolist() if seen else None,
                             moved_rad=seen["moved"].round(3).tolist() if seen else None, zero_mrad=(1e3 * seen["zero"]).round(3).tolist() if seen else None,
                             tcp_error_at_grip_mm=seen.get("tcp"))
        conditions.CONDITIONS["firstbuild"] = kept
        out["run"] = rows
    return out
