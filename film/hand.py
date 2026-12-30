"""Is the hand in a film still the hand that the code gives a robot today under the same name?

A record names its commit, its body and its hand. bodies.settings says for these two how long the hand takes to close, but not all that the code does with it: on 27 December 2026 the printed hand
learned to open as wide as it is asked to, and its settings stayed the same to the last digit. So the code of the record and that of today are asked the same five things, each in a process of its own:

    settings    what bodies.settings gives the planner, the closing times among it
    shape       size, place, mass and springs of the parts that the hand puts on a robot
    drive       motor force, stiffness and losses of its jaws
    closing     the force that reaches the simulated jaws, tick by tick, while a program asks for a grip and the fingers move and stop
    opening     the opening that reaches them while the fingers stand 1 mm a side less open than a program asks for
    wrist       of a robot with the drawn wrist: its weight and every box of it, and the errors of its force sensor

The four from shape to opening are asked of the printed hands alone, whose names begin with cad_: the others are parts of the simulated robot. What passes to the jaws goes through hardware/hand/onrobot.py as in a run, up to
the step of the simulator, which is left out. So it does not matter how the code is written, only what it does.
"""
from functools import lru_cache
import json
from pathlib import Path
import subprocess
import sys

from simq import store

from . import ROOT

ASKED = r'''
import json, sys
import xml.etree.ElementTree as ET
import bodies
body, hand, wrist = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
out = dict(settings=bodies.settings(body, hand))
if wrist:
    from robot import package
    from rig import g7
    out["wrist"] = dict(wrist, unit=repr(package.UNITS[wrist["mass"]]), sensor=repr(g7.CELLS[wrist["cell"]]))
if hand.startswith("cad_"):
    import mujoco as mj
    from fable import hardware
    from hardware.hand import onrobot
    from rig import api, g7
    from robot import home_room, series
    name, reached = out["settings"]["variant"], []
    joints = "".join(f'<body><joint name="{t}{s}" type="slide"/><geom size="1"/></body>' for t in "ab" for s in "lr")
    model = mj.MjModel.from_xml_string(f"<mujoco><worldbody>{joints}</worldbody></mujoco>")

    def born(self, c):
        self.c, self.m, self.v = c, model, mj.MjData(model)

    def arm(t):
        fingers = "".join(f'<body name="{t}{s}finger"><inertial/><joint name="{t}{s}"/></body>' for s in "lr")
        return f'<body name="{t}wrist"><inertial/><geom name="{t}palm" size="1 1 1"/><body name="{t}rotor"/><body name="{t}sled"><inertial/><geom name="{t}guide"/>{fingers}</body></body>'

    g7.G7Robot.__init__, g7.G7Robot.step, home_room.mobile = born, lambda self, command: reached.append(command.jaw), lambda c, plan: c

    def played(force, gaps, ask=.104):
        robot = g7.G7Robot(dict(variant=name))
        reached.clear()
        for gap in gaps:
            robot.v.qpos[:] = gap
            robot.step(api.Command(t=0., q={}, jaw={t: api.Grip(ask, force) for t in "ab"}))
        return [{t: [round(1e3 * z[t].open_m, 4), z[t].force_N and round(z[t].force_N, 4)] for t in "ab"} for z in reached]

    with onrobot.installed():
        doc = ET.fromstring(f"<mujoco>{arm('a')}{arm('b')}</mujoco>")
        for edit in hardware.VARIANTS[name]:
            edit(doc)
        drive = home_room.mobile(dict(variant=name, series={}), None)["series"]
        path = [.052 - 7.5e-5 * n for n in range(121)]                          # m a finger: 9 mm at 15 mm/s, 4 mm at 6.5 mm/s, then it holds something
        path += [path[-1] - 3.25e-5 * n for n in range(1, 124)]
        out.update(shape=ET.tostring(doc, encoding="unicode"), closing=played(12., path + path[-1:] * 100), opening=played(None, [.051] * 400))
        out.update(drive=dict(drive, coupling=repr(series.SPRINGS.get(drive.get("spring"))), efficiency=round(series.EFFICIENCY, 9)))
print(json.dumps(out))
'''


@lru_cache(maxsize=None)
def asked(root, body, hand, wrist="null"):
    """What the code in this folder gives the hand. wrist: the wrist of the record as JSON, null for the usual one. A code that does not know this body or this hand gives the reason instead."""
    done = subprocess.run([sys.executable, "-s", "-B", "-c", ASKED, body, hand, wrist], cwd=root, env=store.environment(root), capture_output=True, text=True, timeout=120)
    return json.loads(done.stdout.splitlines()[-1]) if not done.returncode else dict(settings={}, error=(done.stderr.strip().splitlines() or ["no reason"])[-1])


def differs(old, new):
    """[what today's code gives the hand and the older one did not], in plain words. old, new: answers of asked()"""
    said = lambda x: "nothing" if x is None else ", ".join(f"{k} {v}" for k, v in x.items()) if isinstance(x, dict) else str(x)
    if why := [z["error"] for z in (old, new) if "error" in z]:
        return [f"nobody can tell what the hand was or is: {why[0]}"]
    out = [f"as {k}: {said(new['settings'].get(k))}, and then it was {said(old['settings'].get(k))}" for k in sorted({*old["settings"], *new["settings"]}) if old["settings"].get(k) != new["settings"].get(k)]
    wide = lambda z: f"{z['opening'][-1]['a'][0]:.1f} mm" if z.get("opening") else "nothing"
    words = dict(shape="parts of another shape, mass or spring", drive="another motor force, stiffness or loss in its jaws", closing="another force while it closes",
                 opening=f"another way to open: 1 mm a side short of 104 mm it asks its jaws for {wide(new)}, and then it was {wide(old)}")
    words["wrist"] = "another wrist: other boxes or weight, or a force sensor with other errors"
    return out + [text for k, text in words.items() if old.get(k) != new.get(k)]


def aged(commit, r):
    """What is no longer true about the hand of a film. commit, r: of the run that it shows"""
    then = store.HOME / "src" / commit
    then = then if then.is_dir() else Path(store.export(commit))
    what = r["body"], r["hand"], json.dumps(r.get("options", {}).get("wrist"), sort_keys=True)
    return [f"it shows the hand {r['hand']} of commit {commit[:9]}, and today's code gives this hand {x}" for x in differs(asked(str(then), *what), asked(str(ROOT), *what))]
