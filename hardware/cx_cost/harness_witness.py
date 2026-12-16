"""cxloom02. Static capsule/box approaches inspired by the channel crossing.

No integration. One tiny isolated pair. Ground truth uses a known support
plane or edge of the box, independent of both distance implementations.
"""
import csv
import sys

import mujoco as mj
import numpy as np

from .harness_proxy import capsule_clearance

XML = """<mujoco>
<option><flag multiccd="enable"/></option>
<worldbody>
  <geom type="box" name="channel" size=".0405 .1215 .660"/>
  <body><freejoint/>
    <geom type="capsule" name="fore" size=".023 .1825" mass=".37"/>
  </body>
</worldbody></mujoco>"""
# Signed normal travel from external tangency. The last value lies well
# inside the box and is used only on paths with a persistent crossing.
APPROACH = (5., .1, .001, -.001, -.1, -1., -5., -15., -22.9, -23.1, -30., -50., -70.)


def trials():
    x = np.array([1., 0., 0.])
    # Same centerline as the actual witness, expressed in the box frame.
    for s in (*APPROACH, -139.5):
        yield "side", s, [72.5, 144.5+s, 220.], x
    for s in (*APPROACH, -100., -150., -173.5):
        yield "end", s, [246.+s, 5., 220.], x
    # These lines touch the top face at x=y=0 before entry.
    for deg in (0, 15, 30, 45, 60, 75, 90):
        angle = np.deg2rad(deg)
        axis = np.array([np.cos(angle), np.sin(angle), 0.])
        for s in APPROACH:
            yield f"face{deg}", s, np.array([0., 0., 683.+s]) + 72.5*axis, axis
    # Oblique line nearest the upper right longitudinal edge. For -70 mm
    # the selected point remains inside the solid, as it does to -23 mm.
    axis = np.array([1., -1., 0.])/np.sqrt(2.)
    n = np.array([1., 1., 0.])/np.sqrt(2.)
    for s in APPROACH:
        pos = np.array([40.5, 121.5, 220.]) + (23.+s)*n + 72.5*axis
        yield "edge", s, pos, axis


def check():
    m = mj.MjModel.from_xml_string(XML)
    d = mj.MjData(m)
    for label, travel, midpoint, axis in trials():
        d.qpos[:3] = np.asarray(midpoint) / 1000
        # Quaternion rotating the capsule's +Z axis to a horizontal axis.
        d.qpos[3:7] = np.array([1., -axis[1], axis[0], 0.])/np.sqrt(2.)
        mj.mj_forward(m, d)
        expected = max(travel, -23.)
        guard = 1000*float(capsule_clearance(m, d, "fore", "channel"))
        if abs(guard - expected) > 1.e-7:
            raise ArithmeticError((label, travel, expected, guard))
        native = 1000*float(mj.mj_geomDistance(m, d, m.geom("fore").id,
                                               m.geom("channel").id, 2., None))
        phase = "separated" if travel > 0 else ("surface" if travel > -23 else "axis_inside")
        yield dict(mujoco=mj.__version__, path=label, travel_mm=travel, phase=phase,
                   analytic_mm=expected, guard_mm=round(guard, 6), native_mm=round(native, 6),
                   contacts=d.ncon, wrong_sign=int((native > 0) != (expected > 0)),
                   missed=int(d.ncon == 0 and expected < 0),
                   premature=int(d.ncon > 0 and expected > 0))


if __name__ == "__main__":
    rows = list(check())
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    for phase in ("separated", "surface", "axis_inside"):
        group = [r for r in rows if r["phase"] == phase]
        print(phase, len(group), {k: sum(r[k] for r in group)
                                 for k in ("wrong_sign", "missed", "premature")}, file=sys.stderr)
