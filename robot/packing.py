"""Static folded envelope check, distinct from a collision-free folding path."""
import numpy as np
import mujoco as mj

from .machine import Build, TWIN
from .ledger import digest


def solve(c, row, capture=None):
    b = Build(TWIN)
    b.base([(1,[.5,.15,.62,0,0,0]),(-1,[.5,-.15,.82,0,0,0])],.005)
    m,v,xml = b.create()
    for side,tag in b.arms:
        for axis,q in zip(("shoulder","elbow","yaw","pitch"),
                          [.25*side,-2.70*side,2.45*side,-1.4]):
            v.joint(tag+axis).qpos[0] = q
    mj.mj_forward(m,v)
    width = 0
    for i in range(1,m.ngeom):
        rotation = v.geom_xmat[i].reshape(3,3)
        center = v.geom_xpos[i]+rotation@m.geom_aabb[i,:3]
        half = np.abs(rotation)@m.geom_aabb[i,3:]
        width = max(width,2*(abs(center[1])+half[1]))
    pairs = [(m.geom(a).name,m.geom(b).name) for a,b in v.contact.geom
             if m.geom("floor").id not in (a,b)]
    spare = (c["door"]-width)/2
    events = (["self_collision"] if pairs else []) + (["clearance"] if spare<.05 else [])
    row.update(metrics=dict(width_mm=width*1000,side_mm=spare*1000,contact_pairs=pairs,
                    boom_fixed_width_mm=2*(.18+.345+.030)*1000),
               outcome="fail" if events else "pass", events=events,
               cause="geometry" if events else "none", assets_sha256=digest(xml.encode()))
