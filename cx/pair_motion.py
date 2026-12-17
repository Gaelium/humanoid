"""Two-arm optimizations derived from Bimanual.rigid and ExactWorld.near_boxes.

Fable 9824e719022a6a34198d291a9e92998af14a4aaa, fable/skills_bimanual.py.
Keep the original transforms, first failure, sampling, and ordered exact gap calculation.
The filter never bypasses a physical contact, execution check or feedback loop.
"""
from collections import Counter

import numpy as np

from . import box_planes
from .box_native import restrict,result
from .co_run import require


def rigid(skill,engine,rels,art0,art1,branches,base):
    """Vectorize independent inverse kinematics while retaining the scalar hold transforms."""
    delta = np.asarray(art1,float)-np.asarray(art0,float)
    travel = max(np.linalg.norm(delta[:3]),.30*abs(delta[3]))
    for fine in engine.FINER:
        n = max(2,int(np.ceil(travel/engine.STEP)))*fine
        poses = np.asarray([art0+s*delta for s in np.linspace(0.,1.,n+1)])
        out = np.empty((n+1,2,6))
        margins = np.empty((n+1,2))
        for i,tag in enumerate("ab"):
            points = np.array([engine.placed(rels[i],p) for p in poses])
            out[:,i],margins[:,i] = engine.kin.inverse(skill.w.arms[tag],points,(base,0.,0.),branches[i])
        require(np.isfinite(out).all() and np.isfinite(margins).all(),"Invalid joint sample")
        failed = np.flatnonzero(margins<engine.REACH)
        if len(failed):
            return None,("reach","ab"[failed[0]%2])
        frames,why = skill.joined(out)
        if frames is not None:
            break
    return frames,why


def same(left,right):
    a,why = left
    b,reason = right
    return (why==reason and ((a is None and b is None) or
            (a is not None and b is not None and a.shape==b.shape and
             a.dtype==b.dtype and a.tobytes()==b.tobytes())))


def install(skill,fn,*,vector=True,shadow=False):
    """Scope replacement to one constructed planning instance, including its original world."""
    from fable import skills_bimanual as engine
    require(type(skill) is engine.Bimanual and type(skill.w) is engine.ExactWorld
            and not hasattr(skill,"pair_stats"))
    w = skill.w
    m,v = w.m,w.v
    first,second = w._first,w._second
    boxes = np.unique(np.r_[first,second])
    require(np.all(w.box[boxes]) and np.max(np.abs(
            np.linalg.norm(m.geom_size[boxes],axis=1)-m.geom_rbound[boxes]))<1.e-12)
    band = w.margin
    pick = box_planes.select(fn,first,second,m.geom_size,m.geom_rbound,v.geom_xpos,v.geom_xmat,band)
    near,carry = w.near_boxes,skill.rigid
    stats = Counter()

    def screened():
        require(w.m is m and w.v is v and w._first is first and w._second is second and w.margin==band)
        ids = pick(v.geom_xpos)
        with restrict(w,ids):
            answer = near()
        if shadow:
            require(result(answer)==result(near()),"A gap or ordering changed")
        stats.update(calls=1,pairs=len(first),kept=len(ids),near=len(answer))
        return answer

    def batched(rels,art0,art1,branches,base):
        out = rigid(skill,engine,rels,art0,art1,branches,base)
        if shadow:
            require(same(out,carry(rels,art0,art1,branches,base)),"Rigid samples changed")
        stats["rigid"] += 1
        return out

    w.near_boxes = screened
    if vector:
        skill.rigid = batched
    skill.pair_stats = stats
    return stats
