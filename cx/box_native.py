"""cxbox01. Native comparison on live plate FK with the original Fable narrow phase."""
from contextlib import contextmanager
import json
import sys
import time
from unittest.mock import patch

import numpy as np

from . import twin
from .co_run import ROOT,require,sha
from .feed import save
from .reference import FABLE

BAND = .012
PAD = 1.e-7
CONTROL = "7997b8758258cb15c8fb3d42809d9f005c77b8b9c7fa587304563d91e4cfd1ed"


def result(table):
    return tuple((a,b,float(x).hex()) for (a,b),x in table.items())


def filter_radius(first,second,radius,margin):
    require(np.isfinite(radius).all() and np.min(radius)>=0 and np.isfinite(margin) and margin>0.)
    bound = np.square(radius[first]+radius[second]+margin+PAD)
    def call(pos):
        delta = pos[first]-pos[second]
        return np.flatnonzero(np.einsum("ij,ij->i",delta,delta)<=bound)
    return call


@contextmanager
def restrict(world,ids):
    a,b = world._first,world._second
    first,second = a[ids],b[ids]
    try:
        world._first,world._second = first,second
        yield
    finally:
        world._first,world._second = a,b


def prepare():
    import mujoco as mj
    from . import frozen,rigid
    from robot import home_view
    require(mj.__version__=="3.3.7")
    subset = frozen.activate()
    from fable.skills_bimanual import ExactWorld,settings
    ref,arrays = rigid.states()
    case = dict(task="plate",cell="room",mode="A",seed=610420,camera_mount="right")
    scene = home_view.environment(case)
    _,model,data,xml = home_view.initial(case,scene)
    world = ExactWorld(settings(case,scene),BAND)
    require(ref["xml"]==sha(xml.encode()) and rigid.inventory(world.m)==rigid.inventory(model))
    for k in ("body_pos","geom_size","geom_pos","geom_quat","geom_rbound","jnt_qposadr",
              "geom_type","geom_contype","geom_conaffinity","geom_bodyid"):
        np.testing.assert_array_equal(getattr(model,k),getattr(world.m,k))
    pose = []
    for q in arrays["qpos"]:
        for m,d in ((model,data),(world.m,world.v)):
            d.qpos[:] = q
            mj.mj_forward(m,d)
        np.testing.assert_array_equal(data.geom_xpos,world.v.geom_xpos)
        np.testing.assert_array_equal(data.geom_xmat,world.v.geom_xmat)
        pose.append(np.concatenate([data.geom_xpos[:,None,:],data.geom_xmat.reshape(-1,3,3).transpose(0,2,1)],axis=1))
    a,b = world._first,world._second
    require(len(a)==len(b)>0 and np.all(a<b))
    boxes = np.unique(np.r_[a,b])
    np.testing.assert_allclose(np.linalg.norm(world.m.geom_size[boxes],axis=1),
                               world.m.geom_rbound[boxes],rtol=1.e-13,atol=1.e-13)
    info = dict(fable=FABLE,subset=subset,fixture=ref,world=sha(world.xml.encode()))
    return world,arrays["qpos"],np.stack(pose),info


def compare(world,states,mask=None,*,screen=None):
    import mujoco as mj
    n,dim = len(states),len(world._first)
    require(screen is None or mask is None)
    safe = screen if screen is not None else filter_radius(world._first,world._second,world.m.geom_rbound,BAND)
    lookup = {(int(i),int(j)):k for k,(i,j) in enumerate(zip(world._first,world._second,strict=True))}
    require(len(lookup)==dim)
    golden = np.zeros((n,dim),dtype=np.uint8)
    tables,stats = [],[]
    if mask is not None:
        require(mask.shape==golden.shape and ((mask==0)|(mask==1)).all())
    for index,q in enumerate(states):
        world.v.qpos[:] = q
        mj.mj_forward(world.m,world.v)
        def checked():
            return world.near_boxes()
        def reduced():
            ids = safe(world.v.geom_xpos) if mask is None else np.flatnonzero(mask[index])
            with restrict(world,ids):
                d = world.near_boxes()
            return d,len(ids)
        def group(function):
            cpu = time.process_time_ns()
            for _ in range(4):
                data = function()
            return data,(time.process_time_ns()-cpu)/4000.
        if index%2==0:
            base,t0 = group(checked)
            (trial,count),t1 = group(reduced)
        else:
            (trial,count),t1 = group(reduced)
            base,t0 = group(checked)
        require(result(base)==result(trial),"A pair or gap changed")
        tables.append(result(base))
        for pair in base:
            golden[index,lookup[pair]] = 1
        stats.append((len(base),count,t0,t1))
    summary = np.asarray(stats)
    exact = sha(json.dumps(tables,separators=(",",":")).encode())
    return golden,dict(frames=n,per_frame=dim,all_pairs=n*dim,kept=int(summary[:,1].sum()),
         native_near=int(golden.sum()),ordered_hash=exact,pair_hash=sha(golden.tobytes()),
         cpu_us_native=float(summary[:,2].mean()),cpu_us_checked=float(summary[:,3].mean()),
         cpu_ratio=float(summary[:,2].sum()/summary[:,3].sum()),checks_per_state=4)


def run(folder):
    twin.prepare(folder,"boxes")
    begin = time.time()
    world,states,pose,proof = prepare()
    start = time.time()
    golden,report = compare(world,states)
    end = time.time()
    require(pose.shape==(64,world.m.ngeom,4,3) and np.isfinite(pose).all())
    p = folder/"geometry.npz"
    with p.open("xb") as f:
        np.savez(f,pose=pose,size=world.m.geom_size,radius=world.m.geom_rbound,
                 first=world._first.astype(np.int32),second=world._second.astype(np.int32),near=golden)
    save(folder/"result.json",dict(name="boxes",batch="cxbox01",begin=begin,start=start,end=end,
         band=BAND,expansion=PAD,data_sha256=sha(p.read_bytes()),inputs=proof,comparison=report,
         protocol=sha((ROOT/"cx/BOX.md").read_bytes()),additional_task_rows=0))


if __name__=="__main__":
    name, = sys.argv[1:]
    if name=="boxes":
        data = (ROOT/"cx/results/cxtwin01_drawer.json").read_bytes()
        require(sha(data)==CONTROL and json.loads(data)["eligible"])
        with patch.dict(twin.TASKS,boxes=("cx.box_native",360.)):
            twin.launch(name)
    else:
        run(twin.BASE/name)
