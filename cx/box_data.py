"""Read back geometry in either isolated environment. No MuJoCo or CUDA at import."""
import json
from pathlib import Path

import numpy as np

from .box_native import BAND,PAD
from .co_run import require,ROOT,sha
from .co_report import read


def extract(folder):
    r = json.loads(read(folder/"result.json"))
    p = folder/"geometry.npz"
    require(r["batch"]=="cxbox01" and r["band"]==BAND and r["expansion"]==PAD and
            r["data_sha256"]==sha(read(p)) and r["protocol"]==sha(read(ROOT/"cx/BOX.md")))
    with np.load(p,allow_pickle=False) as f:
        info = {k:f[k] for k in f.files}
    validate(info)
    require(sha(info["near"].tobytes())==r["comparison"]["pair_hash"] and len(info["pose"])==64)
    return r,info


def validate(d):
    require(set(d)=={"pose","first","second","size","radius","near"})
    p,a,b,z,r,n = (d[k] for k in ("pose","first","second","size","radius","near"))
    require(p.ndim==4 and p.shape[2:]==(4,3) and z.shape==(p.shape[1],3) and r.shape==(len(z),)
            and a.dtype==b.dtype==np.int32 and a.ndim==1 and a.shape==b.shape and len(a)>0 and
            np.all(a>=0) and np.all(a<b) and np.all(b<len(z)) and
            all(x.dtype==np.float64 and np.isfinite(x).all() for x in (p,z,r)) and
            n.shape==(len(p),len(a)) and ((n==0)|(n==1)).all() and (z>=0).all() and (r>=0.).all())
    boxes = np.unique(np.r_[a,b])
    axes = p[:,boxes,1:]
    require(np.max(np.abs(axes@axes.swapaxes(-1,-2)-np.eye(3)))<1.e-12 and
            np.max(np.abs(np.linalg.norm(z[boxes],axis=1)-r[boxes]))<1.e-12 and
            np.max(np.abs(p[:,boxes]))<100.)


def stress():
    """Two unit-frame or rotated boxes. Analytic face gaps along the first x-axis."""
    size = np.array([[.04,.07,.11],[.08,.03,.02]])
    pose,near = [],[]
    for yaw in (0.,1.e-9,.3,.5*np.pi):
        c,s = np.cos(yaw),np.sin(yaw)
        right = np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])
        reach = size[0,0]+np.abs(right[:,0])@size[1]
        for gap in (-.001,0.,BAND-PAD,BAND,BAND+.5*PAD,BAND+2.*PAD,.1):
            pose.append([[np.zeros(3),*np.eye(3)],[[reach+gap,0.,0.],*right]])
            near.append([int(gap<=BAND)])
    d = dict(pose=np.asarray(pose),first=np.array([0],dtype=np.int32),
             second=np.array([1],dtype=np.int32),size=size,radius=np.linalg.norm(size,axis=1),
             near=np.asarray(near,dtype=np.uint8))
    validate(d)
    return d


def screened(d,mask):
    validate(d)
    require(mask.shape==d["near"].shape and np.all((mask==0)|(mask==1)))
    missed = (d["near"]==1)&(mask==0)
    return dict(omitted=int(missed.sum()),retained=int(mask.sum()),total=mask.size,
                mask_sha256=sha(mask.astype(np.uint8).tobytes()))
