"""Independent segment/box control and lever bounds for the moving link points."""
import numpy as np

from .box_native import BAND, PAD
from .co_run import require


def segments(a,b,extent):
    """Exact segment to solid-box distance, signed inside the swept polytope.

    Outside, partition the segment into regions of constant active faces.
    Inside, the supporting planes of the swept box have normals along box
    axes or perpendicular to an edge and the segment.
    """
    require(a.shape == b.shape == extent.shape and a.ndim == 2 and a.shape[1] == 3
            and np.isfinite([a,b,extent]).all() and np.all(extent > 0.))
    delta = b-a
    signed = np.empty(len(a))
    cuts = np.stack((-extent-a,extent-a),axis=1)
    t = np.divide(cuts,delta[:,None,:],out=np.zeros_like(cuts),where=delta[:,None,:] != 0.)
    # A coordinate constant along the line either admits everything or excludes it.
    lo = np.where(delta == 0.,-np.inf,t.min(axis=1)).max(axis=1)
    hi = np.where(delta == 0., np.inf,t.max(axis=1)).min(axis=1)
    through = ((np.maximum(0.,lo) <= np.minimum(1.,hi))
               & ~np.any((delta == 0.) & (np.abs(a) > extent),axis=1))
    if through.any():
        p,q,d,size = (x[through] for x in (a,b,delta,extent))
        axes = np.broadcast_to(np.eye(3),(len(p),3,3))
        cross = np.cross(axes,d[:,None,:])
        norm = np.linalg.norm(cross,axis=2,keepdims=True)
        normalized = np.divide(cross,norm,out=np.zeros_like(cross),where=norm > 0.)
        normals = np.concatenate((axes,normalized),axis=1)
        # Both orientations of each facet. A zero cross product supplies no facet.
        normals = np.concatenate((normals,-normals),axis=1)
        def project(u,vec):
            return np.einsum("nkd,nd->nk",u,vec)
        far = project(abs(normals),size)-np.minimum(project(normals,p),project(normals,q))
        far[~np.any(normals,axis=2)] = np.inf
        signed[through] = -far.min(axis=1)
    if (~through).any():
        p,d,size = (x[~through,None,:] for x in (a,delta,extent))
        cuts = np.sort(np.clip(t[~through].reshape(-1,6),0.,1.),axis=1)
        lo = np.pad(cuts,((0,0),(1,0)))
        hi = np.pad(cuts,((0,0),(0,1)),constant_values=1.)
        mid = p+d*((lo+hi)*.5)[:,:,None]
        normal = np.sign(mid)*(abs(mid) > size)
        slope = (normal != 0.)*d
        den = np.sum(slope**2,axis=-1)
        num = np.sum(slope*(normal*size-p),axis=-1)
        s = np.clip(np.divide(num,den,out=lo.copy(),where=den > 0.),lo,hi)
        dist = np.linalg.norm(np.maximum(0.,np.abs(p+d*s[:,:,None])-size),axis=2)
        signed[~through] = dist.min(axis=1)
    require(np.isfinite(signed).all())
    return signed,through


def reference(d):
    """Independent CPU control using native geom poses, with no model steps."""
    pose = d["pose"]
    arm,panel = d["capsule"],d["panel"]
    size = d["size"][panel]
    radius,half = d["size"][arm,:2].T
    center = pose[:,arm,0]-pose[:,panel,0]
    offset = pose[:,arm,3]*half[None,:,None]
    def local(v):
        return np.einsum("nkij,nkj->nki",pose[:,panel,1:],v)
    a,b = local(center-offset),local(center+offset)
    # Cull only with an expanded AABB of the entire segment in panel coordinates.
    cut = size+radius[:,None]+BAND+PAD
    possible = np.all((np.minimum(a,b) <= cut) & (np.maximum(a,b) >= -cut),axis=2)
    pairs = np.nonzero(possible)
    result = np.full(possible.shape,BAND)
    crosses = np.zeros_like(possible)
    vals,inside = segments(a[pairs],b[pairs],size[pairs[1]])
    result[pairs] = np.minimum(vals-radius[pairs[1]],BAND)
    crosses[pairs] = inside
    missed = (result < 0.) & (d["limbs"] >= 0.)
    spurious = (result >= 0.) & (d["limbs"] < 0.)
    witness = None
    if missed.any():
        i,j = np.argwhere(missed)[0]
        witness = dict(tick=int(i),column=int(j),axis_start=a[i,j].tolist(),axis_end=b[i,j].tolist(),
                       extent=size[j].tolist(),radius=float(radius[j]),native=float(d["limbs"][i,j]),
                       geometric=float(result[i,j]))
    return result,dict(axis_crossings=int(crosses.sum()),unreported=int(missed.sum()),
                       unreported_crossings=int((missed & crosses).sum()),
                       outside_native_contacts=int(spurious.sum()),witness=witness)


def levers(d):
    """Bound world speed of every material point per unit of each varying coordinate."""
    q = d["q"]
    sizes = d["size"]
    reach = np.linalg.norm(sizes,axis=1)
    arms = d["capsule"]
    reach[arms] = sizes[arms,0]+sizes[arms,1]
    coef = np.zeros((len(reach),q.shape[1]))
    norm = np.linalg.norm
    for geom,node in enumerate(d["links"]):
        r = norm(d["gp"][geom])+reach[geom]
        while node:
            parent,start,n = d["body"][node]
            for j in reversed(range(int(start),int(start+n))):
                kind,a = d["joints"][j]
                if kind == 0:
                    require(parent == 0 and n == 1 and
                            np.all(q[:,a+3:a+7] == q[0,a+3:a+7]))
                    coef[geom,a:a+3] += 1.
                elif kind == 2:
                    length = norm(d["axis"][j])
                    coef[geom,a] += length
                    r += length*np.max(np.abs(q[:,a]-d["zero"][a]))
                else:
                    require(kind == 3 and abs(norm(d["axis"][j])-1.) <= 1.e-12)
                    anchor = norm(d["offset"][j])
                    coef[geom,a] += r+anchor
                    r += 2.*anchor
            r += norm(d["bp"][node])
            node = parent
    require(np.isfinite(coef).all() and np.all(coef >= 0.))
    return coef[d["first"]]+coef[d["second"]],coef[d["panel"]]+coef[arms]


def intervals(q,table,coef):
    require(len(q) == len(table) > 1 and coef.shape == (table.shape[1],q.shape[1]))
    travel = np.abs(np.diff(q,axis=0))@coef.T
    return np.minimum(table[1:],table[:-1])-.5*travel
