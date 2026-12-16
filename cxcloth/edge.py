"""Straight-edge contact onset under prescribed motion. Lengths in mm."""
from itertools import product

import numpy as np

EPS = 1.e-8
ERR = np.array(list(product((-2.,0.,2.), (0.,.24,.50))))
CENTER = 3


def grid():
    a,c,b = np.meshgrid(np.arange(10,121)/10.,np.arange(34,81)/40.,np.arange(71)/10.,indexing="ij")
    theta = np.deg2rad(b.ravel())
    return np.column_stack([a.ravel(),c.ravel(),b.ravel(),np.cos(theta),np.sin(theta)])


def vector(designs, errors=ERR):
    stages = np.empty((len(designs),len(errors)),dtype=np.int32)
    leads = np.empty(stages.shape)
    for first in range(0,len(designs),8192):
        rows = slice(first, first+8192)
        a,c,_,u,v = designs[rows].T[:,:,None]
        x = a+errors[:,0]
        z = 31.6-c-27.*u+errors[:,1]
        projection = x*u+z*v
        discriminant = 16.-(z*u-x*v)**2
        outside = projection+np.sqrt(np.maximum(0.,discriminant))
        dx, dz = outside*u-x, z-outside*v
        lower = 5.+z-20.*v
        inboard = np.where(z+20.*v <= 4.,20.,(4.-z)/np.maximum(1.e-15,v))
        late = np.minimum(inboard,outside)
        # When the inboard finger arrives second the outboard must still touch.
        remaining = np.hypot(np.maximum(late*u-x,0.),z-late*v)
        possible = ((discriminant>EPS) & (outside>2.+EPS) & (outside<20.-EPS)
                    & (dx>EPS) & (dz>EPS) & (.78*dx-dz>EPS) & (lower>5.+EPS))
        strict = possible & (lower>5.65+EPS)
        contact = strict & (late>=4.+EPS) & (remaining<=4.+EPS)
        lead = abs(inboard-outside)
        stages[rows] = (possible.astype(np.int32)+strict+contact+(contact & (lead<=2.-EPS)))
        leads[rows] = np.where(contact,lead,0.)
    return stages, leads


def report(designs, stages, leads):
    if (stages.shape != (len(designs),len(ERR)) or leads.shape != stages.shape
            or stages.min()<0 or stages.max()>4 or not np.isfinite(leads).all()):
        raise ValueError("Invalid onset data")
    nominal = stages[:,CENTER]
    pass4 = stages==4
    cover = pass4.reshape(-1,3,3).any(axis=2).all(axis=1)
    keep = cover & (nominal==4)
    count = pass4.sum(axis=1)
    worst = np.where(pass4, leads, 0.).max(axis=1)

    def result(i):
        return dict(aim_mm=float(designs[i,0]), compression_mm=float(designs[i,1]),
                    tilt_deg=float(designs[i,2]), stages=stages[i].tolist(),
                    travel_mm=[float(y) if k>=3 else None for k,y in zip(stages[i],leads[i])],
                    passed=int(count[i]), eligible=bool(keep[i]))

    def best(mask):
        ix = np.flatnonzero(mask)
        if not len(ix):
            return None
        # Round subnanometre ties so machine arithmetic cannot rank a physical setting.
        order = np.lexsort((designs[ix,0],designs[ix,2],designs[ix,1],np.round(worst[ix],9),-count[ix]))
        return result(ix[order[0]])

    controls = []
    for key in ((1.,.85,0.),(11.,1.9,0.),(11.,1.9,3.5),(11.,1.9,5.)):
        i, = np.flatnonzero((designs[:,:3]==key).all(axis=1))
        controls.append(result(i))
    return dict(designs=len(designs), errors=ERR.tolist(), probes=int(stages.size),
                nominal=[int((nominal>=k).sum()) for k in (1,2,3,4)],
                robust=[int((stages>=k).all(axis=1).sum()) for k in (1,2,3,4)],
                eligible=int(keep.sum()), histogram=np.bincount(count,minlength=10).tolist(),
                best=best(keep), nominal_best=best(nominal==4), controls=controls)
