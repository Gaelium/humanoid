"""Static local refinement in material coordinates for the acquisition benchmark.

Lengths in the tree are integer mm. Vertices are shared across leaf cells.
Fan triangulation is confined to transition cells with hanging midpoints.
"""
import numpy as np
from .textile import Sheet


def contact_sheet(c):
    pitch=c["focus_mm"]
    L,W=np.rint(np.asarray(c["size"])*1000).astype(int)
    if (pitch not in (1,2,4) or min(L,W)<=0 or L%4 or W%4 or
            not np.allclose(c["size"],[L*.001,W*.001],rtol=0,atol=1e-10)
            or list(c["mesh"])!=[1+L//4,1+W//4]):
        raise ValueError("Need a 4 mm background with 1, 2 or 4 mm pitch under the fingers")
    if c.get("patch_audit") or c.get("slack") or any(c.get("shift",())):
        raise ValueError("Local refinement requires a registered flat and aligned rest pattern")
    diagonal=c.get("diagonal","alternate")
    if diagonal not in ("alternate","shifted"):
        raise ValueError("Use an alternating pattern")
    x0,y0=np.asarray(c["center"])*1000+[L/2,W/2]
    a,b=c.get("window_mm",(38,40))
    if not (0<=x0<=L and 0<=y0<=W and a>0 and b>0):
        raise ValueError("Window must be centered on material")
    cells=[]
    vertices={}
    def vid(point):
        return vertices.setdefault(point,len(vertices))

    def split(x,y,h):
        # Leave a halo wide enough to prevent 4:1 jumps between neighbors.
        margin=8 if h==4 and pitch==1 else 0
        if h>pitch and (abs(x+h/2-x0)<a+margin+h/2 and abs(y+h/2-y0)<b+margin+h/2):
            k=h//2
            for i in (0,k):
                for j in (0,k):
                    split(x+i,y+j,k)
        else:
            corners=((x,y),(x+h,y),(x+h,y+h),(x,y+h))
            for p in corners:
                vid(p)
            cells.append((x,y,h,corners))

    for x in range(0,L,4):
        for y in range(0,W,4):
            split(x,y,4)

    faces=[]
    boundary=set(vertices)
    for x,y,h,corners in cells:
        ring=[]
        for p,q in zip(corners,corners[1:]+corners[:1]):
            ring.append(vid(p))
            if h>1:
                mid=((p[0]+q[0])//2,(p[1]+q[1])//2)
                if mid in boundary:
                    ring.append(vid(mid))
        if len(ring)>4:
            center=vid((x+h//2,y+h//2))
            faces.extend((center,p,q) for p,q in zip(ring,ring[1:]+ring[:1]))
        else:
            p,q,r,s=ring
            if (x//h+y//h)%2==int(diagonal=="shifted"):
                faces.extend(((p,q,r),(p,r,s)))
            else:
                faces.extend(((p,q,s),(q,r,s)))
    points=np.zeros((len(vertices),3))
    points[:,:2]=np.array(list(vertices))*.001
    return Sheet(points,faces)
