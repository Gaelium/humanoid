"""Read a binary STL independently and check topology, units and signed volume."""
import numpy as np

FACET=np.dtype([("normal","<f4",(3,)),("vertices","<f4",(3,3)),("attribute","<u2")])
assert FACET.itemsize==50


def inspect(path):
    with path.open("rb") as f:
        header=f.read(84)
        count=int.from_bytes(header[80:84],"little")
        if len(header)!=84 or path.stat().st_size!=84+50*count or not 4<=count<=1_000_000:
            raise ValueError("Unexpected length or STL format")
        facets=np.fromfile(f,dtype=FACET,count=count)
    t=facets["vertices"].astype(float)
    if not np.all(np.isfinite(t)):
        raise ValueError("Nonfinite vertex")
    # Recenter before integrating signed tetrahedra.
    a,b,c=np.moveaxis(t-t[0,0],1,0)
    n=np.cross(b-a,c-a)
    area=np.linalg.norm(n,axis=1)
    if np.min(area)<1.e-10:
        raise ValueError(f"{path.name} has a degenerate facet")
    if not np.all(np.sum(n*facets["normal"],axis=1)>.999*area):
        raise ValueError(f"{path.name} inconsistent face normals")
    volume=np.einsum("ij,ij->",a,np.cross(b,c))/6.
    if not volume>0.:
        raise ValueError("Faces do not enclose positive volume")
    points,rev=np.unique(t.reshape(-1,3),axis=0,return_inverse=True)
    a=rev.flatten()
    b=np.roll(a.reshape(-1,3),-1,axis=1).ravel()
    edges=np.column_stack((np.minimum(a,b),np.maximum(a,b)))
    keys,rev,counts=np.unique(edges,axis=0,return_inverse=True,return_counts=True)
    orientation=np.bincount(rev.flatten(),weights=np.sign(b-a))
    if not np.all(counts==2) or np.any(orientation):
        raise ValueError(f"{path.name} has an unpaired or nonmanifold edge")
    # At every vertex, incident edges must form exactly one closed fan.
    rings=[{} for _ in points]
    for i,j,k in a.reshape(-1,3):
        for u,v,w in ((i,j,k),(j,k,i),(k,i,j)):
            rings[u][v]=w
    for ring in rings:
        start=next(iter(ring))
        head=start
        for _ in range(len(ring)):
            head=ring.pop(head)
            if head==start:
                break
        if head!=start or ring:
            raise ValueError("Disconnected vertex fan")
    return dict(facets=count,vertices=len(points),euler=len(points)-len(keys)+count,
                volume_mm3=round(volume,6),bounds_mm=np.round([points.min(0),points.max(0)],5).tolist())


def validate(path,volume,bounds):
    d=inspect(path)
    diff=abs(volume-d["volume_mm3"])/volume
    delta=abs(np.array(d["bounds_mm"])-np.array(bounds))
    if diff>.002 or np.max(delta)>.025:
        raise ValueError(f"{path.name} volume or millimetre bounds differ from CAD")
    return dict(d,relative_error=round(diff,8),bound_error_mm=round(np.max(delta),6))
