"""Flat orthogonal cuts. Millimetre pattern definitions and SI mechanics."""
from collections import defaultdict
from dataclasses import dataclass

import numpy as np

from .ledger import canonical,digest
from .textile import Sheet,rectangle

# Bounding rectangles and removed rectangles in (x0, x1, y0, y1) mm.
CUTS={
    "tee":((-160,160,-200,200),((-160,60,-200,-120),(-160,60,120,200),(130,160,-50,50))),
    "pants":((-200,200,-140,140),((-200,60,-20,20),)),
}


def boundary(item,x,y):
    """Label an exposed edge by its midpoint in original pattern coordinates."""
    if item=="tee":
        if x==-160:
            return "hem"
        if abs(y)==200:
            return "sleeve_left" if y>0 else "sleeve_right"
        if x>=130 and abs(y)<=50:
            return "neck"
        if x==160:
            return "join_shoulder"
        return "join_underarm" if x==60 else "join_side"
    if item=="pants":
        if x==200:
            return "waist"
        if x==-200:
            return "ankle_left" if y>0 else "ankle_right"
        return "join_outer" if abs(y)==140 else "join_inseam"
    raise ValueError("Unregistered pattern")


def connected(arcs):
    links=defaultdict(set)
    for a,b in arcs:
        links[a].add(b)
        links[b].add(a)
    groups=[]
    unseen=set(links)
    while unseen:
        head=min(unseen)
        found=set()
        border={head}
        while border:
            found.update(border)
            border={j for i in border for j in links[i]}-found
        unseen-=found
        groups.append(found)
    return groups


@dataclass
class Pattern:
    item:str
    pitch_mm:int
    scale:float
    panel:Sheet
    edges:dict

    @property
    def n(self):
        return len(self.panel.vertices)

    def rim(self,name):
        return np.unique(self.edges[name])

    @property
    def seam(self):
        """Vertex areas along stitched perimeter, in metres of sewn line."""
        nodal=np.zeros(self.n)
        p=self.panel.vertices
        for key,edges in self.edges.items():
            if key.startswith("join_"):
                length=np.linalg.norm(p[edges[:,1]]-p[edges[:,0]],axis=1)
                np.add.at(nodal,edges.ravel(),np.repeat(.5*length,2))
        ids=np.flatnonzero(nodal)
        return ids,nodal[ids]

    def lengths(self):
        p=self.panel.vertices
        return {k:float(np.linalg.norm(p[a[:,0]]-p[a[:,1]],axis=1).sum()) for k,a in self.edges.items()}

    def assembly(self,sewn):
        """Topology only. Elastic links are distinct from welded material points."""
        t=self.panel.edges
        ids,_=self.seam
        z=np.column_stack((ids,ids+self.n)) if sewn else np.empty((0,2),dtype=int)
        pieces=connected(np.vstack((t,t+self.n,z)))
        exposed=np.vstack([e for name,e in self.edges.items() if not (sewn and name.startswith("join_"))])
        # Connect two open boundaries only at their stitched endpoints.
        ends=np.intersect1d(exposed,ids) if sewn else np.array([],dtype=int)
        edges=np.vstack((exposed,exposed+self.n,np.column_stack((ends,ends+self.n))))
        assert np.all(np.unique(edges,return_counts=True)[1]==2)
        ports=connected(edges)
        return len(pieces),len(ports)

    def panels(self,radius,offset=(0.,0.)):
        if radius<=0.:
            raise ValueError("A cloth contact radius is required")
        p,t=self.panel.vertices,self.panel.triangles
        # Material Z labels two charts only. Keep unlike panels eligible for
        # all self contacts. Membrane and hinge rests are intrinsic per panel.
        sheet=Sheet(np.vstack([p,p+[0.,0.,1.]]),np.vstack([t,t+self.n]))
        x=p+[*offset,radius+.00035]
        return sheet,np.vstack([x,x+[0.,0.,2.*radius]])

    def identity(self):
        return digest(canonical(dict(chart=self.panel.hash(),features={
            k:edges.tolist() for k,edges in self.edges.items()})).encode())


def cut(item,pitch_mm,phase="alternate",scale=1.):
    if (item not in CUTS or pitch_mm not in (5,10) or phase not in ("alternate","shifted")
            or scale not in (1.,1.5,2.)):
        raise ValueError("Unregistered material grid or cut")
    bounds,holes=CUTS[item]
    if any(abs(n*scale/pitch_mm-round(n*scale/pitch_mm))>1.e-9 for b in (bounds,*holes) for n in b):
        raise ValueError("Pitch must resolve every cut exactly")
    x0,x1,y0,y1=bounds
    size=np.array([x1-x0,y1-y0])
    mesh=np.rint(size*scale/pitch_mm).astype(int)+1
    ref=rectangle(mesh,size*.001*scale,phase)
    xy=ref.vertices[:,:2]*1000./scale+np.array([x0,y0])
    # Every boundary lies on a full grid line. Whole cells are removed.
    x,y=xy[ref.triangles].mean(axis=1).T
    keep=np.ones(len(x),bool)
    for a,b,c,d in holes:
        keep&=~((x>a)&(x<b)&(y>c)&(y<d))
    used,idx=np.unique(ref.triangles[keep].ravel(),return_inverse=True)
    mm=np.rint(xy[used]*scale).astype(int)
    assert np.allclose(mm,xy[used]*scale,atol=1.e-9)
    panel=Sheet(.001*np.column_stack((mm,np.zeros(len(mm)))),idx.reshape(-1,3))
    ts=panel.triangles
    e=np.vstack([ts[:,[0,1]],ts[:,[1,2]],ts[:,[2,0]]])
    sides,n=np.unique(np.sort(e,axis=1),axis=0,return_counts=True)
    outside=sides[n==1]
    segments=defaultdict(list)
    for edge in outside:
        x,y=mm[edge].mean(axis=0)/scale
        segments[boundary(item,x,y)].append(edge)
    grouped={k:np.asarray(v,dtype=np.int32) for k,v in sorted(segments.items())}
    return Pattern(item,pitch_mm,scale,panel,grouped)


def links(pattern,stiffness):
    ids,lengths=pattern.seam
    ends=np.column_stack((ids,ids+pattern.n)).astype(np.int32)
    return ends,lengths*stiffness


def law(d,v,k,free,tau):
    """Double-precision link force acting on the lower-index endpoint."""
    r=np.linalg.norm(d,axis=1)
    unit=d/np.maximum(1.e-15,r[:,None])
    extension=np.maximum(r-free,0.)
    speed=np.sum(unit*v,axis=1)
    tension=np.where(r>free,k*np.maximum(extension+tau*speed,0.),0.)
    return unit*tension[:,None],.5*np.sum(k*extension**2)
