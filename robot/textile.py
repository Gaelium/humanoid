"""SI units. Geometry, calibration readings and diagnostics shared by CPU and GPU."""
from dataclasses import dataclass
import csv
import io
import zipfile

import numpy as np

from .ledger import ROOT, digest, hash_file


@dataclass
class Sheet:
    vertices: np.ndarray
    triangles: np.ndarray

    def __post_init__(self):
        v,tri = np.asarray(self.vertices,float),np.asarray(self.triangles,np.int32)
        if v.ndim!=2 or v.shape[1]!=3 or not np.isfinite(v).all():
            raise ValueError("Invalid coordinates")
        if tri.ndim!=2 or tri.shape[1]!=3 or tri.min()<0 or tri.max()>=len(v):
            raise ValueError("Invalid topology")
        p = v[tri]
        area = np.linalg.norm(np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]),axis=1)*.5
        e = np.concatenate((tri[:,[0,1]],tri[:,[1,2]],tri[:,[2,0]]))
        edges,count = np.unique(np.sort(e,axis=1),axis=0,return_counts=True)
        if min(area)<1.e-10 or max(count)>2 or len(np.unique(edges))!=len(v):
            raise ValueError("Unmeshed, degenerate or non-manifold cloth")
        self.vertices,self.triangles,self.edges = v,tri,edges
        self.area = area.sum()
        self.rest = self.lengths(v)
        self.h = np.sqrt(2*self.area/len(tri))
        self.mass_fraction=np.bincount(tri.ravel(),np.repeat(area/3,3))/self.area

    def lengths(self,x):
        return np.linalg.norm(x[self.edges[:,0]]-x[self.edges[:,1]],axis=1)

    def strain(self,x):
        return self.lengths(x)/self.rest-1

    def hash(self):
        return digest(self.vertices.astype("<f8").tobytes()+self.triangles.astype("<i4").tobytes())


def rectangle(shape,size,diagonal="alternate"):
    """Row-major. Shifted flips both diagonals of the alternating pattern."""
    nx,ny=shape
    l,w=size
    if min(nx,ny)<2 or min(l,w)<=0:
        raise ValueError("Invalid sheet size")
    v=np.zeros((nx,ny,3))
    v[:,:,0]=np.linspace(0,l,nx)[:,None]
    v[:,:,1]=np.linspace(0,w,ny)[None,:]
    faces=[]
    for i in range(nx-1):
        for j in range(ny-1):
            k=i*ny+j
            if (diagonal=="forward" or
                (diagonal in ("alternate","shifted") and (i+j)%2==int(diagonal=="shifted"))):
                faces.extend([(k,k+ny,k+ny+1),(k,k+ny+1,k+1)])
            elif diagonal in ("alternate","shifted","reverse"):
                faces.extend([(k,k+ny,k+1),(k+ny,k+ny+1,k+1)])
            else:
                raise ValueError("Unknown diagonal")
    return Sheet(v.reshape(-1,3),faces)


def resample(grid,shape):
    """Bilinear grid interpolation, preserving every endpoint."""
    def along(columns,count):
        n=len(columns)
        u=np.linspace(0,n-1,count)
        i=np.minimum(u.astype(int),n-2)
        return columns[i]+(columns[i+1]-columns[i])*(u-i)[:,None,None]
    return along(along(grid,shape[0]).swapaxes(0,1),shape[1]).swapaxes(0,1).copy()


def table(slot=.120,end=.410,y=.108,front=.307):
    """Same two open rectangular reliefs as the laundry board. Height zero."""
    half=slot/2
    if slot==0:
        end=front
    if half<0 or half>=min(y,.217-y) or not front<=end<.854:
        raise ValueError("Invalid relief")
    boxes=[]
    def slab(lo,hi,left,right):
        if hi>lo:
            boxes.append(((lo+hi)/2,(left+right)/2,-.017,(hi-lo)/2,(right-left)/2,.017))
    slab(end,.854,-.217,.217)
    slab(front,end,-.217,-y-half)
    slab(front,end,-y+half,y-half)
    slab(front,end,y+half,.217)
    return boxes


def signed_box_distances(x,boxes):
    ds=[]
    for box in boxes:
        q=abs(x-np.array(box[:3]))-np.array(box[3:])
        ds.append(np.linalg.norm(np.maximum(q,0.),axis=1)+np.minimum(np.max(q,axis=1),0.))
    return np.min(ds,axis=0)


def probes(points,shape,y=.108,width=.36):
    """Interpolate the two actual leading-edge material lines, even on coarse grids."""
    edge=points[:shape[1]]
    side=np.linspace(-width/2,width/2,shape[1])
    return np.asarray([[np.interp(t,side,x) for x in edge.T] for t in (-y,y)])


ARCHIVE_SHA256="8fa9684e75535d13816b9e1eb6496ac9dd6b428df03a6697b5ca9e0018488942"


def marker_indices(shape,layout):
    stride=[]
    for n,m in zip(shape,layout):
        if n<m or m<2 or (n-1)%(m-1):
            raise ValueError("Marker nodes must coincide")
        stride.append((n-1)//(m-1))
    return np.arange(np.prod(shape),dtype=np.int32).reshape(shape)[::stride[0],::stride[1]].copy()


def markers(trial):
    path=ROOT/".local/data/mocap.zip"
    if not path.is_file() or hash_file(path)!=ARCHIVE_SHA256:
        raise RuntimeError("Run bash scripts/fabric-data.sh for the original measurement archive")
    with zipfile.ZipFile(path) as archive:
        raw=archive.read("Free-hanging/"+trial+".csv")
    lines=list(csv.reader(io.StringIO(raw.decode("utf-8-sig"))))
    fields=dict(zip(lines[0][::2],lines[0][1::2]))
    if fields["Length Units"]!="Meters" or float(fields["Export Frame Rate"])!=120:
        raise ValueError("Unknown mocap units")
    ids=np.asarray(lines[3][2::3],int)
    shape={"A3":(3,4),"A2":(4,5)}[trial.split("_")[1]]
    if sorted(ids)!=list(range(1,np.prod(shape)+1)):
        raise ValueError("Incomplete marker set")
    x=np.array([[float(v) if v else np.nan for v in r] for r in lines[7:] if r],float)
    if not np.allclose(np.diff(x[:,1]),1/120,atol=2e-6):
        raise ValueError("Irregular mocap timing")
    # Original export has Y up. Reorder by marker label, then rows from hanger to hem.
    coords=x[:,2:].reshape(len(x),-1,3)[:,np.argsort(ids)][:,:,[0,2,1]]
    return coords.reshape(len(x),*shape,3),digest(raw)
