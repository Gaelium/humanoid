"""Common rigid envelope of each general-purpose finger, dimensions in metres."""
from functools import lru_cache
import numpy as np

HALF=np.array([.029,.008,.052])
RADIUS=.008
SEGMENTS=32
STEP=.018
STRIP=.044


@lru_cache(maxsize=16)
def swept_mesh(half):
    """Inscribed film mesh of a ball swept over a central YZ rectangle or line."""
    from scipy.spatial import ConvexHull
    radius=half[0]
    core=np.array(half)-radius
    if radius<=0 or core[1]<=0 or core[2]<0:
        raise ValueError("Inconsistent swept shape")
    phi,theta=np.meshgrid(np.linspace(0.,.5*np.pi,17),np.linspace(0.,.5*np.pi,17))
    patch=radius*np.stack([np.cos(theta)*np.cos(phi),np.cos(theta)*np.sin(phi),
                          np.sin(theta)],axis=-1).reshape(-1,3)
    signs=2*np.indices((2,2,2)).reshape(3,-1).T-1
    vertices=np.unique(np.round(((patch+core)*signs[:,None]).reshape(-1,3),14),axis=0)
    hull=ConvexHull(vertices)
    faces=hull.simplices.copy()
    a,b,c=vertices[faces].transpose(1,0,2)
    flip=np.einsum("ij,ij->i",np.cross(b-a,c-a),a)<0.
    faces[flip]=faces[flip,::-1]
    return vertices,faces


def profile(shape):
    """Counterclockwise planform in the wrist frame. Local X points away from the palm."""
    x,y,_=HALF
    if shape=="flat_mesh":
        return np.array([[-x,-y],[x,-y],[x,y],[-x,y]])
    if shape!="round":
        raise ValueError(shape)
    theta=np.linspace(-np.pi/2,np.pi/2,SEGMENTS+1)
    nose=np.column_stack([x-RADIUS+RADIUS*np.cos(theta),RADIUS*np.sin(theta)])
    return np.vstack([[-x,-y],nose,[-x,y]])


def half_span(span):
    if not .020<=span<=.104:
        raise ValueError("Pad span outside the evaluated jaw envelope")
    return span*.5


def step_length(value):
    if not RADIUS<value<=.025:
        raise ValueError("Need a straight strip ahead of a load-bearing heel")
    return value


def solid(shape,span=.104,short=False,step=STEP):
    p=profile(shape)
    if short:
        if shape!="round":
            raise ValueError("The stepped tip uses the R8 profile")
        p[[0,-1],0]=HALF[0]-step_length(step)
    n=len(p)
    z=half_span(span)
    v=np.column_stack([np.vstack([p,p]),np.repeat([-z,z],n)])
    faces=[]
    for i in range(n):
        j=(i+1)%n
        faces.extend([(i,j,j+n),(i,j+n,i+n)])
    for j in range(1,n-1):
        faces.extend([(0,j+1,j),(n,n+j,n+j+1)])
    return v,np.array(faces,dtype=int)


def mesh_asset(shape,span=.104,short=False,step=STEP):
    v,f=solid(shape,span,short,step)
    xyz=" ".join(f"{k:.12g}" for k in v.ravel())
    faces=" ".join(str(i) for i in f.ravel())
    return f'<mesh name="general_pad" vertex="{xyz}" face="{faces}"/>'


def aliases(model):
    """One skin can have multiple collision primitives and still has one tactile channel."""
    ids={}
    for i in range(model.ngeom):
        name=model.geom(i).name
        if name[:2] in ("al","ar","bl","br") and name[2:] in ("nose","strip"):
            ref,body=model.geom(name[:2]+"pad").id,model.geom_bodyid[i]
            # A sprung toe rides on a body of its own, a child of the finger.
            if model.geom_bodyid[ref] not in (body,model.body_parentid[body]):
                raise ValueError("A tip collision must belong to its finger")
            ids[i]=ref
    return ids


def pair(tag,key,sign,p,curved,color,span=.104):
    """Preserve mesh inertia and visible exterior with two analytical contact solids."""
    stem=tag+key
    y=.008*sign
    z=".052" if span==.104 else str(half_span(span))
    vis=(f'<geom name="{stem}skin" type="mesh" mesh="general_pad" mass=".065" '
         f'pos="{p} {y} 0" contype="0" conaffinity="0" rgba="{color}"/>')
    spec='mass="0" rgba="0 0 0 0" condim="4" friction=".85 .004 .0001"'
    flat=f'<geom type="box" name="{stem}pad" pos="{p-.004} {y} 0" size=".025 .008 {z}" {spec}/>'
    if curved:
        end=f'<geom type="cylinder" name="{stem}nose" pos="{p+.021} {y} 0" size=".008 {z}" {spec}/>'
    else:
        end=f'<geom type="box" name="{stem}nose" pos="{p+.025} {y} 0" size=".004 .008 {z}" {spec}/>'
    return vis+flat+end


def strip_width(value):
    if not .020<=value<2.*HALF[2]:
        raise ValueError("A stepped strip must fit inside the broad heel")
    return value


def stepped(tag,key,sign,p,color,step=STEP,width=STRIP):
    """Two bearing widths. A narrow distal semicircle and a full-width rear block."""
    step_length(step)
    strip_width(width)
    stem=tag+key
    y=HALF[1]*sign
    wide=(2.*HALF[0]-step)*2.*HALF[1]*2.*HALF[2]
    narrow=((step-RADIUS)*2.*RADIUS+.5*np.pi*RADIUS**2)*width
    heel=.065*wide/(wide+narrow)
    props='condim="4" friction=".85 .004 .0001"'
    base=(f'<geom type="box" name="{stem}pad" pos="{p-.5*step} {y} 0" '
          f'size="{HALF[0]-.5*step} .008 .052" mass="{heel}" rgba="{color}" {props}/>')
    skin=(f'<geom name="{stem}skin" type="mesh" mesh="general_pad" mass="{.065-heel}" '
          f'pos="{p} {y} 0" contype="0" conaffinity="0" rgba="{color}"/>')
    spec=f'mass="0" rgba="0 0 0 0" {props}'
    half=(step-RADIUS)*.5
    x=p+HALF[0]-RADIUS
    stripe=(f'<geom type="box" name="{stem}strip" pos="{x-half} {y} 0" '
            f'size="{half} .008 {width*.5}" {spec}/>')
    nose=(f'<geom type="cylinder" name="{stem}nose" pos="{x} {y} 0" '
          f'size=".008 {width*.5}" {spec}/>')
    return base+skin+stripe+nose
