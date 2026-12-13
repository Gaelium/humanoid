"""Order-independent accumulation for Warp shell forces and reaction moments.

FP32 contributions are rounded to 2^-32 SI and summed as signed int64.
Clamp nothing. A nonfinite, oversized or unbounded workload invalidates
the attempt. Only the force reductions change, velocities remain float32.
"""
import warp as wp

SCALE=4294967296.
MAX_TERMS=1<<23


def check_terms(sheet,c,points=0,tips=0):
    # Limit contributions to any one scalar in one integration step.
    # An edge pair emits four vectors, each to a distinct vertex. Sheet
    # rejects collapsed edges. search_edges excludes shared endpoints,
    # so only one vector per candidate can ever reach the same scalar.
    # Even 2**23 terms of magnitude 128 at scale 2**32 fit in 2**62.
    nv=len(sheet.vertices)
    ne=len(sheet.edges)
    nf=len(sheet.triangles)
    cap=int(c.get("ee",48))
    if cap<=0 or cap!=c.get("ee",48) or points<0 or tips<0:
        raise ValueError("Invalid contact population")
    terms=3*nf+4*ne+8*nv+ne*cap+3*points*tips+nv
    if not 0<terms<MAX_TERMS:
        raise ValueError("Unbounded fixed-point accumulation")
    return terms


@wp.func
def quantize(v:float):
    return wp.int64(wp.round(v*SCALE))


@wp.func
def add(f:wp.array(dtype=wp.vec3),i:int,w:wp.vec3,high:wp.array(dtype=float)):
    wp.atomic_add(f,i,w)


@wp.func
def add(f:wp.array(dtype=wp.vec3l),i:int,w:wp.vec3,high:wp.array(dtype=float)):
    if not wp.isfinite(w) or wp.length_sq(w)>16384.:
        high[5]=1.
        high[6]=1.
    else:
        wp.atomic_add(f,i,wp.vec3l(quantize(w[0]),quantize(w[1]),quantize(w[2])))


@wp.func
def read(f:wp.array(dtype=wp.vec3),i:int):
    return f[i]


@wp.func
def read(f:wp.array(dtype=wp.vec3l),i:int):
    return wp.vec3(f[i])/SCALE


@wp.func
def clear(f:wp.array(dtype=wp.vec3),i:int):
    f[i]=wp.vec3()


@wp.func
def clear(f:wp.array(dtype=wp.vec3l),i:int):
    f[i]=wp.vec3l()


@wp.func
def level(f:wp.array2d(dtype=float),i:int,j:int,v:float):
    wp.atomic_add(f,i,j,v)


@wp.func
def level(f:wp.array2d(dtype=wp.float64),i:int,j:int,v:float):
    wp.atomic_add(f,i,j,wp.float64(wp.round(v*SCALE))/wp.float64(SCALE))


@wp.func
def journal(f:wp.array2d(dtype=wp.vec4),i:int,j:int,v:wp.vec4):
    wp.atomic_add(f,i,j,v)


@wp.func
def journal(f:wp.array2d(dtype=wp.vec4d),i:int,j:int,v:wp.vec4):
    scale=16777216.
    fixed=wp.vec4(wp.round(v[0]*scale),wp.round(v[1]*scale),wp.round(v[2]*scale),wp.round(v[3]*scale))
    wp.atomic_add(f,i,j,wp.vec4d(fixed)/wp.float64(scale))
