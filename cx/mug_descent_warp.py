"""One signed axial comparison on the existing device features. No reference labels."""
import os
import numpy as np
import warp as wp
from .co_run import require


@wp.kernel
def heights(y: wp.array2d(dtype=wp.float64), out: wp.array(dtype=wp.float64)):
    i = wp.tid()
    w, x, b, z = y[i,3], y[i,4], y[i,5], y[i,6]
    u = (y[i,7]+y[i,10])*wp.float64(.5)-y[i,0]
    v = (y[i,8]+y[i,11])*wp.float64(.5)-y[i,1]
    h = (y[i,9]+y[i,12])*wp.float64(.5)-y[i,2]
    n = w*w+x*x+b*b+z*z
    # Third column of the mug rotation, normalized before projection.
    out[i] = (wp.float64(2.)*(u*(x*z+w*b)+v*(b*z-w*x))+h*(w*w-x*x-b*b+z*z))*wp.float64(1000.)/n


@wp.kernel
def signed(z: wp.array(dtype=wp.float64), ids: wp.array2d(dtype=int),
           out: wp.array2d(dtype=wp.float64)):
    i = wp.tid()
    dz = z[ids[i,0]]-z[ids[i,1]]
    out[i,0] = dz
    out[i,1] = wp.float64(int(dz > wp.float64(.25))-int(dz < wp.float64(-.25)))


def project(features, now, late, dev="cuda:0"):
    require((dev=="cuda:0" and os.environ.get("CX_GPU_GUARDED")=="1"
             and os.environ.get("CUDA_VISIBLE_DEVICES")=="0") or
            (dev=="cpu" and os.environ.get("CUDA_VISIBLE_DEVICES")==""))
    n = len(features)
    require(0 < n <= 913 and features.shape==(n,25) and features.dtype==np.float64
            and np.isfinite(features).all() and np.all(abs(np.linalg.norm(features[:,3:7],axis=1)-1.)<.001)
            and len(now)==len(late)+1 and len(late)>0)
    ids = np.column_stack((now[1:],late))
    require(np.issubdtype(ids.dtype,np.integer) and ids.min()>=0 and ids.max()<n)
    x = wp.array(features,dtype=wp.float64,device=dev)
    index = wp.array(ids.astype(np.int32),dtype=wp.int32,device=dev)
    z = wp.empty(n,dtype=wp.float64,device=dev)
    delta = wp.empty((len(late),2),dtype=wp.float64,device=dev)
    wp.launch(heights,n,inputs=[x,z],device=dev)
    wp.launch(signed,len(late),inputs=[z,index,delta],device=dev)
    return z.numpy().copy(),delta.numpy().copy()
