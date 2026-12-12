"""An explicit CUDA result, driver and EGL check. No CPU fallback in this probe."""
import ctypes as ct
import os

import numpy as np
import warp as wp
import pynvml as nv


@wp.kernel
def step(x: wp.array(dtype=wp.float32)):
    i=wp.tid()
    x[i]=0.5*x[i]+float(i%317)*0.125


def main():
    nv.nvmlInit()
    wp.init()
    dev=wp.get_device("cuda:0")
    assert dev.is_cuda
    import newton
    import mujoco as mj
    import mujoco_warp as mjw
    print("Accelerated environment",wp.__version__,newton.__version__,mj.__version__,mjw.__version__)
    h=nv.nvmlDeviceGetHandleByIndex(0)
    x=wp.zeros(2**22,dtype=wp.float32,device=dev)
    for _ in range(8):
        wp.launch(step,x.size,inputs=[x],device=dev)
    wp.synchronize_device(dev)
    expected=.25*(1-2**-8)*(np.arange(x.size)%317)
    np.testing.assert_array_equal(x.numpy(),expected)
    pid=os.getpid()
    me=next(p for p in nv.nvmlDeviceGetComputeRunningProcesses(h) if p.pid==pid)
    print("Verified",x.size,"values on",x.device,"with NVML process allocation MiB",me.usedGpuMemory/2**20)
    n=ct.c_int()
    assert ct.CDLL("libcuda.so.1").cuDriverGetVersion(ct.byref(n))==0
    print("CUDA driver API",n.value)
    from OpenGL import GL
    from mujoco.egl import GLContext
    ctx=GLContext(96,96)
    ctx.make_current()
    print("EGL",GL.glGetString(GL.GL_RENDERER).decode())
    ctx.free()
    nv.nvmlShutdown()


if __name__=="__main__":
    main()
