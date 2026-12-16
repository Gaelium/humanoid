"""CUDA first-contact construction with one thread per design and error pair."""
import os
if os.environ.get("CX_GPU_GUARDED") != "1":
    raise RuntimeError("Use cx.device")

import warp as wp


@wp.kernel
def intersection(designs: wp.array2d(dtype=wp.float64), errors: wp.array2d(dtype=wp.float64),
                 scalars: wp.array(dtype=wp.float64), stage: wp.array2d(dtype=wp.int32),
                 lead: wp.array2d(dtype=wp.float64)):
    i, j = wp.tid()
    zero = wp.float64(0)
    eps = scalars[0]
    x = designs[i,0]+errors[j,0]
    u, v = designs[i,3], designs[i,4]
    z = scalars[1]-designs[i,1]-wp.float64(27)*u+errors[j,1]
    stage[i,j] = 0
    lead[i,j] = zero
    depth = z-wp.float64(20)*v
    perp = z*u-x*v
    square = wp.float64(16)-perp*perp
    if depth <= eps or square <= eps:
        return
    outer = x*u+z*v+wp.sqrt(square)
    dx = outer*u-x
    dz = z-outer*v
    if (outer <= wp.float64(2)+eps or outer >= wp.float64(20)-eps
            or dx <= eps or dz <= eps or scalars[2]*dx-dz <= eps):
        return
    stage[i,j] = 1
    if depth <= scalars[3]+eps:
        return
    stage[i,j] = 2
    inside = wp.float64(20)
    if z+wp.float64(20)*v > wp.float64(4):
        if v == zero:
            return
        inside = (wp.float64(4)-z)/v
    last = wp.min(inside,outer)
    if last < wp.float64(4)+eps:
        return
    a = wp.max(zero,last*u-x)
    b = z-last*v
    if wp.sqrt(a*a+b*b) > wp.float64(4)+eps:
        return
    gap = wp.abs(inside-outer)
    lead[i,j] = gap
    stage[i,j] = 3
    if gap <= wp.float64(2)-eps:
        stage[i,j] = 4


class Batch:
    def __init__(self, table, errors):
        wp.init()
        self.device = wp.get_device("cuda:0")
        if not self.device.is_cuda:
            raise RuntimeError("Require physical CUDA")
        wp.set_device(self.device)
        self.start,self.stop = [wp.Event(enable_timing=True) for _ in range(2)]
        self.designs = wp.empty(table.shape,dtype=wp.float64,device=self.device)
        self.errors = wp.empty(errors.shape,dtype=wp.float64,device=self.device)
        self.scalars = wp.empty(4,dtype=wp.float64,device=self.device)
        shape = (len(table),len(errors))
        self.stage = wp.empty(shape,dtype=wp.int32,device=self.device)
        self.lead = wp.empty(shape,dtype=wp.float64,device=self.device)

    def run(self, table, errors, values):
        self.designs.assign(table)
        self.errors.assign(errors)
        self.scalars.assign(values)
        wp.record_event(self.start)
        wp.launch(intersection, self.stage.shape, inputs=[self.designs,self.errors,self.scalars,
                  self.stage,self.lead],device=self.device)
        wp.record_event(self.stop)
        wp.synchronize_device(self.device)
        return (self.stage.numpy(),self.lead.numpy()), wp.get_event_elapsed_time(self.start,self.stop)
