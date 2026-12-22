"""Optical reconstruction, branch admission and room collision checks on the same proposal."""
import json
import os
import time

from .co_run import require
require(os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")

import numpy as np
import warp as wp

from . import box_data, combine, frozen, ik_bench, ik_panel, mug_routes, place
from . import route_control, routes_warp, trajectory_boxes, trajectory_warp
from .co_report import read
from .reference import sha


@wp.kernel
def project(image: wp.array(dtype=wp.uint16),rays: wp.array(dtype=wp.vec3d),unit: wp.float64,
            delta: wp.array(dtype=wp.vec3d)):
    i = wp.tid()
    delta[i] = rays[i]*(wp.float64(image[i])*unit)


@wp.kernel
def translate(delta: wp.array(dtype=wp.vec3d),eye: wp.vec3d,points: wp.array(dtype=wp.vec3d)):
    i = wp.tid()
    points[i] = eye+delta[i]


class Camera:
    """Use the calibrated optical-depth model and the native component order."""
    def __init__(self,camera,frame,dev):
        self.width,self.height = camera.width,camera.height
        require(frame.dtype == np.uint16 and frame.shape == (self.height,self.width))
        self.calibration,self.frame = camera,frame
        self.raw = wp.empty(frame.size,dtype=wp.uint16,device=dev)
        self.rays = wp.array(camera.rays,dtype=wp.vec3d,device=dev)
        self.delta = wp.empty(frame.size,dtype=wp.vec3d,device=dev)
        self.output = wp.empty_like(self.delta)
        self.dev = dev
        self.calls = 0

    def compute(self):
        self.raw.assign(self.frame.ravel())
        wp.launch(project,self.frame.size,inputs=[self.raw,self.rays,.001,self.delta],device=self.dev)
        # A kernel boundary preserves the rounding of multiply before addition.
        wp.launch(translate,self.frame.size,inputs=[self.delta,wp.vec3d(*self.calibration.eye),self.output],
                  device=self.dev)
        wp.synchronize_device(self.dev)
        self.xyz = self.output.numpy()[self.frame.ravel()>0]
        require(np.isfinite(self.xyz).all() and len(self.xyz) > 0)
        self.xyz.flags.writeable = False
        return sha(self.xyz.tobytes())

    def cloud(self,image):
        require(np.array_equal(image,self.frame) and image.dtype == self.frame.dtype)
        self.calls += 1
        return self.xyz


def run(folder):
    from robot import home_view
    from robot.ledger import canonical
    from robot.telemetry import Meter
    import mujoco as mj
    meter = Meter(2048)
    dev = meter.dev
    raw = read(place.OUT/"control.json")
    control = json.loads(raw)
    require(control["batch"] == place.BATCH and not control["refused"] and mj.__version__ == "4.1.0"
            and frozen.activate() == control["source"]["subset"] and len(control["proposed"]) == 1)
    from fable import g7,kin,plan,skills
    path = place.OUT/"estimated.npz"
    require(sha(read(path)) == control["data"])
    with np.load(path,allow_pickle=False) as f:
        boxes = dict(f)
    frame = boxes.pop("image")
    ref = boxes.pop("reference")
    box_data.validate(boxes)
    require(sha(frame.astype("<u2").tobytes()) == control["image"] and
            ref.shape == (2*control["frames"],control["pairs"]) and np.array_equal(boxes["near"],ref<.012))
    camera = Camera(home_view.calibration("right"),frame,dev)
    room_mask = np.ones(len(boxes["first"]),dtype=np.int32)
    path_test = trajectory_warp.Path(boxes,room_mask,dev)
    start = time.time()
    t = time.perf_counter()
    digest = camera.compute()
    depth_s = time.perf_counter()-t
    require(digest == control["cloud"],"Device point cloud differs from native calibration")
    room,details = combine.direct("mug",camera,frame)
    require(camera.calls == 3 and sha(canonical(g7.plain(room)).encode()) ==
            control["reference"]["input_sha256"],"Reconstructed camera input changed")
    # Construct proposals only from the GPU-derived measurement and the robot declaration.
    skill = g7.skill_for(control["brief"],room,{})
    require(not skill.p.calls and combine.robot(skill.w.xml) == control["reference"]["machine"])
    proposals = list(mug_routes.choices(skill,kin,skills))
    arrays = mug_routes.pack(kin,proposals)
    arrays.update(geometry=ik_panel.geometry(skill.w.arms),weight=plan.WEIGHT.copy())
    route_control.validate(arrays)
    meter.check(2048)
    planner = routes_warp.Planner(arrays)
    t = time.perf_counter()
    picks,route_event = planner.select(arrays)
    paths = planner.paths.numpy()
    route_s = time.perf_counter()-t
    baseline,_ = ik_bench.vector(kin,arrays)
    cpu = route_control.reduce(arrays,baseline)
    same = planner.validate(baseline,cpu)
    chosen = control["proposed"][0]
    index,groups = place.memberships(proposals,room["drive"],chosen)
    valid = place.accepted(index,groups,paths)
    ik_ok = (same["passed"] and np.array_equal(picks,cpu["picked"]) and
             place.accepted(index,groups,cpu["paths"]) == valid)
    meter.check(2048)
    t = time.perf_counter()
    gaps,near,box_event = path_test.evaluate(boxes["pose"])
    retained = path_test.keep.numpy()
    box_s = time.perf_counter()-t
    boxes_ok = trajectory_boxes.compare(ref,gaps)
    near_ok = trajectory_boxes.compare(ref.min(axis=1),near)
    omitted = int(np.count_nonzero((ref < .012) & (retained == 0)))
    enough = bool(min(near.min(),ref.min()) >= .008)
    coherent = ik_ok and boxes_ok["passed"] and near_ok["passed"] and not omitted
    again = trajectory_warp.check(path_test,boxes,ref,room_mask)
    repeat,_ = planner.select(arrays)
    stable = (np.array_equal(repeat,picks) and np.array_equal(planner.paths.numpy(),paths) and
              planner.validate(baseline,cpu) == same and again["passed"] and again["room"]["passed"] and
              not again["omitted"] and np.array_equal(path_test.gaps.numpy(),gaps) and camera.compute() == digest)
    meter.check(2048)
    return g7.plain(dict(batch=place.BATCH,start=start,stop=time.time(),control=sha(raw),
               steps=1,unit="complete camera and program screens",gpu_work_s=depth_s+route_s+box_s,
               pixels=frame.size,points=len(camera.xyz),image=control["image"],cloud=digest,
               estimate=room,heading=details["direction"],cloud_reuse=camera.calls,depth_s=depth_s,
               ik=4*len(arrays["stations"]),route_s=route_s,route_event_s=route_event,
               candidates=route_control.outcomes(picks),selected_arm=chosen["arm"],branch=chosen["branch"],
               groups=groups,selected_valid=valid,agreement=same,ik_ok=ik_ok,
               boxes=gaps.size,boxes_s=box_s,box_event_s=box_event,omitted=omitted,min_mm=1000.*near.min(),
               clear_8mm=enough,box_check=boxes_ok,minimum_check=near_ok,stable=stable,
               approved=bool(coherent and stable and valid and enough),command=control["reference"]["command"]))
