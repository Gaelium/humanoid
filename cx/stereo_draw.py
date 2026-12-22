"""NVIDIA EGL draws synthetic pairs only. Never connect to a camera or integrate dynamics."""
import os
from types import SimpleNamespace
import time

import numpy as np

from cxreal.stereo import Pair
from . import stereo_mount as study
from .co_report import read
from .co_run import require
from .reference import sha

GRID = [(u,v) for v in (63,154,295) for u in (115,174,336,411)]


def markers(pair):
    """Twelve white targets centered on known pixel centers at exactly 20 px disparity."""
    expected = pair.fx*pair.baseline_m/20.
    shape = 5.4*expected/pair.fx
    bodies = []
    for u,v in GRID:
        x = (u-pair.cx)*expected/pair.fx
        y = (pair.cy-v)*expected/pair.fy
        bodies.append(f'<geom type="box" material="spot" size="{shape} {shape} .001" '
                      f'pos="{x} {y} {-expected-.001}"/>')
    return ('<mujoco><asset><material name="spot" emission="1" rgba="1 1 1 1"/></asset>'
            '<worldbody>'+''.join(bodies)+'</worldbody></mujoco>')


def centroid(pair,frame,depth,shift):
    mask = np.all(frame>180,axis=2)
    result = []
    covered = 0
    for u,v in GRID:
        x = u+shift
        box = np.s_[v-10:v+11,x-10:x+11]
        yy,xx = np.nonzero(mask[box])
        require(80<=len(xx)<=145,"Rendered grid shape")
        covered += len(xx)
        result.append([x+xx.mean()-10.,v+yy.mean()-10.])
        expected = pair.fx*pair.baseline_m/20.
        require(abs(float(depth[v,x])-expected)<.0001,"Rendered grid range")
    measured = np.asarray(result)
    error = abs(measured-np.array(GRID)-[shift,0.])
    require(int(mask.sum())==covered and error.max()<=.25,"Rendered optical center")
    return measured,float(error.max())


def geometry(m,d,index):
    """Copy the registered stowed configuration into the pixel renderer."""
    import mujoco as mj
    with np.load(study.OUT/(str(index)+".npz"),allow_pickle=False) as f:
        for name in ("qpos","qvel","mocap_pos","mocap_quat"):
            dst = getattr(d,name)
            require(dst.shape==f[name].shape)
            dst[:] = f[name]
        mj.mj_forward(m,d)
        require(np.array_equal(m.geom_type,f["types"]))
        errors = {}
        for name,got in (("sizes",m.geom_size),("positions",d.geom_xpos),("rotations",d.geom_xmat)):
            require(got.shape==f[name].shape)
            errors[name] = float(np.max(np.abs(got-f[name])))
            require(errors[name]<=1e-9,"Rendering geometry changed at "+name)
    return errors


class Recorder:
    fps = 1

    def frame(self,camera,renderer,model,center,with_depth):
        near = model.vis.map.znear*model.stat.extent
        far = model.vis.map.zfar*model.stat.extent
        require(0.<near<.28 and far>3.)
        hh = near*camera.height/(2.*camera.f)
        for eye in renderer.scene.camera:
            eye.pos[:] = center
            eye.forward[:] = camera.axes[2]
            eye.up[:] = -camera.axes[1]
            eye.frustum_center = 0.
            eye.frustum_bottom,eye.frustum_top = -hh,hh
            eye.frustum_near,eye.frustum_far = near,far
            require(not eye.orthographic and not np.any(eye.distortion))
        renderer.disable_depth_rendering()
        t = time.perf_counter()
        self.rgb = renderer.render().copy()
        self.elapsed = time.perf_counter()-t
        require(self.rgb.shape==(384,512,3) and self.rgb.dtype==np.uint8 and np.ptp(self.rgb)>24)
        if with_depth:
            renderer.enable_depth_rendering()
            self.depth = renderer.render().copy()


def render(m,d,camera,pair,guard,recorder,*,targets):
    import mujoco as mj
    opt = mj.MjvOption()
    opt.geomgroup[:] = 1
    frames,seconds,depth = [],[],[]
    with mj.Renderer(m,height=pair.height,width=pair.width) as r:
        r.update_scene(d,scene_option=opt)
        require(r.scene.ngeom>0)
        for center in pair.centers(camera):
            guard.frame(camera,r,m,center,targets)
            frames.append(recorder.rgb)
            seconds.append(recorder.elapsed)
            if targets:
                depth.append(recorder.depth)
    return frames,seconds,depth


def run(folder):
    require(os.environ.get("CX_GPU_GUARDED")=="1" and os.environ.get("CUDA_VISIBLE_DEVICES")=="0"
            and os.environ.get("MUJOCO_GL")=="egl" and os.environ.get("PYOPENGL_PLATFORM")=="egl")
    import mujoco as mj
    from robot import home_view
    from robot.egl_guard import Render
    require(mj.__version__=="4.1.0")
    control,digest = study.checks()
    camera = home_view.calibration("right")
    pair = Pair.mounted(camera)
    recorder = Recorder()
    guard = Render(recorder)
    rows = []
    try:
        calibration = SimpleNamespace(axes=np.diag([1.,-1.,-1.]),eye=(0.,0.,0.),height=384,f=375.)
        m = mj.MjModel.from_xml_string(markers(pair))
        d = mj.MjData(m)
        mj.mj_forward(m,d)
        rgbs,cal_times,depth = render(m,d,calibration,pair,guard,recorder,targets=True)
        a,err_a = centroid(pair,rgbs[0],depth[0],10)
        b,err_b = centroid(pair,rgbs[1],depth[1],-10)
        grid = pair.landmarks(a,b)
        grid.update(errors_px=[err_a,err_b],seconds=cal_times)
        require(np.max(np.abs(a-b-[20.,0.]))<=.25)
        start = time.time()
        for spec in control["rows"]:
            i = spec["i"]
            xml = read(study.OUT/(str(i)+".xml"))
            require(sha(xml)==spec["xml"])
            t = time.perf_counter()
            m = mj.MjModel.from_xml_string(xml.decode())
            d = mj.MjData(m)
            errors = geometry(m,d,i)
            setup = time.perf_counter()-t
            frames,seconds,_ = render(m,d,camera,pair,guard,recorder,targets=False)
            path = folder/(str(i)+"-rgb.npz")
            require(path.resolve()==path and not np.array_equal(*frames))
            with path.open("xb") as f:
                np.savez(f,left=frames[0],right=frames[1])
            rows.append(dict(i=i,setup_s=setup,draw_s=seconds,geometry=errors,pair=sha(read(path))))
        stop = time.time()
        engine = guard.finish()
    finally:
        guard.close()
    return dict(batch=study.BATCH,control=digest,engine=mj.__version__,graphics=engine,rows=rows,grid=grid,
                steps=4,unit="mounted RGB views",start=start,stop=stop,additional_task_rows=0,
                gpu_work_s=sum(sum(r["draw_s"]) for r in rows),dynamics_steps=0)
