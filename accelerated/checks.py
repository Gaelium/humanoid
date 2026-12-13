"""Numerical checks in the optional environment. No NVIDIA device needed."""
import unittest
import json

import numpy as np
from robot.ledger import ROOT,environment
from robot.run import expand
from robot import drop,textile
from accelerated.pin_checks import Port as PinTransfer
from accelerated.rest_checks import CurveCheck
from accelerated.garment_checks import GarmentCheck
from accelerated.exchange_checks import ActionReaction
from accelerated.layer_checks import Layers


class RailIsolation(unittest.TestCase):
    def test_selected_pairs_and_unwind(self):
        import mujoco as mj
        from robot import sink
        from robot.rail_mode import scope
        from robot.contact_test import real
        c=expand(json.loads((ROOT/"scenes/railrim.json").read_text()))[0]
        def setup(setting):
            _,m,v,*_=sink.build(dict(c["scene"],narrowphase=setting))
            v.qpos[:]=real(c["event"]["q"])
            return m,v
        def contacts(m,v):
            mj.mj_forward(m,v)
            out=[[],[]]
            for z in v.contact:
                names={m.geom(i).name for i in z.geom}
                key=int("ceramic" in names and bool({"rail1","rail-1"}&names))
                out[key].append((tuple(z.geom),tuple(z.frame),tuple(z.pos),z.dist))
            return out
        m,v=setup("tight")
        full=contacts(m,v)
        other=setup("tight")
        single=contacts(*setup("single_tight"))
        self.assertNotEqual(full[1],single[1])
        self.assertTrue(full[0])
        with self.assertRaisesRegex(RuntimeError,"forced exit"):
            with scope(m) as info:
                mixed=contacts(m,v)
                self.assertEqual(mixed,[full[0],single[1]])
                self.assertEqual(contacts(*other),full)
                with self.assertRaises(RuntimeError),scope(m):
                    pass
                raise RuntimeError("forced exit")
        self.assertGreater(sum(info["rail_calls"]),0)
        self.assertEqual(contacts(m,v),full)
        with scope(m):
            self.assertEqual(contacts(m,v),mixed)
        self.assertEqual(contacts(m,v),full)


class NewtonCheck(unittest.TestCase):
    def test_ballistic_start(self):
        plan=json.loads((ROOT/"scenes/vbdcpu.json").read_text())
        self.assertIn("warp-lang",environment(plan))
        c=expand(plan)[0]
        with drop.device(c,300) as meter:
            self.assertIsNone(meter)
            sheet=textile.rectangle((7,5),(.24,.16))
            x=sheet.vertices+[.32,-.08,.25]
            world=drop.World(c,sheet,x,boxes=textile.table(0.))
            world.prepare(6)
            world.tick()
            target=.25-9.81*c["dt"]**2*21
            np.testing.assert_allclose(world.positions()[:,2],target,atol=5e-6)
            self.assertEqual(world.scores()[1],[])
            self.assertAlmostEqual(world.mass,.24*.16*c["density"],places=6)

    def test_free_edge_geometry(self):
        c=expand(json.loads((ROOT/"scenes/vbdcpu.json").read_text()))[0]
        r={}
        drop.solve(dict(c,mesh=[7,5],duration=.2),r)
        self.assertEqual(r["events"],[])
        m=r["metrics"]
        self.assertGreaterEqual(m["support_pairs"],35)
        self.assertLess(max(abs(d) for d in m["edge_mm"]),1.)

    def test_face_clearance(self):
        from robot.penetration import measure
        import warp as wp
        with wp.ScopedDevice("cpu"):
            boxes=wp.array([[0.,0.,0.]],dtype=wp.vec3)
            half=wp.array([[.5,.5,.5]],dtype=wp.vec3)
            f=wp.array([[0,1,2]],dtype=wp.vec3i)
            out=wp.zeros(1,dtype=float)
            for points,target in [
                    ([[-2,0,0],[1,2,0],[1,-2,0]],.5),
                    ([[-1,-1,.51],[1,-1,.51],[0,1,.51]],-.01),
                    ([[0,1,0],[1,0,0],[1,1,0]],0.),
                    ([[0,1.1,0],[1.1,0,0],[1,1,0]],-.05),
                    ([[0,.94,0],[.94,0,0],[1,1,0]],.03),
                    ([[0,1,1],[1,1,0],[1,0,1]],-1/6)]:
                x=wp.array(np.array(points,dtype=float),dtype=wp.vec3)
                out.fill_(-10.)
                wp.launch(measure,(1,1),inputs=[x,f,boxes,half,out])
                np.testing.assert_allclose(out.numpy(),[target],atol=1.e-6)


class ForceTests(unittest.TestCase):
    def test_region_reconstructs_pressure(self):
        import warp as wp
        from robot.edge_watch import Region
        from robot.edge_energy import measure
        from robot.shell import Shell
        from robot.fingers import fabric,tips
        from robot.guide import Guided
        c=expand(json.loads((ROOT/"scenes/edgeseats.json").read_text()))[0]
        with wp.ScopedDevice("cpu"):
            sheet,_,n=fabric(c)
            world=Shell(c,sheet,sheet.vertices)
            cmd=(np.zeros((2,4,5)),np.zeros((2,4,3)))
            hand=Guided(c,world,n,command=cmd,claws=tips(c)*2)
            watch=Region(world,hand)
            watch.reset(world)
            world.clock=wp.zeros(1,dtype=int)
            hand.reset(world)
            pos=np.ones((4,3))
            # Vertex 195 clears the pad. The neighboring midpoint is
            # 2.5 mm closer, so it transmits a half-weight reaction.
            pos[0]=sheet.vertices[195]-[.0115,0.,0.]
            hand.center.assign(pos)
            hand.before(world,0)
            world.clock.fill_(watch.base)
            watch.before(world,0)
            a=watch.ids.numpy()
            sel=watch.selection.numpy()
            total=2400
            def repeat(x):
                return np.broadcast_to(x,(total,*x.shape)).astype(float)
            sample=watch.parts.numpy()[watch.base-watch.start,3]
            self.assertGreater(sample[0],.01)
            d=measure(c,sheet.vertices[a],watch.tri,watch.hinges,world.mass.numpy()[a],
                      sel,watch.coeff,hand.area.numpy()[sel],hand.mu.numpy(),hand.half.numpy(),
                      repeat(watch.pos.numpy()[0]),repeat(watch.relative.numpy()[0]),
                      repeat(watch.history.numpy()[0]),repeat(watch.tip.numpy()[0]),
                      repeat(sheet.vertices[a]),repeat(np.zeros((len(a),3))),repeat(sample),np.arange(total))
            self.assertTrue(d["valid"])
            self.assertEqual(d["loaded_steps"],total-1)
            self.assertAlmostEqual(d["maxima"][0]["overlap_mm"],.5,places=5)
            self.assertEqual(d["maxima"][0]["weight"],.5)
            self.assertAlmostEqual(d["windows"][-1]["relative_plus_change_uJ"],0.)

    def test_local_work_proposal(self):
        import warp as wp
        from robot.watch_vertex import Watch
        from robot.shell import Shell
        from robot.fingers import fabric
        from robot.work_trace import summary
        c=expand(json.loads((ROOT/"scenes/edgework.json").read_text()))[0]
        with wp.ScopedDevice("cpu"):
            sheet,x,n=fabric(c)
            world=Shell(c,sheet,x)
            watch=Watch(world)
            watch.reset(world)
            world.clock=wp.array(np.array([watch.start],np.int32),dtype=int)
            vel=np.zeros((n,3),np.float32)
            vel[195,1]=.25
            world.v.assign(vel)
            watch.before(world,0)
            self.assertEqual(watch.stamp.numpy()[0],watch.start)
            self.assertEqual(watch.stamp.numpy()[1],-1)
            self.assertAlmostEqual(watch.speed.numpy()[1,0,1],.25)
            self.assertEqual(len(watch.ids),len(set(watch.ids.numpy())))
            # Apply constant 20 m/s² to the observed vertex on a fixed reference patch.
            ids=watch.ids.numpy()
            mass=world.mass.numpy()[ids]
            n=round(.51/c["dt"])
            fields=np.zeros((n,4,3))
            fields[:,1,2]=20.*mass[0]
            path=np.zeros((n+1,len(ids),3))
            path[:,0,2]=np.arange(n+1)*(20.*c["dt"])
            p=sheet.vertices[ids]
            out=summary(ids,p,watch.tri,watch.hinges,mass,0,c["dt"],path,
                        np.broadcast_to(p,(n,*p.shape)),fields)
            self.assertAlmostEqual(out["window"]["residual_uJ"],0.,places=7)
            self.assertAlmostEqual(out["window"]["min_area"],1.)
            self.assertAlmostEqual(out["first"][-1]["t_s"],.5-c["dt"])
            self.assertEqual(out["window"]["force_N"][3],0.)


    def test_startup_guard_reason(self):
        import warp as wp
        from robot.driven_sheet import diagnose
        with wp.ScopedDevice("cpu"):
            clock=wp.array(np.array([7],dtype=np.int32),dtype=int)
            force=wp.array([[1.,0.,0.],[11.,0.,0.],[0.,0.,0.]],dtype=wp.vec3)
            vel=wp.zeros(3,dtype=wp.vec3)
            mass=wp.full(3,value=.001,dtype=float)
            first=wp.full(2,value=9999,dtype=int)
            high=wp.zeros(2,dtype=float)
            def trial():
                wp.launch(diagnose,3,inputs=[clock,.001,vel,force,mass,first,high,10.,2])
            trial()
            np.testing.assert_array_equal(first.numpy(),[7,9999])
            np.testing.assert_allclose(high.numpy(),[11.,1.],atol=1.e-5)
            clock.fill_(9)
            vel.assign(np.array([[0.,0.,0.],[0.,0.,0.],[np.nan,0.,0.]],np.float32))
            trial()
            np.testing.assert_array_equal(first.numpy(),[7,9])

    def test_stop_pulse(self):
        from robot.axis_check import solve,compare
        from scripts.cloth_shaft import bench
        c=dict(next(bench()),device="cpu")
        row={}
        solve(c,row)
        m=row["metrics"]
        for tag in ("native","warp"):
            data=m[tag]
            self.assertGreater(data["touch_ms"],150.)
            self.assertGreater(data["last_ms"],1299.)
            self.assertGreater(data["seat_N"],.1)
            self.assertGreater(data["final_mm"],4.)
            self.assertEqual(len(data["position_mm"]),200)
            self.assertEqual(compare(data,data,0.),[])
            self.assertEqual(compare(data,dict(data,last_ms=None),1.),["last_ms","position"])
        extended={}
        solve(dict(c,design="packed155"),extended)
        self.assertNotEqual(row["assets_sha256"],extended["assets_sha256"])
        self.assertEqual(extended["events"],[])
        for tag in ("native","warp"):
            self.assertNotEqual(m[tag]["slide_peak"],extended["metrics"][tag]["slide_peak"])

    def test_fixed_workload(self):
        import warp as wp
        from robot import reduction
        from robot.shell import Shell
        from robot.fingers import fabric
        from robot.guide import Guided
        from robot.traction import Load
        from robot.self_touch import SelfTouch
        from scripts.grip_shells import setup
        with wp.ScopedDevice("cpu"):
            trial=dict(setup(),mesh=[7,5],size=[.06,.04],duration=.01,order=3,gripper="round")
            sheet,x,num=fabric(trial)
            with self.assertRaises(ValueError):
                reduction.check_terms(sheet,trial,10**7,4)
            with self.assertRaises(ValueError):
                Shell(dict(trial,accumulation="typo"),sheet,x)
            results=[]
            for mode in ("float","fixed","fixed"):
                c=dict(trial,accumulation=mode)
                s=Shell(c,sheet,x)
                hand=Guided(c,s,num)
                table=Load(c,sheet)
                self_contact=SelfTouch(c,s)
                s.prepare(1,[table,self_contact,hand])
                position=hand.initial.copy()
                position[:,2]-=.02035
                hand.center.assign(position)
                hand.before(s,0)
                scale=reduction.SCALE if s.fixed else 1.
                f=s.force.numpy().astype(float)/scale
                reaction=hand.force.numpy().astype(float)/scale
                self.assertGreater(np.sum(reaction[:,2]),0.)
                np.testing.assert_allclose(f.sum(axis=0)+reaction.sum(axis=0),0.,atol=1.e-5)
                self.assertFalse(s.high.numpy()[5])
                hand.after(s,0)
                s.tick()
                results.append(np.r_[f.flatten(),reaction.flatten(),s.positions().flatten(),hand.signals.numpy()[:2].flatten()])
            np.testing.assert_allclose(results[0],results[1],rtol=1.e-5,atol=2.e-8)
            np.testing.assert_array_equal(results[1],results[2])

    def test_fixed_range(self):
        import warp as wp
        from robot.shell import Shell
        from robot.reduction import SCALE
        sheet=textile.rectangle([5,4],[.08,.06])
        x=sheet.vertices.copy()
        x[6,0]+=.0005
        c=dict(accumulation="fixed",dt=1/48000,density=.3046,modulus=1800.,bend=.00004)
        with wp.ScopedDevice("cpu"):
            s=Shell(c,sheet,x)
            s.internal()
            self.assertEqual(s.force.numpy().dtype,np.int64)
            f=s.force.numpy()/SCALE
            self.assertGreater(np.linalg.norm(f),.01)
            np.testing.assert_allclose(f.sum(axis=0),0.,atol=5.e-6)
            self.assertEqual(s.high.numpy()[5],0.)
            extreme=Shell(dict(c,modulus=1.e9),sheet,x)
            extreme.internal()
            self.assertEqual(extreme.high.numpy()[5],1.)

    def test_measured_boundary_does_not_move_free_nodes(self):
        import warp as wp
        from robot.driven_sheet import Boundary,marker_indices
        from robot.shell import Shell
        for mesh,markers in [([17,25],[3,4]),([25,33],[4,5])]:
            indices=marker_indices(mesh,markers)
            self.assertEqual(indices.shape,tuple(markers))
            self.assertEqual(indices[0,-1],mesh[1]-1)
            self.assertEqual(indices[-1,-1],np.prod(mesh)-1)
        with self.assertRaises(ValueError):
            marker_indices([24,33],[4,5])
        sheet=textile.rectangle([7,10],[.12,.18])
        x=sheet.vertices+[0.,0.,.40]
        ids=marker_indices([7,10],[3,4])
        ends=x[[0,9]]
        step=np.array([.001,0.,0.])
        with wp.ScopedDevice("cpu"):
            drive=Boundary(np.stack([ends,ends+step,ends-step]),ids,10,5)
            c=dict(dt=1/24000,density=.3046,modulus=1800.,bend=.00004)
            world=Shell(c,sheet,x)
            world.prepare(5,[drive])
            world.tick()
            np.testing.assert_allclose(world.positions()[[0,9]],ends+.5*step,atol=1.e-9)
            self.assertLess(world.positions()[-1,2],.40)
            self.assertAlmostEqual(world.positions()[-1,0],.12,places=7)
            for _ in range(3):
                world.tick()
            out=drive.out.numpy()
            np.testing.assert_allclose(out[:,[0,3]],np.stack([ends+step,ends-step]),atol=1.e-9)
            self.assertTrue(np.all(drive.high.numpy()>0.))
            self.assertTrue(np.isfinite(drive.total.numpy()).all())

    def test_energy_gradient_and_balance(self):
        import warp as wp
        from robot.constitutive import energy
        from robot.shell import Shell
        sheet=textile.rectangle([6,5],[.10,.08])
        rng=np.random.default_rng(783)
        rotation=np.linalg.qr(rng.normal(size=(3,3)))[0]
        x=(sheet.vertices+rng.normal(size=sheet.vertices.shape)*.001)@rotation+[.3,-.1,.5]
        with wp.ScopedDevice("cpu"):
            for stretch,bend in [(1800.,0.),(.0001,.00004),(1800.,.00016)]:
                c=dict(dt=1/24000,density=.3046,modulus=stretch,bend=bend)
                s=Shell(c,sheet,x)
                s.internal()
                f=s.force.numpy().copy()
                grad=x.copy()
                for i,j in np.ndindex(x.shape):
                    delta=np.zeros_like(x)
                    delta[i,j]=1.e-7
                    grad[i,j]=(sum(energy(sheet,x+delta,c))-sum(energy(sheet,x-delta,c)))/2.e-7
                scale=np.abs(f).max()
                self.assertLess(np.max(abs(f+grad))/scale,4.e-6)
                self.assertLess(np.linalg.norm(f.sum(axis=0))/scale,2.e-6)
                self.assertLess(np.linalg.norm(np.cross(x,f).sum(axis=0))/scale,2.e-6)

    def test_free_lower_extension(self):
        from robot.layer_test import geometry
        from scripts.layer_trials import args
        sheet,x,n=geometry(dict(args(),long=True))
        self.assertAlmostEqual(np.ptp(x[:n,0]),.25)
        self.assertAlmostEqual(np.ptp(x[n:,0]),.12)
        self.assertAlmostEqual((x[:n,0].max()-x[n:,0].max()),.12)
        np.testing.assert_allclose(sheet.strain(x),0.,atol=1.e-10)
        self.assertAlmostEqual(sheet.area,.12*.08+.25*.10)

    def test_layer_route(self):
        from robot.traction import solve
        from scripts.layer_trials import args
        r={}
        solve(dict(args(),mesh=[5,3],size=[.04,.02],device="cpu",duration=.03),r)
        self.assertEqual(r["events"],[])
        self.assertGreater(r["metrics"]["vf_N"],0.)

    def test_cylinder_clipping(self):
        import warp as wp
        from robot.sole import scan
        from robot import face_check
        with wp.ScopedDevice("cpu"):
            z=wp.zeros(1,dtype=wp.vec3d)
            box=wp.array([[1.,1.,1.]],dtype=wp.vec3)
            angle=wp.zeros(1,dtype=wp.vec2)
            shape=wp.ones(1,dtype=int)
            faces=wp.array([[0,1,2]],dtype=wp.vec3i)
            hi=wp.zeros(4,dtype=float)
            for p,target in [
                    ([[-2,0,-2],[2,0,-2],[0,0,2]],1.),
                    ([[-2,0,.8],[2,0,.8],[0,0,2]],1.),
                    ([[-4,-1.8,.7],[4,-1.8,.7],[0,4,.7]],1.),
                    ([[-2,0,.9998],[2,0,.9998],[0,0,2]],0.),
                    ([[-2,0,1.5],[1.5,0,1.5],[1.5,0,-.05]],1.),
                    ([[.90,0,.9],[2,0,.95],[.92,0,2]],0.),
                    ([[-2,1.1,-2],[2,1.1,-2],[0,1.1,2]],0.)]:
                x=wp.array(p,dtype=wp.vec3d)
                hi.zero_()
                trace=face_check.allocate(1,1)
                wp.launch(scan,(1,1),inputs=[x,faces,z,box,shape,angle,box,.0005,hi,.009,.022,trace])
                self.assertEqual(hi.numpy()[3],target,p)
                self.assertEqual(trace.first.numpy()[0,0],int(target))
                if target:
                    np.testing.assert_allclose(trace.triangle.numpy()[0,0],p,atol=1.e-6)
                    trace.step.fill_(8)
                    wp.launch(scan,(1,1),inputs=[x,faces,z,box,shape,angle,box,.0005,hi,.009,.022,trace])
                    self.assertEqual(trace.first.numpy()[0,0],1)
                    face_check.reset(trace)
                    self.assertEqual(trace.first.numpy()[0,0],0)

    def test_stepped_clearance(self):
        import warp as wp
        from robot.sole import scan
        from robot import face_check
        with wp.ScopedDevice("cpu"):
            center=wp.zeros(1,dtype=wp.vec3d)
            h=wp.array([[.008,.052,.029]],dtype=wp.vec3)
            angle=wp.zeros(1,dtype=wp.vec2)
            shape=wp.array([3],dtype=int)
            faces=wp.array([[0,1,2]],dtype=wp.vec3i)
            hi=wp.zeros(4,dtype=float)
            for y,z,flag in [(0,-.028,1.),(.021,-.020,1.),(.023,-.020,0.),
                             (.040,-.014,0.),(.040,-.009,1.),(.051,0.,1.),(.054,.002,0.)]:
                p=wp.array([[-.010,y,z],[.010,y,z],[.011,y+.0001,z+.0001]],dtype=wp.vec3d)
                hi.zero_()
                wp.launch(scan,(1,1),inputs=[p,faces,center,h,shape,angle,h,.0005,hi,.009,.022,face_check.allocate()])
                self.assertEqual(hi.numpy()[3],flag,(y,z))
            from robot.fingers import tips
            tip=tips(dict(gripper="stepped",cutback=.014))[0]
            for depth in (.25,.4):
                hi.zero_()
                trace=face_check.allocate(1,1)
                t=np.array([[0.,22.-depth,-15.+depth],[1.,22.,-15.+depth],[0.,22.-depth,-15.]])
                p=wp.array(t*.001,dtype=wp.vec3d)
                wp.launch(scan,(1,1),inputs=[p,faces,center,h,shape,angle,h,.0005,hi,.007,.022,trace])
                self.assertEqual(hi.numpy()[3],float(depth>.3))
                actual=face_check.results(trace,[tip],1/48000,2)[0]
                self.assertEqual(actual["legacy_faces"],0)
                if depth<.3:
                    self.assertEqual(actual["faces"],0)
                    continue
                self.assertEqual(actual["faces"],1)
                self.assertAlmostEqual(actual["lower_mm"],depth*np.sqrt(2),delta=.00001)

    def test_stepped_width_at_wet_rim(self):
        import warp as wp
        from robot.sole import scan
        from robot import face_check
        from robot.fingers import tips
        with wp.ScopedDevice("cpu"):
            center=wp.zeros(1,dtype=wp.vec3d)
            h=wp.array([[.008,.052,.029]],dtype=wp.vec3)
            angle=wp.zeros(1,dtype=wp.vec2)
            shape=wp.array([3],dtype=int)
            faces=wp.array([[0,1,2]],dtype=wp.vec3i)
            hi=wp.zeros(4,dtype=float)
            for span in (.044,.064,.080):
                tip=tips(dict(gripper="stepped",cutback=.014,strip_span=span))[0]
                for y in (.028,.036,.041):
                    p=wp.array([[-.010,y,-.020],[.010,y,-.020],[.0,y+.0002,-.020]],dtype=wp.vec3d)
                    hi.zero_()
                    trace=face_check.allocate(1,1)
                    wp.launch(scan,(1,1),inputs=[p,faces,center,h,shape,angle,h,.0005,hi,.007,span/2.,trace])
                    self.assertEqual(hi.numpy()[3],int(y<span*.5))
                    obs=face_check.results(trace,[tip],1./96000.,4)[0]
                    if y<span*.5:
                        self.assertAlmostEqual(obs["half_strip_mm"],500.*span)
                        self.assertGreater(obs["lower_mm"],.5)

    def test_stepped_face_vs_independent_depth(self):
        import warp as wp
        from robot.sole import scan
        from robot import face_check
        from robot.shoulder_depth import shoulder_range
        rng=np.random.default_rng(520)
        triangles=[]
        for s in (-1.,1.):
            for _ in range(55):
                origin=np.array([rng.uniform(-8.,8.),21.7*s,-14.7])
                triangles.append(origin+rng.uniform(-1.,1.,size=(3,3))*[1.2,.45,.45])
            # No edge inside the region. Check the clipped interior too.
            triangles.append([[5.,s*19.,-18.],[5.,s*27.,-18.],[5.,s*22.,-9.]])
        x=np.array(triangles)*.001
        with wp.ScopedDevice("cpu"):
            n=len(x)
            p=wp.array(x.reshape(-1,3),dtype=wp.vec3d)
            faces=wp.array(np.arange(3*n).reshape(-1,3),dtype=wp.vec3i)
            center=wp.zeros(1,dtype=wp.vec3d)
            h=wp.array([[.008,.052,.029]],dtype=wp.vec3)
            angle=wp.zeros(1,dtype=wp.vec2)
            shape=wp.array([3],dtype=int)
            hi=wp.zeros(4,dtype=float)
            trace=face_check.allocate(n,1)
            wp.launch(scan,(n,1),inputs=[p,faces,center,h,shape,angle,h,.0005,hi,.007,.022,trace])
            hit=trace.first.numpy().ravel()>0
            old=trace.legacy.numpy().ravel()>0
            self.assertTrue(np.all(hit[old]))
            self.assertTrue(np.any(hit & ~old))
            self.assertTrue(np.any(~hit))
            for t,flag in zip(triangles,hit):
                check=shoulder_range(t,(8.,52.,29.),22.,14.,2)
                self.assertGreater(abs(check["lower_mm"]-.5),1.e-5)
                self.assertEqual(flag,check["lower_mm"]>.5,t)

    def test_swept_edges_against_supporting_planes(self):
        import warp as wp
        from robot.sole import swept,scan
        from robot import face_check
        from robot.section_depth import depth_range,slack

        @wp.kernel
        def pressure_points(x:wp.array(dtype=wp.vec3d),h:wp.array(dtype=wp.vec3),
                            out:wp.array(dtype=wp.vec4)):
            i=wp.tid()
            d,n=swept(wp.vec3(x[i]),h[0])
            out[i]=wp.vec4(d,n[0],n[1],n[2])

        rng=np.random.default_rng(953)
        with wp.ScopedDevice("cpu"):
            for kind,half in [("fillet",(8.,22.,29.)),("capsule",(9.,22.,9.))]:
                radius=half[0]
                core=np.array(half)-radius
                points=rng.normal(size=(96,3))
                # Sample the planes, cylinders and spherical corners.
                points[::3,1]=0.
                points[1::4,2]=0.
                unit=points/np.linalg.norm(points,axis=1)[:,None]
                origin=np.sign(points)*core+unit*(radius+rng.uniform(-2.,1.,(96,1)))
                x=origin[:,None]+rng.uniform(-1.4,1.4,(96,3,3))
                x=np.concatenate([x,[[[-24.,0.,0.],[24.,48.,0.],[24.,-48.,0.]]]])
                n=len(x)
                p=wp.array(x.reshape(-1,3)*.001,dtype=wp.vec3d)
                faces=wp.array(np.arange(3*n).reshape(-1,3),dtype=wp.vec3i)
                center=wp.zeros(1,dtype=wp.vec3d)
                h=wp.array([np.array(half)*.001],dtype=wp.vec3)
                angle=wp.zeros(1,dtype=wp.vec2)
                shape=wp.array([4],dtype=int)
                hi=wp.zeros(4,dtype=float)
                trace=face_check.allocate(n,1)
                wp.launch(scan,(n,1),inputs=[p,faces,center,h,shape,angle,h,.0005,hi,.007,.022,trace])
                hit=trace.first.numpy().ravel()>0
                self.assertTrue(hit.any() and not hit.all())
                out=wp.zeros(3*n,dtype=wp.vec4)
                wp.launch(pressure_points,3*n,inputs=[p,h,out])
                mass=out.numpy().astype(float)
                loc=x.reshape(-1,3)
                np.testing.assert_allclose(mass[:,0]*1000.,-slack(loc,half,kind),atol=6.e-6)
                on=loc-mass[:,1:]*mass[:,0:1]*1000.
                np.testing.assert_allclose(slack(on,half,kind),0.,atol=6.e-6)
                for t,flag in zip(x,hit):
                    check=depth_range(t,half,kind,2)
                    self.assertGreater(abs(check["lower_mm"]-.5),1.e-5)
                    self.assertEqual(flag,check["lower_mm"]>.5,t)

    def test_first_rejected_motion(self):
        import warp as wp
        from robot.rejection import operators
        from robot.shell import Shell
        from robot.fingers import fabric
        from robot.guide import Guided
        from robot.traction import Load
        from robot.self_touch import SelfTouch
        from scripts.grip_shells import setup
        with wp.ScopedDevice("cpu"):
            for fixed in ("fixed","float"):
                for limit in (.0001,10.):
                    c=dict(setup(),observe_rejection=True,accumulation=fixed,
                           gripper="fillet",device="cpu",safety_speed=limit)
                    sheet,x,n=fabric(c)
                    world=Shell(c,sheet,x)
                    hand=Guided(c,world,n)
                    ops,record=operators(c,world,Load(c,sheet),SelfTouch(c,world),hand)
                    world.prepare(2,ops)
                    world.tick()
                    m,flags=world.scores()
                    record.finish(world,m,flags)
                    r=m["prediction"]
                    self.assertIsNone(r["nonfinite_step"])
                    self.assertNotIn("nonfinite",m)
                    self.assertEqual("solver" in flags,limit<1.)
                    self.assertEqual(r["step"],0 if limit<1. else 1)
                    if limit<1.:
                        self.assertTrue(r["velocity_rejected"])
                        self.assertEqual(r["speed_step"],0)
                        self.assertEqual(r["vertex"],0)
                    force=sum(r[k] for k in ("internal_N","table_gravity_N","self_N","hand_N"))
                    np.testing.assert_allclose(r["prior_m_s"]+force*c["dt"]*1.e6/r["mass_mg"],
                                               r["proposed_m_s"],atol=1.e-9)

    def test_two_active_racks(self):
        import warp as wp
        from scripts.two_drives import make
        from robot import stack
        from robot.fingers import tips
        from robot.fold_path import velocity
        from robot.guide import Guided
        from robot.shell import Shell
        with wp.ScopedDevice("cpu"):
            c=make(15,.022,"m1")
            sheet,x,n=stack.objects(c)
            s=Shell(c,sheet,x)
            q=stack.request(c,np.arange(121)*c["dt"])
            q[:,2:,0]+=[.0005,-.0005]
            hand=Guided(c,s,n,command=(q,velocity(q,c["dt"])),claws=tips(c)*2)
            s.prepare(1,[hand])
            hand.reset(s)
            state=hand.rack.data.state.numpy()
            np.testing.assert_allclose(state[:,2],[.011,.0105])
            hand.before(s,0)
            hand.after(s,0)
            self.assertTrue(np.all(hand.rack.data.measure.numpy()[:,10]>0.))
            self.assertEqual(hand.trace.first.shape,(len(s.faces),4))

    def test_reaction_and_jaw_gaps(self):
        import warp as wp
        from robot.guide import Guided
        from robot.shell import Shell
        from robot.fingers import fabric
        from scripts.grip_shells import setup
        with wp.ScopedDevice("cpu"):
            for gripper in ("pinch","sweep","fixed","round","stepped"):
                c=dict(setup(),mesh=[7,5],size=[.06,.04],duration=.01,order=5,gripper=gripper)
                sheet,x,n=fabric(c)
                s=Shell(c,sheet,x)
                hand=Guided(c,s,n)
                s.prepare(1,[hand])
                position=hand.initial.copy()
                position[:,2]-=.02035
                hand.center.assign(position)
                hand.before(s,0)
                f=s.force.numpy().astype(float)
                reaction=hand.force.numpy().astype(float)
                self.assertLess(f[:,2].sum(),0.)
                self.assertTrue((reaction[:,2]>0.).all())
                self.assertLess(np.linalg.norm(f.sum(axis=0)+reaction.sum(axis=0))/np.linalg.norm(reaction),2.e-6)
                moment=np.cross(x,f).sum(axis=0)+np.cross(position,reaction).sum(axis=0)
                np.testing.assert_allclose(moment+hand.moment.numpy().sum(axis=0),0.,atol=1.e-6)

    def test_material_speeds(self):
        from robot.guide import interface
        signals=np.zeros((400,2,4))
        signals[208:335,0]=[2.,.02,.75,1.5]
        out=interface(signals,.01)
        for key,value in zip(("hold_normal_N","path_mm","loaded_ms","sliding_fraction",
                              "initial_load_fraction"),(2.,12.7,1270.,.375,.75)):
            np.testing.assert_allclose(out[key],[value,0.])

    def test_interface_tracks_delayed_hold(self):
        from robot.guide import interface
        data=np.zeros((560,2,4))
        data[208:335,:,0]=1.
        data[208:335,:,1]=.003
        data[305:335,:,3]=.75
        a=interface(data,.01)
        b=interface(np.pad(data,((140,65),(0,0),(0,0))),.01,1.4)
        for key in a:
            np.testing.assert_allclose(a[key],b[key],rtol=1.e-12)
        np.testing.assert_allclose(b["initial_load_fraction"],.75)

    def test_sampled_rack_reacts_on_both_slides(self):
        import warp as wp
        from robot.guide import Guided
        from robot.shell import Shell
        from robot.fingers import fabric
        from scripts.grip_shells import setup
        from robot.series import Spec,Regulator,R
        with wp.ScopedDevice("cpu"):
            for plant,design,kg in (("m1","packed",.109),("m6","packed",.109),
                                     ("m1","packed155",.109+.044/6)):
                drive=dict(plant=plant,spring="staged",speed=.015,opening=.021)
                c=dict(setup(),mesh=[7,5],size=[.06,.04],duration=.02,gripper="round",
                       design=design,series=drive,speed_trace=True)
                sheet,x,n=fabric(c)
                s=Shell(c,sheet,x)
                hand=Guided(c,s,n)
                s.prepare(1,[hand])
                z=hand.rack.data
                initial=hand.initial
                self.assertAlmostEqual(z.state.numpy()[0,0]*R,.018,places=8)
                # Load just one pad. The sum moves the carrier and
                # the half-difference loads the aperture separately.
                hand.force.assign(np.array([[2.,.676,0.],[0.,0.,0.]]))
                hand.after(s,0)
                v=hand.vel.numpy()
                dt=c["dt"]
                total=2.*kg+.12
                self.assertAlmostEqual(v[:,0].mean(),(2.-.08)*dt/(total+8.*dt),places=8)
                self.assertAlmostEqual(.5*(v[0,0]-v[1,0]),(1.-.28)*dt/(kg+18.*dt),places=8)
                np.testing.assert_allclose(v[:,1],.676*dt/total,atol=1.e-9)
                hand.reset(s)
                self.assertFalse(z.measure.numpy().any())
                np.testing.assert_allclose(hand.center.numpy(),initial)
                # A 5 ms delay applies even for an instantaneous 2.3 N squeeze.
                closed=np.zeros(hand.effort.shape+(2,),dtype=np.float32)
                closed[:,:,0]=[-2.3,2.3]
                hand.effort.assign(closed)
                loop=Regulator(Spec(**drive),.018/R)
                for t in range(2):
                    s.clock.assign(np.array([t*240],dtype=np.int32))
                    loop.request(-2.3,.018,.018)
                    loop.voltage(.018/R)
                    hand.after(s,0)
                    state=z.state.numpy()[0]
                    self.assertAlmostEqual(state[2],loop.demand,places=9)
                    self.assertAlmostEqual(state[4],loop.command,places=8)
                self.assertLess(state[4],0.)
                self.assertLess(state[1],0.)
                for conflict in (dict(reflected_kg=.040),dict(dt=1/1500),dict(mass=.01)):
                    with self.assertRaises(ValueError):
                        Guided(dict(c,**conflict),s,n)

    def test_delayed_pair_holds_previous_command(self):
        import warp as wp
        from robot.elastic import Drive,Rack,shaft,D
        from robot.series import Spec,Regulator,R
        from robot.bus_time import JawPoll
        from scripts.jaw_slots import cases

        @wp.kernel
        def advance(rack:Drive,clock:int,dt:D):
            i=wp.tid()
            f=shaft(rack,i,clock,dt,D(.012),D(0.),D(-20.))

        with wp.ScopedDevice("cpu"):
            for k in (0,4,8):
                c=dict(cases()[k],jaw_wire="three",jaw_tags="ab",design="packed155")
                coords=np.array([[-.012,.09,0.],[.012,.09,0.],[-.012,-.09,0.],[.012,-.09,0.]])
                rack=Rack(c,coords,np.zeros((4,3)),np.zeros(4))
                d=rack.data
                loops=[Regulator(Spec(**c["series"]),.012/R) for _ in range(2)]
                sensors=[JawPoll("three",c["dt"],tag,{}) for tag in ("a","b")]
                for i in range(12*d.every):
                    state=d.state.numpy().copy()
                    for j,(servo,sensor) in enumerate(zip(loops,sensors)):
                        state[j,0]=1.2+((i%5)-2)*.008
                        if i%(5*d.every)==0:
                            servo.request(-20.,.012,.012)
                        sensor.update(i,servo,state[j,0])
                    d.state.assign(state)
                    wp.launch(advance,2,inputs=[d,i,c["dt"]])
                    np.testing.assert_allclose(d.state.numpy()[:,4],[s.command for s in loops],atol=1.e-10)
                    pending=[loop.command if s.pending is None else s.pending
                             for loop,s in zip(loops,sensors,strict=True)]
                    np.testing.assert_allclose(d.bus.numpy()[:,0],pending,rtol=0.,atol=1.e-10)
                out={}
                rack.score(out,[])
                for s,r in zip(sensors,out["jaw_drive"]):
                    for key,num in s.note.items():
                        self.assertAlmostEqual(num,r["bus"][key],places=9)
                rack.reset()
                self.assertFalse(d.bus.numpy().any())

    def test_transmission_inertia_is_differential(self):
        import warp as wp
        from robot.guide import Guided
        from robot.shell import Shell
        from robot.fingers import fabric
        from scripts.grip_shells import setup
        with wp.ScopedDevice("cpu"):
            c=dict(setup(),mesh=[7,5],size=[.06,.04],duration=.01,gripper="round",
                   reflected_kg=.04,speed_trace=True)
            sheet,x,n=fabric(c)
            for angle in (0.,.60):
                for loading,active_mass in (([1.,1.],.109),([-1.,1.],.149)):
                    yaw=np.repeat(angle,2)
                    s=Shell(c,sheet,x)
                    hand=Guided(c,s,n,yaw=yaw)
                    s.prepare(1,[hand])
                    # Both centers at rest, no drive force, no contact, common or opposed external force.
                    axis=np.array([np.cos(angle),np.sin(angle),0.])
                    force=np.outer(loading,axis)
                    hand.force.assign(force)
                    hand.after(s,0)
                    expected=force/active_mass*c["dt"]
                    np.testing.assert_allclose(hand.vel.numpy(),expected,rtol=2.e-5,atol=2.e-8)
                    np.testing.assert_allclose(hand.center.numpy()-hand.initial,expected*c["dt"],rtol=.001,atol=1.e-10)

    def test_skew_edge_contact(self):
        import warp as wp
        from robot.self_touch import SelfTouch
        from robot.shell import Shell
        from scripts.layer_trials import args
        with wp.ScopedDevice("cpu"):
            # Two nonincident edges with a 2 mm gap and no vertex within 3 mm.
            xs=np.array([[-.02,0.,0.],[.02,0.,0.],[0.,-.02,0.]])
            ref=xs[[0,2,1]]
            sheet=textile.Sheet(np.vstack((ref,ref+[0.,0.,1.])),np.arange(6).reshape(2,3))
            p=np.array([[-.02,0.,0.],[0.,.001,-.02],[.02,0.,0.],
                        [0.,-.02,.002],[0.,0.,.022],[0.,.02,.002]])
            c=args()
            s=Shell(c,sheet,p)
            pair=SelfTouch(c,s)
            pair.before(s,0)
            self.assertAlmostEqual(pair.high.numpy()[3],.001,places=6)
            self.assertGreater(pair.high.numpy()[5],0.)
            self.assertEqual(pair.high.numpy()[4],0.)
            f=s.force.numpy()
            np.testing.assert_allclose(f.sum(axis=0),0.,atol=1.e-5)
            np.testing.assert_allclose(np.cross(p,f).sum(axis=0),0.,atol=1.e-6)
            self.assertGreater(f[3,2],0.)

    def test_vf_contact_and_fail_closed(self):
        import warp as wp
        from robot.self_touch import SelfTouch
        from robot.shell import Shell
        from robot.fingers import fabric
        from scripts.layer_trials import args
        with wp.ScopedDevice("cpu"):
            c=dict(args(),vf=2,ee=3)
            sheet,p,n=fabric(c)
            p[n:,2]-=.0006
            s=Shell(c,sheet,p)
            pair=SelfTouch(c,s)
            pair.before(s,0)
            self.assertGreater(pair.high.numpy()[4],0.)
            f=s.force.numpy()
            self.assertGreater(f[n:,2].sum(),0.)
            np.testing.assert_allclose(f.astype(float).sum(axis=0),0.,atol=.00005)
            np.testing.assert_allclose(np.cross(p,f).sum(axis=0),0.,atol=.00005)
            s.x.assign(p+.001)
            pair.after(s,0)
            events=[]
            pair.score(s,{},events)
            self.assertEqual(events,["overflow","stale"])

    def test_bristle(self):
        from robot.traction import solve
        from scripts.shell_trials import common,tests
        # A complete CPU tilt is slower and checked in the matched validation group.
        c=dict(common(),**tests()[7],device="cpu")
        c.update(duration=.03,ramp_s=.03,mesh=[5,7])
        r={}
        with self.assertRaisesRegex(ValueError,"Expected uniform"):
            solve(c,r)
        c.update(duration=.10,ramp_s=.1)
        solve(c,r)
        self.assertGreater(r["metrics"]["peak_point_N"],0.)
        self.assertLess(r["metrics"]["travel_error_mm"],.5)


if __name__=="__main__":
    unittest.main()
