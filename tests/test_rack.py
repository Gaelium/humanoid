import unittest
import math
from robot import rack,stand
from scripts.jaw_audit import audit


class DriveMeasurements(unittest.TestCase):
    def test_velocity_limit(self):
        load,watts,f=rack.demands(-72.,-.040)
        self.assertAlmostEqual(load,-.72/.82)
        self.assertAlmostEqual(watts,4.*abs(load))
        self.assertGreater(f,1.)
        self.assertLess(abs(load),rack.RATED)
        self.assertEqual(rack.demands(72.,-.04)[-1],0.)
        self.assertAlmostEqual(rack.FREE,math.pi*.01/(3*.222))

    def test_average_two_slides(self):
        c=audit()[0]
        b,m,v,xml,_=stand.build(c)
        original={k:d for k,d in c.items() if k!="jaw_drive"}
        self.assertEqual(xml,stand.build(original)[3])
        a=rack.Audit(b,v,{})
        v.joint("al").qvel[0]=.060
        v.joint("ar").qvel[0]=-.060
        a.observe(0.)
        self.assertFalse(list(a.flags()))
        v.joint("ar").qvel[0]=.060
        a.observe(.001)
        self.assertEqual(list(a.flags()),["jaw_speed","jaw_free"])
        self.assertEqual(a.data["a"]["free_ms"],1.)
        self.assertAlmostEqual(a.data["a"]["path_mm"],.060)

    def test_shared_control_and_held_request(self):
        import mujoco as mj
        b,m,v,xml,_=stand.build(dict(audit()[0],jaw_drive="voltage"))
        a=rack.Audit(b,v,{})
        v.actuator("al").ctrl[0]=12.
        v.actuator("ar").ctrl[0]=10.
        v.joint("al").qvel[0]=.020
        a.before()
        for k in ("al","ar"):
            self.assertAlmostEqual(v.actuator(k).ctrl[0],11.+.010*rack.DAMPING)
        mj.mj_step(m,v)
        a.observe(0.)
        self.assertEqual(v.actuator("al").ctrl[0],12.)
        self.assertEqual(v.actuator("ar").ctrl[0],10.)
        self.assertAlmostEqual(rack.voltage(-36.,-.05),-rack.CAP)
        self.assertAlmostEqual(rack.voltage(36.,.05),rack.CAP)

    def test_free(self):
        from robot.rack_test import solve
        for step in (.001,.0005,.00025):
            for mode in ("pair","tendon"):
                row={}
                solve(dict(dt=step,transmission=mode,request=36.),row)
                self.assertAlmostEqual(row["metrics"]["steady_mm_s"],36.896,delta=.03)
                self.assertEqual(row["events"],["jaw_speed"] if mode=="tendon" and step>.00025 else [])

    def test_fixed_dwell(self):
        import numpy as np
        from scripts.rack_times import timed,EXTRA
        from scripts.jaw_law import test
        from robot import counter,cycle,sink
        for r,c in zip(test(),timed(),strict=True):
            if c["model"]=="cycle":
                a,b=(cycle.program(p) for p in (r,c))
                self.assertAlmostEqual(b[1]-a[1],10*EXTRA)
                self.assertLess(b[1],150)
                for s,d in zip(a[0],b[0],strict=True):
                    np.testing.assert_equal(s.path.values,d.path.values)
                    dt=EXTRA if s.grip() else 0.
                    self.assertAlmostEqual(d.release-s.release,dt)
                    self.assertAlmostEqual(d.path.duration-s.path.duration,2*dt)
            elif c["model"]=="stand":
                a,b=stand.Stand(r),stand.Stand(c)
                self.assertAlmostEqual(b.duration-a.duration,(1 if b.probe else 2)*EXTRA)
                np.testing.assert_equal(a.post.values,b.post.values)
                np.testing.assert_equal(a.pre.values,b.pre.values)
            else:
                module=counter if c["model"]=="counter" else sink
                a,b=(module.trajectory(p)[0] for p in (r,c))
                self.assertAlmostEqual(b.duration-a.duration,2*EXTRA)
                np.testing.assert_equal(a.values,b.values)

    def test_upper_probe_cap(self):
        from scripts.rack_times import probes
        b,m,v,xml,_=stand.build(probes()[-1])
        self.assertEqual(b.arms[0][1],"b")
        a=rack.Audit(b,v,{})
        a.probe("b",.22)
        for k in ("al","ar","bl","br"):
            v.actuator(k).ctrl[0]=-36.
        a.before()
        self.assertAlmostEqual(v.actuator("al").ctrl[0],-36.)
        self.assertAlmostEqual(v.actuator("bl").ctrl[0],-.22*rack.FSTALL)

    def test_reconstructed_schedule(self):
        from scripts.kitchen_timing import commands
        from robot import counter,cycle,sink
        for c in commands():
            if c["model"]=="cycle":
                for s in cycle.reference(c)[0]:
                    if s.grip():
                        rack.schedule(c,s.path.t[1]+.05,s.path.t[2],s.release,s.path.t[-3],s.start)
            else:
                p,t,*rest=(counter if c["model"]=="counter" else sink).trajectory(c)
                rack.schedule(c,p.t[1]+.05,p.t[2],t["release"] if isinstance(t,dict) else rest[-1],p.t[-3])
        with self.assertRaises(ValueError):
            rack.schedule(c,.05,.55,4.,4.4)

    def test_sampling(self):
        spec=dict(period=.005,feedback="exact")
        stats={}
        clock=rack.MotorClock(spec,.00025,stats)
        y=[clock.update(1.+i,0.,0.,rack.CAP) for i in range(41)]
        self.assertEqual(y,[1.]*20+[21.]*20+[41.])
        self.assertEqual(stats["samples"],3)
        with self.assertRaises(ValueError):
            rack.MotorClock(spec,.0003,{})
        differ=rack.MotorClock(dict(spec,feedback="difference"),.001,{})
        def update(count):
            return differ.update(1.07,.013,count*differ.ENCODER,rack.CAP)
        self.assertAlmostEqual(update(9)/rack.FSTALL,.009)
        for count in range(10,14):
            self.assertAlmostEqual(update(count)/rack.FSTALL,.009)
        target=rack.voltage(1.07,5*differ.ENCODER/.005)
        self.assertAlmostEqual(update(14),target,delta=.00051*rack.FSTALL)
        self.assertEqual(differ.out["samples"],2)

    def test_plate_contact_channels(self):
        from robot import cycle,rim
        from scripts.rim_rate import cases
        for i,c in enumerate(cases()):
            if i not in (0,6):
                continue
            b,m,v,*_=cycle.build(c)
            info={}
            patch=rim.Patch(m,v,m.geom("ceramic").id,info)
            self.assertEqual(len(patch.ids),4 if i==0 else 6)
            self.assertGreater(patch.measure(0.,.005),.01)
            self.assertEqual(len(info["drive"][0]),7)
            self.assertAlmostEqual(info["drive"][0][2],64.)
