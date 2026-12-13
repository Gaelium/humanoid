import unittest
import numpy as np

from robot.withdraw import bounds,contact,assess,stable,Withdrawal
from robot.normal_load import Clearance
from scripts.withdraw_trials import STARTS,HARDWARE,controls,screening,choose,refine


class Release(unittest.TestCase):
    def test_screen_does_not_exchange_speed_or_slip_for_load(self):
        from scripts.cloth_report import groups
        rows=groups("letgo")["letgo"]
        table=screening(rows)
        self.assertEqual([h["passed"] for h in table],[8,8,5,6])
        self.assertEqual(choose(table),1)
        self.assertEqual(table[1]["impulse"],.098923)
        # Even perfect scores cannot waive the independent slip and speed rules.
        table[3]["passed"]=8
        self.assertEqual(choose(table),1)
        table[3]["slip"]=4.
        self.assertEqual(choose(table),1)
        table[1]["peak"]=table[0]["peak"]
        self.assertEqual(choose(table),0)
        refined=list(refine(rows))
        self.assertEqual(len(refined),10)
        self.assertEqual([c["matched_case"] for c in refined[::2]],[156,157,158,159,175])
        self.assertTrue(all(c["series"]["spring"]=="damped" for c in refined))
        self.assertEqual([c["dt"] for c in refined],[1/8000,1/16000]*5)

    def test_two_faces(self):
        delta=np.array([.015,.016,-.016,-.017])
        box=np.array([True,False,True,False])
        size=np.array([[.025,.008,.052],[.008,.052,0.]]*2)
        direction=np.array([[0.,1.,0.]]*4)
        def lower(x):
            return bounds(x,direction,box,size,.005,np.array([0,0,1,1]))
        np.testing.assert_allclose(lower(delta),[2.,3.])
        np.testing.assert_allclose(lower(-delta),[2.,3.])
        self.assertLess(min(lower(abs(delta))),0.)
        direction[1]=[0.,.6,.8]
        self.assertAlmostEqual(lower(delta)[0],16.-5.-8.*.6-52.*.8)

    def test_force_independent(self):
        for hz in (4000,8000,16000):
            dt=1./hz
            ms=np.arange(-hz//20,hz//5+1)*1000.*dt
            for h in (0.,.05,.32,1.):
                forces=np.random.default_rng(hz).choice([0.,.049,.05,h],(len(ms),2))
                if h==1.:
                    forces[:]=1.
                stats={}
                watch=Clearance(stats)
                for t,f in zip(ms,forces):
                    watch.observe(t,f,dt)
                independent,_=contact(forces,ms,dt*1000)
                self.assertEqual(stats["recontact"],independent)

    def test_dwell_and_withdrawal(self):
        # The first low interval lasts 19 ms, then a brief touch and later a loaded retreat.
        force=np.zeros((421,2))
        force[:100,0]=1.
        force[119,1]=2.
        gap=np.zeros_like(force)
        gap[280:]=2.
        score,check,issues=assess(force,gap,300,.001)
        self.assertFalse(issues)
        self.assertEqual(score["clearance_ms"],230.)
        self.assertEqual(score["quiet5_ms"],50.)
        self.assertEqual(score["quiet20_ms"],70.)
        self.assertEqual(score["later_impulse_Ns"],.002)
        self.assertEqual(check["returns"],1)
        force[350,0]=4.
        gap[280,0]=1.9
        score,check,issues=assess(force,gap,300,.001)
        self.assertEqual(issues,{"withdraw_load":300.,"withdraw_margin":250.})
        self.assertEqual(score["clear_ms"],301.)
        self.assertEqual(check["clear_ms"],70.)
        self.assertEqual(score["later_impulse_Ns"],.006)
        force[150:,0]=1.
        score,_,issues=assess(force,gap,300,.001)
        self.assertIsNone(score["clear_ms"])
        force[120:,0]=1.
        self.assertIn("load_dwell",assess(force,gap,300,.001)[2])
        with self.assertRaises(ValueError):
            stable(0,force[:,0]<.05,0)

    def test_integrated_geometry(self):
        from robot.sink import build
        from robot.rim import Support
        shots=list(controls())
        self.assertEqual(len(shots),32)
        self.assertEqual({(c["matched_case"],c["series"]["spring"],c["series"].get("face",0.))
                         for c in shots},{(i,*h) for i in STARTS for h in HARDWARE})
        for c in (shots[0],shots[10]):
            _,m,v,_,path,when=build(c)
            s=Support(m,v,c,{},set())
            watch=Withdrawal(s,when["release"],path.t[-3],path.duration)
            self.assertEqual(len(watch.ids),6 if "cutback" in c else 4)
            watch.observe(watch.begin)
            self.assertEqual(watch.index,1)
            self.assertTrue(np.isfinite(watch.gaps[0]).all())
            with self.assertRaises(ValueError):
                watch.observe(watch.begin+2)
