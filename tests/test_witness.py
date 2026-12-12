import unittest

import numpy as np
import mujoco as mj

from robot.sink import build
from robot import witness
from scripts.ccd_trials import modes,cases


class PlateBounds(unittest.TestCase):
    def test_shape(self):
        m=np.eye(3)
        s=np.array([.03,.02,.01])
        normal=np.array([.6,0.,-.8])
        self.assertAlmostEqual(witness.support(mj.mjtGeom.mjGEOM_CYLINDER,s,m,normal),.034)
        self.assertAlmostEqual(witness.support(mj.mjtGeom.mjGEOM_BOX,s,m,normal),.026)
        with self.assertRaises(ValueError):
            witness.support(-1,s,m,normal)

    def test_modes(self):
        _,m0,v0,original,*_=build(cases()[2])
        def inertia(m,v):
            r=v.body("dish").ximat.reshape(3,3)
            return (r*m.body("dish").inertia)@r.T
        for c in modes():
            _,m,v,xml,*_=build(c)
            key=c["narrowphase"]
            self.assertEqual(original==xml,key=="original")
            np.testing.assert_allclose(m0.body_mass,m.body_mass)
            np.testing.assert_allclose(inertia(m0,v0),inertia(m,v),atol=1.e-13)
            np.testing.assert_allclose(v0.body("dish").xipos,v.body("dish").xipos)
            self.assertEqual(bool(m.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_NATIVECCD)),key=="legacy")
            self.assertEqual(bool(m.opt.enableflags & int(mj.mjtEnableBit.mjENBL_MULTICCD)),key!="single")
            self.assertEqual(m.opt.ccd_tolerance,1.e-9 if key=="tight" else 1.e-6)
            mesh=key=="polygon"
            self.assertEqual(m.geom("ceramic").type[0]==mj.mjtGeom.mjGEOM_MESH,mesh)
            info={}
            ob=witness.Witness(m,v,c,info)
            ob.before()
            self.assertEqual(len(ob.hands),6)
            if mesh:
                g=v.geom("ceramic")
                idx=m.mesh("disc128").id
                a=m.mesh_vertadr[idx]
                pts=m.mesh_vert[a:a+m.mesh_vertnum[idx]]@g.xmat.reshape(3,3).T + g.xpos-ob.center
                np.testing.assert_allclose(np.abs(pts@ob.normal),.005,atol=2.e-8)
                np.testing.assert_allclose(np.linalg.norm(pts[:,[0,2]],axis=1),.11,atol=2.e-8)
            v.qpos[0]+=.015
            np.testing.assert_array_equal(v0.qpos,[float.fromhex(x) for x in witness.hexes(ob.q)])

    def test_static_bounds(self):
        from robot.contact_test import certificate
        for tilt in (np.eye(3),np.diag([-1.,1.,-1.])):
            for side in (-1.,1.):
                for delta in (-.0003,0.,.000001):
                    a,b=certificate(np.array([0.,side*(.005+.008+delta),0.]),tilt,
                        np.array([.022,.008,.052]),np.zeros(3),np.array([0.,1.,0.]),.005,.11)
                    self.assertAlmostEqual(a,delta)
                    self.assertAlmostEqual(b,max(0.,-delta))
        a,b=certificate(np.array([.13,.012,0.]),np.eye(3),
            np.array([.022,.008,.052]),np.zeros(3),np.array([0.,1.,0.]),.005,.11)
        self.assertAlmostEqual(a,-.001)
        self.assertEqual(b,0.)

    def test_reproduce(self):
        import json
        from robot.ledger import ROOT
        from robot.contact_test import measure,real
        x=json.loads((ROOT/"scenes/poseclassic.json").read_text())["cases"][0]
        _,m,v,*_=build(x["scene"])
        v.qpos[:]=real(x["pose"]["q"])
        mj.mj_forward(m,v)
        b=m.geom(x["pose"]["geom"]).id
        w=measure(m,v,m.geom("ceramic").id,b,x["scene"])
        self.assertAlmostEqual(w["gap_um"],-.245,places=3)
        if mj.__version__=="3.3.7":
            self.assertEqual(len(w["hits_um"]),4)
            self.assertAlmostEqual(w["hits_um"][0],-26000.34174,places=4)
            self.assertTrue(w["too_deep"])

    def test_window_rates(self):
        c=cases()[0]
        _,m,v,*_=build(c)
        y={}
        w=witness.Windows(m,v,y)
        for i in range(1001):
            t=i*c["dt"]
            v.joint("bl").qpos[0]=.012+.010*t
            v.joint("br").qpos[0]=.015-.005*t
            w.update(t,.010)
        np.testing.assert_allclose(y["window"]["open_mm_s"],[[10.,0.]]*2)
        np.testing.assert_allclose(y["window"]["close_mm_s"],[[0.,5.]]*2)
        self.assertEqual(y["window"]["count"],[997,981])

    def test_packed_bounds(self):
        from robot.bridge import Sweep
        from robot.ledger import ROOT
        import json
        cases=json.loads((ROOT/"scenes/contactlib.json").read_text())["cases"]
        for c in cases:
            b,m,v,_,path,when=build(c)
            grip=Sweep(b,m,v)
            self.assertGreater(grip.observe(0.),.005)
            self.assertAlmostEqual(when["release"],50.85)
            self.assertLess(when["release"],path.duration)
            for ids,bounds in zip(grip.bounds.ids,(grip.bounds.ha,grip.bounds.hb)):
                for i,z in zip(ids,bounds):
                    if int(m.geom_type[i])==int(mj.mjtGeom.mjGEOM_CAPSULE):
                        r,h,_=m.geom_size[i]
                        np.testing.assert_allclose(z,[r,r,r+h])

    def test_hand_matrix(self):
        from importlib import import_module
        from scripts.loaded_trials import cases
        from robot.monitor import Monitor
        from robot import instruments
        rows=list(cases())
        self.assertEqual(len(rows),240)
        for i in range(0,len(rows),12):
            for k in range(4):
                trio=[dict(rows[i+k+j]) for j in (0,4,8)]
                self.assertEqual([q.pop("mode") for q in trio],["M","E","A"])
                for q in trio:
                    q.pop("size_trace",None)
                    q.pop("origin_case")
                self.assertEqual(trio[0],trio[1])
                self.assertEqual(trio[0],trio[2])
        for c in (rows[i*4] for i in (0,9,15,21,27,33,39)):
            b,m,v,*_=import_module("robot."+c["model"]).build(c)
            self.assertAlmostEqual(m.opt.ccd_tolerance,1.e-9)
            self.assertEqual(m.opt.ccd_iterations,100)
            checks={}
            mon=Monitor(b,m,v,instruments.loop(b,m,v,c))
            recorder=mon.center_recorder(checks)
            recorder.before()
            mj.mj_step(m,v)
            recorder.observe(0.)
            self.assertIn("deepest",checks)
            self.assertNotIn("deep_contact",mon.events)
        self.assertAlmostEqual(witness.support(mj.mjtGeom.mjGEOM_CAPSULE,[.013,.123,0.],
                               np.eye(3),np.array([0.,.8,.6])),.013+.123*.6)

    def test_signed_record(self):
        from robot.endcheck import reduce_result,fingerprint
        from robot.run import cpu_rigid
        for change in (0.,.001):
            row=dict(outcome="fail",events=["slip"],event_s=dict(slip=1.),metrics=dict(slip_mm=16.))
            c=dict(original_sha256=fingerprint(row))
            row["metrics"].update(signed_mm=[1.,-2.,3.],signed_s=3.,slip_mm=16.+change)
            reduce_result(row,c)
            self.assertEqual(row["outcome"],"fail")
            self.assertEqual(row["metrics"]["matched"],not change)
            self.assertEqual("reproduction" in row["events"],bool(change))
        with self.assertRaises(ValueError):
            cpu_rigid(dict(cpu_rigid=True),[dict(device="cuda:0",model="sink")])
        with self.assertRaises(ValueError):
            cpu_rigid(dict(cpu_rigid=True),[dict(model="spread")])
        self.assertTrue(cpu_rigid(dict(cpu_rigid=True),[dict(model="endcheck")]))
