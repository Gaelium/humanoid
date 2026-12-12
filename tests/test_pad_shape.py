import unittest
from importlib import import_module
import numpy as np

from robot.pad_shape import profile,solid,RADIUS,HALF,SEGMENTS
from scripts.nose_trials import draw


class GeneralPad(unittest.TestCase):
    def test_envelope_and_winding(self):
        from collections import Counter
        for name in ("flat_mesh","round"):
            p=profile(name)
            v,f=solid(name)
            np.testing.assert_allclose(v.max(axis=0),HALF,atol=1.e-10)
            np.testing.assert_allclose(v.min(axis=0),-HALF,atol=1.e-10)
            a,b,c=v[f].transpose(1,0,2)
            volume=np.einsum("ij,ij->i",a,np.cross(b,c))/6
            self.assertTrue(np.all(volume>0.))
            area=np.prod(HALF[:2])*4
            if name=="round":
                self.assertAlmostEqual(p[1,0]-p[0,0],.05)
                area-=RADIUS**2*(2-.5*np.pi)
                self.assertLess(RADIUS*(1.-np.cos(.5*np.pi/SEGMENTS)),.00001)
            self.assertAlmostEqual(volume.sum()/(2*HALF[2]*area),1.,places=3)
            edges=Counter((a,b)for face in f for a,b in zip(face,np.roll(face,-1)))
            self.assertTrue(all(edges[a,b]==edges[b,a]==1 for a,b in edges))

    def test_load_in_all_plants(self):
        rows=list(draw())
        self.assertEqual(len(rows),45)
        for name in ("stand","counter","cycle","sink"):
            c=next(r for r in rows if r["model"]==name)
            build=import_module("robot."+name).build
            b,m,v,*_=build(c)
            q=v.qpos.copy()
            for face in ("flat_mesh","round"):
                _,n,z,*_=build(dict(c,shoe=face))
                np.testing.assert_allclose(z.qpos,q,atol=1.e-10)
                np.testing.assert_allclose(n.body_mass,m.body_mass,atol=1.e-10)
                for tag in "ab":
                    for key in "lr":
                        self.assertTrue(n.geom(tag+key+"pad").id>=0)
                self.assertEqual(n.nmesh,m.nmesh+1)

    def test_shaft_and_nose_agree_with_cloth_surface(self):
        from robot.fingers import tips,distance
        tip=tips(dict(gripper="round"))[0]
        pose=np.array([0.,0.,0.,0.,0.,0.,1.])
        v,_=solid("round")
        p=v[:,[1,2,0]]*[1,-1,-1]
        np.testing.assert_allclose(abs(p).max(axis=0),tip.support,atol=1.e-12)
        p[:,1]=0.
        np.testing.assert_allclose(distance(p,pose,tip),0.,atol=1.e-12)
        x=np.array([[0.,0.,-.029],[0.,0.,-.021],[.008,0.,-.029],[0.,.053,.029],[.007,.051,.028]])
        np.testing.assert_allclose(distance(x,pose,tip),[0.,-.008,(np.sqrt(2)-1.)*.008,.001,-.001],atol=1.e-12)

    def test_collision_union_preserves_inertia_and_one_sensor_per_jaw(self):
        from robot.stand import build
        from robot.pad_shape import aliases
        c=next(draw())
        for original,compound in [("flat_mesh","flat_pair"),("round","round_pair")]:
            _,m,*_=build(dict(c,shoe=original))
            _,n,*_=build(dict(c,shoe=compound))
            for key in ("body_inertia","body_mass","body_ipos","body_iquat"):
                np.testing.assert_allclose(getattr(n,key),getattr(m,key),atol=1e-12)
            ids=aliases(n)
            self.assertEqual(len(ids),4)
            for jaw in ("al","ar","bl","br"):
                main=n.geom(jaw+"pad")
                nose=n.geom(jaw+"nose")
                self.assertEqual(ids[nose.id],main.id)
                self.assertEqual(n.geom(jaw+"skin").contype[0],0)
                self.assertAlmostEqual(nose.pos[0]+nose.size[0],main.pos[0]+.033)
                self.assertAlmostEqual(nose.pos[1],main.pos[1])

    def test_span_and_tool_setup(self):
        from robot.stand import build
        from robot.fingers import tips
        from scripts.slide_load import contact_width,guide
        from robot.run import expand
        controls=list(draw())
        for span in [.020,.044,.072,.104]:
            c=dict(controls[0],shoe="round_pair",shoe_span=span,gripper="round")
            _,m,*_=build(c)
            tip=tips(c)[0]
            self.assertEqual(tip.half[1],span/2)
            self.assertAlmostEqual(m.geom("blpad").size[2],span/2)
            self.assertAlmostEqual(m.geom("brnose").size[1],span/2)
            self.assertAlmostEqual(m.body("brfinger").mass[0],.109)
            v,_=solid("round",span)
            self.assertAlmostEqual(np.ptp(v[:,2]),span)
        for span in (0.,.106):
            with self.assertRaises(ValueError):
                solid("round",span)
        for cohort,k in [(guide(),96),(contact_width(),135)]:
            self.assertEqual(len(expand(cohort)),k)
            for c in cohort["cases"]:
                self.assertFalse(cohort["grid"].keys()&c.keys())
