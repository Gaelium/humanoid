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
