from unittest import TestCase
import numpy as np
from robot.edge_energy import rounded,force,strain
from robot.constitutive import energy,hinges
from robot.textile import rectangle


class LocalEnergyTests(TestCase):
    def test_closest_side_at_end(self):
        h=np.array([[.008,.052,.029]])
        p=np.array([[0.,0.,-.030],[0.,.053,-.025],[.010,.053,-.021],[.009,0.,.0],
                    [.011,.056,-.0210001]])
        d,n,r=rounded(p,h)
        self.assertAlmostEqual(d[0],.001)
        self.assertAlmostEqual(d[4],.005)
        np.testing.assert_array_equal(r,[0,1,3,3,2])
        np.testing.assert_allclose(np.linalg.norm(n,axis=1),1.)
        np.testing.assert_allclose(n[[0,1,3]],[[0.,0.,-1.],[0.,1.,0.],[1.,0.,0.]])

    def test_contact_work(self):
        c=dict(density=.3046,stiffness=50.e6,damping=.35,dt=1./96000,radius=.0015)
        p=np.array([[[[.009,0.,.0]]]])
        h=np.array([[.008,.052,.029]])
        v=np.zeros_like(p)
        v[...,1]=200.
        d=force(c,p,h,v*0.,v,np.array([.85]),np.array([2.e-6]))
        np.testing.assert_allclose(d["force"],[[[[.05,-.0425,0.]]]])
        self.assertAlmostEqual(d["normal"].item(),.5*100.*.0005**2)
        v[...,0]=100.
        d=force(c,p,h,v*0.,v,np.array([.85]),np.array([2.e-6]))
        np.testing.assert_allclose(d["force"],0.)

    def test_local_elastic_sum(self):
        c=dict(modulus=1800.,bend=1.e-5,weft=740.,nu=.10,shear=74.)
        s=rectangle((7,9),(.12,.24))
        rng=np.random.default_rng(11)
        pos=s.vertices+rng.normal(0.,.001,(4,*s.vertices.shape))
        d=strain(c,s.vertices,pos,s.triangles,hinges(s)[0])
        for i,x in enumerate(pos):
            a,b=energy(s,x,c)
            self.assertAlmostEqual(d["membrane"][i],a)
            self.assertAlmostEqual(d["bend"][i],b)
