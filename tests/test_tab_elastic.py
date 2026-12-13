"""Manufactured mechanical checks independent of the optional CAD and mesh readers."""
import unittest
import numpy as np
from hardware.fea import solid


class TabFEM(unittest.TestCase):
    def test_constant_strain(self):
        self.assertLess(solid.patch(),1.e-10)

    def test_volume_and_stability(self):
        x=np.vstack((np.zeros((1,3)),np.eye(3)))
        tet=np.array([[0,1,2,3]])
        k,v,g,d=solid.build(x,tet,2000.,.35)
        self.assertAlmostEqual(v.sum(),1./6.)
        matrix=k.toarray()
        np.testing.assert_allclose(matrix,matrix.T,atol=1.e-12)
        eig=np.linalg.eigvalsh(matrix)
        self.assertEqual(np.count_nonzero(eig>1.e-6),6)
        self.assertLess(np.max(abs(eig[:6])),1.e-9)
        loads=np.zeros((2,4,3))
        loads[0,3,2]=1.
        loads[1,3,2]=-2.
        u,r=solid.solve(k,loads,np.array([True,True,True,False]))
        np.testing.assert_allclose(u[1],-2*u[0])
        np.testing.assert_allclose(r.sum(axis=1),-loads.sum(axis=1),atol=1.e-10)
        self.assertAlmostEqual(u[0,3,2],6./d[2,2])
        with self.assertRaises(ValueError):
            solid.geometry(x,tet[:,[0,1,3,2]])
        with self.assertRaises(ValueError):
            solid.tensor(2.e3,.5)

    def test_eccentric_seat_moment(self):
        x=np.array([[126.,5.,-15.],[134.,5.,-15.],[126.,5.,15.],[134.,5.,15.]])
        w=solid.distribution(x,np.array([2.,1.,1.,2.]),(155.,0.))
        self.assertGreater(w.max(),1.)
        self.assertLess(w.min(),-1.)
        self.assertAlmostEqual(w.sum(),1.)
        np.testing.assert_allclose(w@x,[155.,5.,0.],atol=1.e-8)
        f=np.zeros_like(x)
        f[:,1]=36*w
        np.testing.assert_allclose(np.cross(x,f).sum(axis=0),[0.,0.,5580.],atol=1.e-7)
