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
