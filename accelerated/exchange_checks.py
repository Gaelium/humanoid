"""Run the exchange kernels locally on Warp CPU, including their return wrenches."""
import unittest
import numpy as np
import mujoco as mj
import warp as wp

from scripts.hybrid_trials import trial,defaults
from robot import coupled_room as model,hybrid_pick as link
from robot.shell import Shell
from robot.coupling import Exchange


class ActionReaction(unittest.TestCase):
    def test_real_rigid_projection(self):
        for end in ("","ab"):
            c=dict(defaults(),**trial(end,4))
            z,p,_=model.room.prepare(c)
            _,m,v,_=model.rigid(z,p)
            u=model.Interface(m,v,z,np.zeros(3))
            v.qvel[:]=np.random.default_rng(18).normal(0.,.08,len(v.qvel))
            mj.mj_step1(m,v)
            packet=u.measure()
            np.testing.assert_allclose(np.linalg.det(packet[:,1:4]),1.)
            for j,k in enumerate(u.keys):
                nose=packet[j,0]+(u.profile[j]*.006)*packet[j,1]-(.027 if end else .021)*packet[j,3]
                np.testing.assert_allclose(nose,v.geom(k+"nose").xpos,atol=1.e-9)
            previous=v.qfrc_applied.copy()
            u.apply(np.random.default_rng(7).normal(size=(2,2,3)))
            self.assertLess(u.power_gap,2.e-12)
            self.assertGreater(np.linalg.norm(u.loads),1.)
            u.release()
            np.testing.assert_allclose(previous,v.qfrc_applied,atol=1.e-12)

    def test_material(self):
        for article in ("sock","towel"):
            z,_,_=model.room.prepare(dict(defaults(),**trial("ab",4,task=article)))
            areas=[]
            for h in (4,2):
                piece,g,x,_=model.textile(z,h)
                a=link.parameters(dict(defaults(),**trial("ab",h)),piece,g)
                self.assertIs(type(a["density"]),float)
                self.assertAlmostEqual(g.area*a["density"],piece.mass)
                np.testing.assert_allclose(np.ptp(x[:,0]),piece.size[0],atol=1.e-10)
                self.assertLess(np.max(abs(g.strain(x))),1.e-10)
                areas.append(g.area)
            self.assertLess(abs(areas[0]/areas[1]-1.),.0005)

    def test_coupled_patch(self):
        with wp.ScopedDevice("cpu"):
            for end in ("","ab"):
                c=dict(defaults(),**trial(end,4))
                z,p,_=model.room.prepare(c)
                piece,g,x,origin=model.textile(z,4)
                _,m,v,_=model.rigid(z,p)
                arm=model.Interface(m,v,z,origin)
                arm.measure()
                a=link.parameters(c,piece,g)
                s=Shell(a,g,x)
                hand=Exchange(a,s,arm)
                # Place one test finger just inside the outer fiber radius.
                for k in range(2):
                    arm.packet[k]=np.vstack(([k*.2,0.,.03295],np.eye(3),[.025,0.,0.],[0.,0.,0.]))
                hand.reset(s)
                hand.before(s,0)
                normal=hand.output.numpy()
                f=s.force.numpy()/4294967296.
                tau=np.cross(x-arm.packet[0,0],f).sum(axis=0)
                self.assertGreater(normal[0,2,0],.01)
                self.assertGreater(normal[0,0,2],0.)
                self.assertEqual(hand.high.numpy()[0],0.)
                self.assertEqual(np.linalg.norm(normal[1]),0.)
                np.testing.assert_allclose(f.sum(axis=0)+normal[0,0],0.,atol=2.e-5)
                np.testing.assert_allclose(tau+normal[0,1],0.,atol=2.e-6)
                arm.packet[0,0,2]=.029
                hand.pose.assign(arm.packet)
                hand.before(s,1)
                self.assertTrue(hand.high.numpy()[0])

    def test_movie_geometry(self):
        from robot import coupled_film as cf
        z,p,_=model.room.prepare(dict(defaults(),**trial("ab",4)))
        _,m,v,_=model.rigid(z,p)
        mj.mj_forward(m,v)
        parts=cf.model_parts(m)
        self.assertEqual(m.ngeom,len(parts))
        for i,cloud in enumerate(cf.moving(parts,v)):
            self.assertTrue(np.isfinite(cloud).all())
            if m.geom_type[i]==int(mj.mjtGeom.mjGEOM_PLANE):
                continue
            mid=(cloud[:,:3].min(0)+cloud[:,:3].max(0))*.5
            np.testing.assert_allclose(mid,v.geom_xpos[i],atol=1.e-6)
