"""A small independently loaded stack and the full unprepared pile geometry."""
import unittest
import numpy as np
import warp as wp

from robot import coupled_room as model,hybrid_pick as link,reduction
from robot.textile import rectangle,Sheet
from robot.quadrature import samples
from robot.shell import Shell
from robot.traction import Load
from robot.self_touch import SelfTouch
from robot.coupling import Exchange
from scripts.hybrid_trials import defaults,trial


def patch(z=(.0015,.0041,.007)):
    a=rectangle((3,3),(.008,.008))
    v=np.vstack([a.vertices+[0.,0.,j*.25] for j in range(3)])
    g=Sheet(v,np.vstack([a.triangles+9*j for j in range(3)]))
    x=np.vstack([a.vertices+[0.,0.,h] for h in z])
    strata=[(9,.0015,.3),(9,.001,.4),(9,.002,.8)]
    c=dict(defaults(),task="pinch",radius=.002,strata=strata,density=.5,
           substeps=60,ramp_s=.01,dt=1./240000,device="cpu")
    return c,g,x


def forces(s):
    return (s.force.numpy().astype(float)/reduction.SCALE).reshape(3,9,3).sum(axis=1)


class Layers(unittest.TestCase):
    def test_registered_mass_and_rest(self):
        with wp.ScopedDevice("cpu"):
            for h,count in ((4,10644),(2,13894)):
                c=dict(defaults(),**trial("ab",h,task="pile"))
                z,p,info=model.room.prepare(c)
                self.assertTrue(info["executed"])
                piece,g,x,o,parts=model.pile(z,h)
                self.assertEqual(len(x),count)
                self.assertLess(np.max(abs(g.strain(x))),1.e-10)
                self.assertAlmostEqual(piece.mass,.086)
                s=Shell(link.parameters(c,piece,g),g,x)
                index=np.cumsum([len(a.vertices) for a in parts])
                weights=np.split(s.mass.numpy(),index[:-1])
                for fact,a,w in zip(piece.layers,parts,weights,strict=True):
                    np.testing.assert_allclose(w,fact["mass"]*a.mass_fraction,rtol=2.e-7)
                ids,_,area=samples(g,c["order"])
                self.assertLess(reduction.check_terms(g,c,len(ids),2),2**23)
                self.assertTrue((np.ptp(s.material.numpy()[ids,2],axis=1)==0).all())
                self.assertAlmostEqual(g.area,area.sum())

    def test_layers_touch_only_at_actual_thickness(self):
        c,g,x=patch()
        with wp.ScopedDevice("cpu"):
            s=Shell(c,g,x)
            op=SelfTouch(c,s)
            op.before(s,0)
            # The 0.1 mm overlap is between the sock and middle cloth.
            # Bottom and middle are actually separated by 0.1 mm.
            q=forces(s)
            load=.008**2*c["stiffness"]*.0001
            np.testing.assert_allclose(q[:,2],[0.,-load,load],atol=3.e-6)
            np.testing.assert_allclose(q.sum(axis=0),0.,atol=1.e-8)
            self.assertAlmostEqual(op.high.numpy()[7],.0001/.003,places=5)
            self.assertGreater(np.max(op.peers.numpy()),0)
            op.reset(s)
            self.assertEqual(np.max(op.peers.numpy()),0)

    def test_floor_resolves_individual_radii(self):
        c,g,x=patch((.0014,.001,.0019))
        with wp.ScopedDevice("cpu"):
            s=Shell(c,g,x)
            load=Load(c,g)
            s.clock=wp.zeros(1,dtype=int)
            load.before(s,0)
            answer=.008**2*c["stiffness"]*.0001
            weight=.008**2*np.array([.3,.4,.8])*9.81
            np.testing.assert_allclose(forces(s)[:,2]+weight,[answer,0.,answer],atol=3.e-6)

    def test_loaded_layer_is_identifiable(self):
        c,g,x=patch((0.,0.,0.))
        setup=dict(defaults(),**trial("",4,task="pile"))
        z,p,_=model.room.prepare(setup)
        _,m,v,_=model.rigid(z,p)
        with wp.ScopedDevice("cpu"):
            for which in range(3):
                xyz=x.copy()
                xyz[:,0]+=np.repeat([.20 if k!=which else 0. for k in range(3)],9)
                s=Shell(c,g,xyz)
                u=model.Interface(m,v,z,np.zeros(3))
                for k in range(2):
                    point=[.004-.1*k,.004,.029+c["strata"][which][1]-.0001]
                    u.packet[k]=np.vstack((point,np.eye(3),[0.,0.,0.],[0.,0.,0.]))
                hand=Exchange(c,s,u)
                hand.before(s,0)
                q=hand.output.numpy()
                self.assertGreater(q[0,2,int(which!=2)],0.)
                self.assertEqual(q[0,2,int(which==2)],0.)
                np.testing.assert_allclose(forces(s).sum(axis=0)+q[0,0],0.,atol=5.e-7)
                self.assertEqual(hand.high.numpy()[0],0.)

    def test_bad_pattern_fails_closed(self):
        c,g,x=patch()
        with wp.ScopedDevice("cpu"):
            c["strata"]=[(8,.0015,.3),(10,.001,.4),(9,.002,.8)]
            with self.assertRaisesRegex(ValueError,"spans"):
                Shell(c,g,x)
