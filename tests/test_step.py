import unittest
import numpy as np
from robot.run import expand
from robot.stand import build
from robot.pad_shape import aliases,solid,STEP,STRIP
from scripts.step_trials import rigid,outboard,spread


class Stepped(unittest.TestCase):
    def test_matching_widths(self):
        a,b=expand(rigid(True)),expand(rigid(False))
        full=expand(outboard())[:60]
        self.assertEqual(a,[dict(c,shoe_span=.044)for c in full])
        self.assertEqual(b,[dict(c,shoe="stepped")for c in full])
        self.assertEqual(len(spread([.078,.087,.096])),10)
        for i in (0,9,15):
            _,old,*_=build(full[i])
            _,new,*_=build(b[i])
            np.testing.assert_allclose(old.body_mass,new.body_mass)
            ids=aliases(new)
            self.assertEqual(len(ids),8)
            for key in ("al","ar","bl","br"):
                pad,strip,nose=[new.geom(key+k) for k in ("pad","strip","nose")]
                self.assertAlmostEqual(pad.size[2]*2,.104)
                self.assertAlmostEqual(strip.size[2]*2,STRIP)
                self.assertAlmostEqual(nose.size[1]*2,STRIP)
                self.assertAlmostEqual(pad.pos[0]+pad.size[0],strip.pos[0]-strip.size[0])
                self.assertAlmostEqual(nose.pos[0],strip.pos[0]+strip.size[0])
                self.assertAlmostEqual(nose.pos[0]+nose.size[0]-.12,.029)
                self.assertEqual(ids[strip.id],pad.id)
                self.assertEqual(ids[nose.id],pad.id)
        points,faces=solid("round",STRIP,True)
        self.assertAlmostEqual(np.ptp(points[:,0]),STEP)
        self.assertAlmostEqual(np.ptp(points[:,2]),STRIP)
        self.assertEqual(len(faces),2*len(points)-4)

    def test_cutback(self):
        from robot.fingers import distance,tips
        from robot.cycle import build
        from scripts.shoulder_trials import trials
        import mujoco as mj
        pose=np.array([0.,0.,0.,0.,0.,0.,1.])
        for c in trials()[::7]:
            b,m,v,xml,*_=build(c)
            step=c["cutback"]
            finger=tips(dict(gripper="stepped",cutback=step))[0]
            x=m.geom("blpad")
            self.assertAlmostEqual(x.pos[0]+x.size[0],b.d.offset+.029-step)
            self.assertAlmostEqual(2*m.geom("blstrip").size[0],step-.008)
            self.assertEqual(m.geom("blpad").type[0],mj.mjtGeom.mjGEOM_BOX)
            self.assertAlmostEqual(distance(np.array([[0.,.04,step-.029]]),pose,finger)[0],0.)
            verts,_=solid("round",STRIP,True,step)
            self.assertAlmostEqual(np.ptp(verts[:,0]),step)
            if step==STEP:
                self.assertEqual(xml,build({k:v for k,v in c.items() if k!="cutback"})[3])
        for d in (.008,.04):
            with self.assertRaises(ValueError):
                tips(dict(gripper="stepped",cutback=d))

    def test_signed_clearance(self):
        from robot.fingers import distance,tips
        pose=np.array([0.,0.,0.,0.,0.,0.,1.])
        tip=tips(dict(gripper="stepped"))[0]
        p=np.array([[0,0,-29],[0,21,-29],[0,37,-29],[0,37,-11],[0,22,-11],
                    [0,21,-10],[0,18,-8],[0,-21,-10],[7.6,21,-10],[9,30,-13],
                    [0,0,0],[8,0,-21],[8,0,29],[2,51,12],[0,23,-12]])*.001
        truth=[0,0,15,0,0,-2**.5,-5,-2**.5,-.4,5**.5,-8,0,0,-1,1]
        np.testing.assert_allclose(1000.*distance(p,pose,tip),truth,atol=1.e-8)
        v,_=solid("round",STRIP,True)
        p=v[:,[1,2,0]]*[1.,-1.,-1.]
        np.testing.assert_allclose(distance(p,pose,tip),0.,atol=1.e-9)
