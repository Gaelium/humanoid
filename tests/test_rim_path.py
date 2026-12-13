from math import pi
import unittest
import numpy as np
from robot import home_transfer as transfer,home_motion as motion
from robot.machine import rot
from robot.run import expand
from scripts.rim_trials import aligned


class Tilted(unittest.TestCase):
    def test_wall_and_turn(self):
        for c in expand(aligned(True)):
            if c["task"]=="spoon" or c["short_end"] or c["mode"]=="E":
                continue
            z,p,i=transfer.commands(c)
            self.assertTrue(i["executed"])
            d=z["room"]
            start,end=motion.targets(p.scene)[0][1],motion.targets(p.scene)[3][1]
            self.assertAlmostEqual(end[3]-start[3],motion.TURN)
            self.assertAlmostEqual(p.gap,.018)
            j=p.names.index("Transfer")
            for s in np.linspace(p.path.t[j],p.path.t[j+1],21):
                _,pair,_,_,_=p.at(s)
                relative=pair[0,:2]-pair[1,:2]
                radius=np.linalg.norm(relative)*.5
                self.assertAlmostEqual(radius,np.linalg.norm(motion.contact(p.scene)[-1]))
                self.assertAlmostEqual(pair[1,3]-pair[0,3],pi)
                for pose in pair:
                    axis=rot(*pose[3:])[:,0]
                    outward=(pose[:2]-pair[:,:2].mean(axis=0))/radius
                    self.assertLess(axis[:2]@outward,0.)
                    line=pose[:3]+axis*(pose[2]-d["z"]-motion.RAISE-d["dims"][2])/(-axis[2])
                    self.assertAlmostEqual(np.linalg.norm(line[:2]-pair[:,:2].mean(axis=0)),.5*d["dims"][0]-.004)

    def test_stem_avoids_scoop(self):
        for c in expand(aligned(False)):
            if c["task"]!="spoon":
                continue
            d=transfer.domain.conditions(c)
            _,width,_,offset=motion.contact(dict(d,strategy="stem"))
            a,b,_,_=d["dims"]
            self.assertLess(offset[0]+.032,a*.225)
            self.assertAlmostEqual(width,.60*b)

    def test_runway(self):
        from scripts.rim_entry import entry
        c=next(k for k in expand(entry()) if k["along"])
        z,p,i=transfer.commands(c)
        self.assertTrue(i["executed"])
        for phase,sign in (("Descend",1),("Clear lip",-1)):
            j=p.names.index(phase)
            a,b=p.path.values[j:j+2,1:].reshape(2,2,6)
            for u,v in zip(a,b):
                R=rot(*u[3:])
                np.testing.assert_allclose(v[:3]-u[:3],sign*.039*R[:,0],atol=1.e-9)
                self.assertAlmostEqual((v[:3]-u[:3])@R[:,1],0.)
                np.testing.assert_allclose(u[3:],v[3:])
        self.assertTrue(z["load_audit"])

    def test_shoulder(self):
        from scripts.lip_trials import witness,lip
        for j in (0,1):
            c=expand(lip(True))[j]
            old=witness(dict(c,shallow=False))
            self.assertGreater(old["arpad wall2"],3.5)
            self.assertEqual(witness(c),{})

    def test_landing_uses_wrist(self):
        from robot.landing import Landing
        from scripts.landing_trials import placement
        checks=[]
        for c in expand(placement())[:2]:
            z,p,i=transfer.commands(c)
            law=Landing(z,p)
            self.assertTrue(i["executed"])
            for k in np.arange(law.begin,law.release+.6,.002):
                w=2. if k<law.drop else -4.
                poses=np.zeros((2,6))
                law.apply(k,poses,[w,w])
                self.assertAlmostEqual(poses[0,2],poses[1,2])
                self.assertTrue(-.00175<=poses[0,2]<=.0025)
            checks.append(law)
        fixed,feedback=checks
        self.assertEqual(fixed.zero,feedback.zero)
        self.assertEqual(fixed.offset,0.)
        self.assertGreater(feedback.offset,.002)
        self.assertAlmostEqual(fixed.force,feedback.force)
        self.assertAlmostEqual(feedback.force,12.,delta=.4)
        self.assertEqual(len(feedback.log),28)
