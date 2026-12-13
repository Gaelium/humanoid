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
