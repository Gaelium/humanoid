"""First live integration group of the cut-panel rig on the Warp CPU backend."""
import json
import unittest
import numpy as np

from robot.ledger import ROOT
from robot.run import expand


class GarmentCheck(unittest.TestCase):
    def test_joins_and_gravity(self):
        from robot import garment,fold_path,garment_path
        from robot.guide import Guided
        from robot.shell import Shell
        from robot.traction import Load
        from robot.self_touch import SelfTouch
        from robot.stitches import Seams
        from robot.weave import device
        c=expand(json.loads((ROOT/"scenes/garmentslow.json").read_text()))[0]
        c.update(device="cpu")
        with device(c,650):
            case=garment.build(c)
            # Test a uniform perturbation applied to just the upper chart,
            # before the two falling panels have reached the table.
            x=case.x.copy()
            x[case.pattern.n:,2]+=.00025
            s=Shell(c,case.sheet,x)
            s.boxes=case.geometry()[1]
            steps=60
            q=garment_path.request(c,c["dt"]*np.arange(steps+1))
            hand=Guided(c,s,case.pattern.n,command=(q,fold_path.velocity(q,s.dt)),claws=garment.tips(c)*2)
            joins=Seams(c,case.pattern,s,hand)
            sequence=[joins,Load(dict(c,task="pinch"),s.sheet),SelfTouch(c,s),hand]
            s.prepare(steps,sequence)
            s.tick()
            y=s.positions()
            m,events=s.scores()
            self.assertEqual(events,[])
            self.assertEqual(hand.signals.shape,(steps,8))
            self.assertAlmostEqual(m["extension_mm"],.25,places=4)
            self.assertAlmostEqual(m["link_N"],.20,places=4)
            f=case.sheet.mass_fraction
            self.assertAlmostEqual(f@(y-x)[:,2],-9.81*s.dt**2*steps*(steps+1)/2,places=8)
            self.assertGreater(np.ptp((y-x)[:,2]),.0001)
            self.assertEqual(s.clock.numpy()[0],steps)
