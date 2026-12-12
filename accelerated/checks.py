"""Numerical checks in the optional environment. No NVIDIA device needed."""
import unittest
import json

import numpy as np
from robot.ledger import ROOT,environment
from robot.run import expand
from robot import drop,textile


class NewtonCheck(unittest.TestCase):
    def test_ballistic_start(self):
        plan=json.loads((ROOT/"scenes/vbdcpu.json").read_text())
        self.assertIn("warp-lang",environment(plan))
        c=expand(plan)[0]
        with drop.device(c,300) as meter:
            self.assertIsNone(meter)
            sheet=textile.rectangle((7,5),(.24,.16))
            x=sheet.vertices+[.32,-.08,.25]
            world=drop.World(c,sheet,x,boxes=textile.table(0.))
            world.prepare(6)
            world.tick()
            target=.25-9.81*c["dt"]**2*21
            np.testing.assert_allclose(world.positions()[:,2],target,atol=5e-6)
            self.assertEqual(world.scores()[1],[])
            self.assertAlmostEqual(world.mass,.24*.16*c["density"],places=6)

    def test_free_edge_geometry(self):
        c=expand(json.loads((ROOT/"scenes/vbdcpu.json").read_text()))[0]
        r={}
        drop.solve(dict(c,mesh=[7,5],duration=.2),r)
        self.assertEqual(r["events"],[])
        m=r["metrics"]
        self.assertGreaterEqual(m["support_pairs"],35)
        self.assertLess(max(abs(d) for d in m["edge_mm"]),1.)


if __name__=="__main__":
    unittest.main()
