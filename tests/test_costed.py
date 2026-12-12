import unittest
import numpy as np
from robot.floor import prepare
from robot.machine import BELT, CAN
from robot.run import expand


class CostedTest(unittest.TestCase):
    def test_carriage_cable(self):
        for d in [BELT,CAN]:
            b,m,v,_ = prepare(dict(design=d.name,strategy="drive",tool="stick",linked=True))[:4]
            for _,tag in b.arms:
                self.assertAlmostEqual(sum(v.joint(tag+n).qpos[0] for n in ["lift","weight"]),1.63)
            self.assertTrue(np.all(np.asarray(d.continuous)<np.asarray(d.peak)))
            self.assertFalse(any(m.geom(a).name.endswith("ballast") or
                                 m.geom(z).name.endswith("ballast") for a,z in v.contact.geom))

    def test_holdout(self):
        import json
        from pathlib import Path
        cases=expand(json.loads(Path("scenes/holdposition.json").read_text()))
        self.assertEqual(len({c["seed"] for c in cases}),100)
        self.assertTrue(all(not c["compensated"] and c["mode"]=="E" for c in cases))
