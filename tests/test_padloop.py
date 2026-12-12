import json
import unittest

import numpy as np

from robot import counter,register,depth
from robot.run import expand
from robot.ledger import ROOT


class PadLoop(unittest.TestCase):
    def test_observed_top_and_tool(self):
        g=expand(json.loads((ROOT/'scenes/padpilot.json').read_text()))
        c=g[-1]
        b,m,v,xml,*_=counter.build(c)
        self.assertEqual(b.arms,[(1,"a"),(-1,"b")])
        z=depth.Synthetic(register.COUNTER,c["seed"]).read(m,v)
        out=register.worktop(register.COUNTER.cloud(z),depth=c["depth"])
        self.assertLess(np.linalg.norm(np.subtract(out.cup,c["cup"])),.004)
        self.assertLess(np.linalg.norm(np.subtract(out.post,v.geom('grip').xpos[:2])),.005)
        self.assertLess(abs(out.surface-counter.TOP-c["dz"]),.003)
        self.assertEqual(xml,counter.build(g[4])[3])

    def test_halt_before_contact(self):
        g=expand(json.loads((ROOT/'scenes/counterfault.json').read_text()))
        for i in (0,1,3,4):
            c=g[i]
            b,m,v,*_=counter.build(c)
            cam=depth.Synthetic(register.COUNTER,c["seed"],blind=c.get("blind",0))
            result,errors=register.capture_fit(cam,m,v,register.worktop)
            self.assertIsNone(result)
            self.assertEqual(len(errors),2)
