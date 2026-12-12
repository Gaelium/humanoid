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

    def test_descent_retimes_only_approach(self):
        cases=expand(json.loads((ROOT/'scenes/padslow.json').read_text()))
        for a,b in zip(cases[:5],cases[5:10]):
            p,*old=counter.trajectory(a)
            q,*new=counter.trajectory(b)
            np.testing.assert_allclose(p.values,q.values)
            np.testing.assert_allclose(np.array(q.t[1:])-p.t[1:],.70)
            np.testing.assert_allclose(np.subtract(new,old),.70)
            self.assertGreater(-p.at(.5)[1][2],.12)
            self.assertLess(-q.at(.85)[1][2],.10)
