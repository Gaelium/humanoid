"""The new plane is invalid for an edge, underside or any unrelated body."""
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from cx import top_contact as top


class Interior(unittest.TestCase):
    def test_slab_limits(self):
        table = dict(center=[.9,0.,.685],half=[.336,.560,.02])
        q = np.broadcast_to([.9,0.,.705],(20,3,3)).copy()
        np.testing.assert_allclose(top.interior(table,q),
                                   ([336.,560.,40.]-np.hypot(37.,4.)),rtol=0.,atol=1.e-10)
        for axis,sign in ((0,1),(0,-1),(1,1),(1,-1),(2,-1)):
            a = q.copy()
            idx = (7,1,axis)
            a[idx] = table["center"][axis]+sign*(table["half"][axis]-top.RADIUS-2*top.RESERVE)
            top.interior(table,a)
            a[idx] += sign*1.5*top.RESERVE
            with self.subTest(axis=axis,sign=sign), self.assertRaises(RuntimeError):
                top.interior(table,a)
        q[7,2,1] = np.nan
        with self.assertRaises(RuntimeError):
            top.interior(table,q)

    def test_only_one_pair(self):
        raw = b'''<mujoco><worldbody>
          <geom name="surface" type="box" size=".3 .4 .02" pos="0 .1 .68" priority="2"/>
          <body name="article"><geom name="foot" type="cylinder"/></body>
          <geom name="pad"/><geom name="camera" contype="0" conaffinity="0"/>
          </worldbody></mujoco>'''
        doc = ET.fromstring(top.xml(raw))
        s = doc.find(".//geom[@name='worktop_flat']")
        self.assertEqual(s.get("priority"),"2")
        self.assertAlmostEqual(float(s.get("pos").split()[2]),.7,places=14)
        gs = [doc.find(f".//geom[@name='{k}']") for k in ("surface","foot","pad","camera","worktop_flat")]
        m = SimpleNamespace(**{"geom_"+k:np.array([int(g.get(k,1)) for g in gs])
                              for k in ("contype","conaffinity")})
        pairs = np.argwhere(np.triu(top.mask(m)))
        self.assertEqual(pairs.tolist(),[[0,2],[1,2],[1,4]])

    def test_no_trading_failed_worlds(self):
        old = dict(failures=[1,2,3],labels=[93])
        self.assertTrue(top.gate(old,dict(failures=[2],labels=[93])))
        self.assertTrue(top.gate(old,dict(failures=[],labels=[])))
        self.assertFalse(top.gate(old,old))
        self.assertFalse(top.gate(old,dict(failures=[4],labels=[])))
        self.assertFalse(top.gate(old,dict(failures=[1],labels=[2])))
