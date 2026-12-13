from types import SimpleNamespace
import json
import unittest

import mujoco as mj
import numpy as np

from robot.ledger import ROOT
from robot.normal_load import Directions,Clearance,face
from robot.contact_test import real
from robot.sink import build
from robot.witness import Witness


class TestNormals(unittest.TestCase):
    def test_loaded_on_last_sample(self):
        stats={}
        x=Clearance(stats)
        for t,f in ((0,1.),(5,.04),(6,0.),(7,.05),(8,2.)):
            x.observe(t,[f,0.],.001)
        self.assertEqual(stats["recontact"],dict(first_ms=5,clear_ms=None,returns=1,
                                                  maximum_N=2.,loaded_ms=2.,last_sample_ms=8))

    def test_repeated_touch(self):
        stats={}
        x=Clearance(stats)
        for t,f in enumerate([4.,.05,.049,.04,1.,.5,0.,0.,.2,.02]):
            x.observe(t,[0.,f],.001)
        self.assertEqual(stats["recontact"],dict(first_ms=2,clear_ms=9,returns=2,
                                                  maximum_N=1.,loaded_ms=3.,last_sample_ms=9))

    def test_edge_is_ambiguous(self):
        n=np.array([0.,1.,0.])
        self.assertIsNone(face(np.array([.11,.005,0.]),n,.11,.005))
        self.assertIsNone(face(np.array([.10,0.,0.]),n,.11,.005))
        for sign in (-1.,1.):
            np.testing.assert_allclose(face(n*.0045*sign,n,.11,.005),-sign*n)

    def test_frozen_rail(self):
        common=json.loads((ROOT/"scenes/railclassic.json").read_text())["common"]
        c=common["scene"]
        _,m,v,*_=build(c)
        v.qpos[:]=real(common["event"]["q"])
        mj.mj_forward(m,v)
        checks={}
        mon=SimpleNamespace(events={})
        observer=Witness(m,v,c,checks)
        observer.before()
        probe=Directions(m,v,observer,checks)
        probe.observe(14.502,mon)
        brush=checks["directions"]["brush"]
        self.assertGreater(brush["samples"],0)
        if mj.__version__=="3.3.7":
            self.assertEqual(brush["samples"],5)
            self.assertEqual(brush["reversed"],1)
            self.assertLess(brush["minimum"],-.99)
            self.assertEqual(brush["worst"]["geom"],"rail-1")
            self.assertEqual(mon.events,{"wrong_normal":14.502})
        elif mj.__version__=="4.1.0":
            self.assertEqual(brush["reversed"],0)
            self.assertGreater(brush["minimum"],.99)
