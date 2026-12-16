"""Isolated metric, geometry and numerical controls for the two forward alternatives."""
from math import isclose
import unittest
from xml.etree import ElementTree as ET

import numpy as np

from cx import channel, channel_build, channel_screen, case_screen


class Fit(unittest.TestCase):
    def test_packaging_and_stock_sensitivity(self):
        original = channel.fit("J")
        candidate = channel.fit("K")
        self.assertEqual(original["overlaps"],["motor_beam","pinion_outer"])
        self.assertAlmostEqual(original["clear_mm"]["pinion_outer"],-5.)
        self.assertAlmostEqual(original["clear_mm"]["motor_beam"],-6.4)
        self.assertEqual(candidate["overlaps"],[])
        self.assertAlmostEqual(candidate["clear_mm"]["motor_beam"],2.2)
        self.assertAlmostEqual(candidate["clear_mm"]["belt_side"],.8125)
        self.assertAlmostEqual(candidate["clear_mm"]["beam_yoke"],3.6)
        self.assertEqual(candidate["pinion_mm"],[125.,40.])
        estimate = channel.stock()
        self.assertGreater(estimate["remainder_mm_each"],0.)
        self.assertEqual(estimate["assumed_pretax_USD"]["increment"],"4.10")
        self.assertLess(estimate["rectangular"]["kg"],.37)
        for w,h,t in [(0.,30.,1.),(10.,20.,5.),(10.,20.,-1.)]:
            with self.assertRaises(ValueError):
                channel.section(w,h,t)

    def test_translation_applies_once_and_retains_the_belt_path(self):
        doc = ET.Element("model")
        for side in "ab":
            for key,box in channel.envelopes("C").items():
                elem = ET.SubElement(doc,"geom",name=side+key,type="box")
                box.puts(elem)
        channel.channel(doc)
        for side in "ab":
            for key,box in channel.envelopes("K").items():
                box.require(doc.find(f".//geom[@name='{side}{key}']"))
        with self.assertRaises(ValueError):
            channel.channel(doc)

    def test_box_inertia_orientation_and_transport(self):
        self.assertTrue(np.allclose(channel_build.center_inertia([1.,2.,3.],3.),
                                    np.diag([13.,10.,5.])*1.e-6,rtol=0.,atol=1.e-16))
        self.assertEqual(channel_build.offset_inertia([1.,2.,3.],2.).tolist(),
                         [[26.,-4.,-6.],[-4.,20.,-12.],[-6.,-12.,10.]])


class Screen(unittest.TestCase):
    def test_shared_boxes_and_axis_swap(self):
        delta,half,index = channel_screen.vectors()
        self.assertEqual(len(delta),6)
        self.assertEqual(index.shape,(3,3))
        self.assertEqual(index[0,1],index[1,1])
        self.assertEqual(index[1,2],index[2,2])
        self.assertEqual(len(set(index[:,0])),3)
        def samples(s,c,x,y,extent):
            data = np.array([[x,y,0.,c,s,.1,extent,.2]])
            return np.vstack([case_screen.cpu(data,vec[None],size)
                              for vec,size in zip(delta,half,strict=True)])
        # Past the end of a short wall, the axial plane dominates for the relocated cases.
        corner = samples(1.,0.,.16,0.,.1)[index[:,0]].ravel()
        np.testing.assert_allclose(corner,[.01,.02,.02],atol=1.e-14)
        # A long wall also reaches y=167 mm, so only the lateral clearance matters.
        gap = samples(1.,0.,.16,0.,.3)[index[:,0]].ravel()
        np.testing.assert_allclose(gap,[.01,.01,-.002],atol=1.e-14)
        self.assertTrue(isclose(delta[index[2,0],0],.167))

    def test_tie_is_a_failure_if_a_decision_changes(self):
        a = np.array([0.,.004])
        self.assertFalse(channel_screen.compare(a,a-1.e-14)["valid"])
        self.assertTrue(channel_screen.compare(a,a+1.e-14)["valid"])

    def test_distinct_limiting_parts_and_missing_wall(self):
        _,_,index = channel_screen.vectors()
        entries = [dict(seed=i,group="gain",task="cup",scan=dict(executed=True,samples=1,walls=w))
                   for i,w in enumerate((["side_return"],[]))]
        ref = {i:dict(n=2*len(r["scan"]["walls"]),walls=r["scan"]["walls"],task="cup",group="gain",
                      gaps_mm={"C":20.,"forward":12.}) for i,r in enumerate(entries)}
        data = np.full((6,2),.040)
        data[index[0,0],1] = .020
        data[index[1,0],0] = .012
        data[index[2,1],1] = -.006
        rows = channel_screen.score(entries,data,index,ref)
        self.assertEqual(rows[0]["gaps_mm"],dict(C=20.,J=12.,K=-6.))
        self.assertEqual(rows[0]["nearest"]["K"],[0,"bfore","side_return"])
        self.assertEqual(rows[1]["gaps_mm"],{})
        with self.assertRaises(ValueError):
            channel_screen.score(entries,data[:,:1],index,ref)
        ref[0]["gaps_mm"]["C"] = 18.
        with self.assertRaises(ValueError):
            channel_screen.score(entries,data,index,ref)
