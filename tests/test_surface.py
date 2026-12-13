import csv
import io
import unittest
import numpy as np
from robot import home_room,home_transfer,short_end,pad_shape
from robot.ledger import ROOT
from robot.run import expand
from scripts import surface_readings as sheet
from scripts.short_trials import short
from scripts.route_trials import scenes
from hardware.cad import surface_check


class Surface(unittest.TestCase):
    def test_digest(self):
        self.assertEqual(surface_check.source(),(ROOT/"robot/surface_data.py").read_text())

    def test_no_unmatched_route(self):
        for nominal in (True,False):
            ref=[c for c in expand(scenes(nominal)) if c["routes"]]
            for a,b in zip(ref,expand(short(nominal)),strict=True):
                self.assertEqual(b,dict(a,short_end="ab"))

    def test_pose_and_collision_alias(self):
        from robot.surface_data import SLIDES
        case=expand(short())[0]
        for arms in ("a","ab","b"):
            z,p,_=home_transfer.commands(dict(case,short_end=arms))
            b,m,v,_,_=home_room.build(z,p)
            aliases=pad_shape.aliases(m)
            for tag in "ab":
                for j,s in enumerate("lr"):
                    name=tag+s
                    pad=m.geom(name+"pad")
                    strip=m.geom(name+"strip")
                    nose=m.geom(name+"nose")
                    radius=.002 if tag in arms else .008
                    self.assertEqual(aliases[nose.id],pad.id)
                    self.assertEqual(aliases[strip.id],pad.id)
                    self.assertAlmostEqual(nose.size[0],radius)
                    self.assertAlmostEqual(nose.pos[0]+radius,.184)
                    self.assertAlmostEqual(abs(nose.pos[1]),radius)
                    self.assertAlmostEqual(strip.pos[0]-strip.size[0],.170)
                    self.assertAlmostEqual(strip.pos[0]+strip.size[0],.184-radius)
                    self.assertAlmostEqual(abs(strip.pos[1]),strip.size[1])
                    self.assertAlmostEqual(strip.size[2],.032)
                    if tag in arms:
                        body=m.body(name+"finger")
                        self.assertAlmostEqual(body.mass[0]*1000,SLIDES[j]["g"])
                        np.testing.assert_allclose(body.ipos*1000,SLIDES[j]["mm"])
            self.assertEqual(v.ncon,3)
        with self.assertRaises(ValueError):
            short_end.selected(dict(case,build_mass="margin"))


class Log(unittest.TestCase):
    def test_empty_order(self):
        self.assertEqual(len(list(sheet.order())),100)
        self.assertEqual(sum(sheet.evaluate(sheet.blank())[0].values()),0)
        with self.assertRaises(ValueError):
            sheet.evaluate(sheet.blank().replace("spoon","fork",1))

    def test_in_memory_pairs(self):
        data=list(csv.DictReader(io.StringIO(sheet.blank())))
        def read():
            f=io.StringIO()
            w=csv.DictWriter(f,fieldnames=list(data[0]))
            w.writeheader()
            w.writerows(data)
            return sheet.evaluate(f.getvalue())
        for r in data:
            r.update(ticket="sample",surface="flat",item_g="8",item_thickness_mm="5",
                     attempt="done",hold_s="3",lift_mm="45",drift_mm="2",second_lift_mm="1",
                     second_shift_mm="2",release_free="1",parallel_error_mm=".2",entry_gap_mm="36",
                     contact_loss="0",damage="0")
            if r["item"]=="separate" and r["radius_mm"]=="8":
                r["second_lift_mm"]="8"
        totals,changes,stop=read()
        self.assertFalse(stop)
        self.assertEqual(changes["separate","miss","pass"],10)
        data[1]["ticket"]="other"
        with self.assertRaises(ValueError):
            read()
        data[1]["ticket"]="sample"
        data[1]["drift_mm"]="nan"
        with self.assertRaises(ValueError):
            read()
        data[1]["drift_mm"]="1"
        data[0]["damage"]="1"
        with self.assertRaises(ValueError):
            read()
        for r in data[1:]:
            r["attempt"]=""
        self.assertTrue(read()[2])
