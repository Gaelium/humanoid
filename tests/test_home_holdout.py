from collections import Counter
import json
import unittest

from robot import home_domain,home_holdout as h,home_room,home_motion,home_transfer
from robot.ledger import ROOT
from robot.run import expand
from scripts.transfer_set import inputs,order,NAMES


class Unseen(unittest.TestCase):
    def test_independent_requests_matched_modes_and_frozen_policy(self):
        cases=[]
        baseline=order()
        skip={"cohort","mode","seed","cell"}
        policy=lambda x:{k:v for k,v in x.items() if k not in skip}
        for i,name in enumerate(NAMES):
            config=json.loads((ROOT/"scenes"/(name+".json")).read_text())
            self.assertEqual(config,inputs(i))
            rows=expand(config)
            self.assertEqual(len(rows),600)
            for a,b in zip(rows[:300],rows[300:],strict=True):
                self.assertEqual((a["mode"],b["mode"]),("M","E"))
                self.assertEqual(dict(a,mode="E"),b)
                self.assertEqual(policy(a),policy(baseline[a["task"]]))
                cases.append(a)
        seeds={c["seed"] for c in cases}
        self.assertEqual(len(seeds),1500)
        self.assertTrue(seeds.isdisjoint({seed+700000 for seed in seeds}))
        counts=Counter((c["task"],c["cell"]) for c in cases)
        self.assertEqual(set(counts.values()),{25})
        self.assertEqual(len(counts),60)

    def test_development_draws_isolate_object_and_room_changes(self):
        for task in h.layout.FULL:
            for seed in range(125601,125621):
                a,b,c,d=[h.unseen(task,seed,cell) for cell in home_domain.CELLS]
                for x in (a,b,c,d):
                    self.assertGreater(min(h.structural_margins(x)),0.)
                for key in ("mu","dims","yaw","material","shape","facets","brush_k","base_fraction"):
                    self.assertEqual(a.get(key),c.get(key))
                    self.assertEqual(b.get(key),d.get(key))
                for key in ("front","wall","aisle","layout","tire","x","y","z","neighbors",
                            "floor_mu","overhang","under","other_return"):
                    self.assertEqual(a.get(key),b.get(key))
                    self.assertEqual(c.get(key),d.get(key))
                self.assertEqual(a["layout"],"open")
                self.assertEqual(d["layout"],"alcove")
                self.assertLess(b["mu"],a["mu"])

    def test_alcove_is_collision_geometry_inside_the_correct_world(self):
        c=dict(order()["mug"],cell="both",seed=895301,cohort="unseen1")
        d=home_domain.conditions(c)
        cmd,p,record=home_transfer.commands(c)
        self.assertTrue(record["executed"])
        _,m,v,xml,_=home_room.build(cmd,p)
        self.assertEqual(len([i for i in range(m.ngeom) if m.geom(i).name.startswith("wall")]),d["facets"])
        self.assertTrue(m.geom("opposite_return").contype[0])
        i=m.geom("upper_unit").id
        self.assertAlmostEqual(v.geom_xpos[i,2]-m.geom_size[i,2],d["z"]+d["under"])
        self.assertAlmostEqual(v.geom_xpos[i,0]+m.geom_size[i,0],d["drive"]+d["wall"])
        self.assertAlmostEqual(m.geom("foot").size[0],.5*d["dims"][0]*d["base_fraction"])
        self.assertTrue(h.audit(d,cmd,p)["valid"])
        self.assertGreater(m.geom("surface").priority[0],m.geom("foot").priority[0])
        self.assertGreater(m.geom("foot").priority[0],m.geom("alpad").priority[0])

    def test_bad_initial_height_is_not_repaired(self):
        c=dict(order()["shelf"],cell="room",seed=874599,cohort="unseen1")
        d=home_domain.conditions(c)
        d["headroom"]=d["dims"][2]-.006
        z=dict(home_domain.program(c,d),neutral=True,short_end="ab",low_return=True,design="outboard155")
        p=home_motion.make(z)
        check=h.audit(d,z,p)
        self.assertFalse(check["valid"])
        self.assertLess(check["initial_clearance_mm"],-5.9)
        self.assertGreater(check["article_overlap_mm"],5.8)
        with self.assertRaises(ValueError):
            home_domain.conditions(dict(c,cohort="unregistered"))
