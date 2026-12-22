"""The original two public mugs, deterministic ranking and observer boundaries. No steps."""
from copy import deepcopy
import json
import math
import unittest

from cx import mug_return as mug, bar_transfer as bar
from cx.reference import ROOT, sha


class MugReturn(unittest.TestCase):
    def test_replay_two_frozen_public_controls(self):
        for cell,credit,drift in (("both",0,11.611),("item",1,2.180)):
            self.assertEqual(mug.resolve("mug"+cell),cell)
            row = mug.original(cell)
            self.assertEqual(row["credited"],credit)
            self.assertAlmostEqual(row["metrics"]["drift_mm"],drift,places=3)
            old = row["estimate"]
            new = dict(old,yaw=old["yaw"]+math.pi)
            self.assertIsNone(mug.assert_estimate(old,new))
            for bad in (old,dict(new,yaw=math.nan),dict(new,yaw=4.),dict(new,mu=.501),
                        dict(new,tire=.679),dict(new,clutter=9),dict(new,goal=True)):
                with self.assertRaises(RuntimeError):
                    mug.assert_estimate(old,bad)
        for name in ("mug","mugroom","item","mugitem0"):
            with self.assertRaises(RuntimeError):
                mug.resolve(name)

    def test_only_both_matching_tires(self):
        template = ('<mujoco><worldbody><body name="base"><geom name="depth_unit"/>'
                    '<body name="left"><geom name="lefttire" friction="0.61 .002 .0001" /></body>'
                    '<body name="right"><geom name="righttire" friction="0.61 .002 .0001" /></body>'
                    '</body></worldbody></mujoco>')
        changed = mug.observer(template,.61)
        self.assertNotEqual(changed["machine"],changed["planning"])
        self.assertEqual(changed["planning"],mug.combine.robot(template.replace("0.61","0.68")))
        same = mug.observer(template.replace("0.61","0.68"),.68)
        self.assertEqual(same["machine"],same["planning"])
        with self.assertRaises(RuntimeError):
            mug.observer(template.replace("0.61","0.62",1),.61)
        with self.assertRaises(RuntimeError):
            mug.observer(template.replace(".002",".003",1),.61)


class BarTransfer(unittest.TestCase):
    def test_exact_rankings_with_new_timing(self):
        raw = (ROOT/"cx/results/cxorder01.json").read_bytes()
        self.assertEqual(sha(raw),bar.ORDER_HASH)
        work = json.loads(raw)["work"]
        fresh = deepcopy(work)
        for r in fresh["rows"]:
            r["event_s"] *= 2.
        fresh["gpu_work_s"] += .01
        self.assertEqual(bar.ranking(fresh),bar.ranking(work))
        for key in ("order","labels","counts"):
            bad = deepcopy(fresh)
            bad["rows"][-1][key] = bad["rows"][-1][key][:-1]
            self.assertNotEqual(bar.ranking(bad),bar.ranking(work))
        bad = deepcopy(fresh)
        bad["rows"][0]["check"]["digest"] = "0"*64
        self.assertNotEqual(bar.ranking(bad),bar.ranking(work))
        for bad in (dict(work,rows=work["rows"][:8]),dict(work,agreement=False),
                    dict(work,additional_task_rows=1),dict(work,gpu_work_s=-.1)):
            with self.assertRaises(RuntimeError):
                bar.ranking(bad)

    def test_planner_comparison_cannot_discard_effort(self):
        a = dict(wall_s=4.,cpu_s=.5,force_N=9.,command="same")
        reference = dict(a,wall_s=2.,feasible=True)
        bar.exact(a,reference)
        for bad in (dict(a,command="new"),dict(a,cpu_s=0),dict(a,force_N=9.1),dict(a,extra=0)):
            with self.assertRaises(RuntimeError):
                bar.exact(bad,reference)

class ChangedMugDecision(unittest.TestCase):
    """A device vote is insufficient without every original geometric and native check."""

    def setUp(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        scope = patch.object(mug, "OUT", root)
        scope.start()
        self.addCleanup(scope.stop)
        self.files = {k:sha((ROOT/"cx"/k).read_bytes()) for k in mug.FILES}
        self.path = root/"both"
        self.path.mkdir()
        (self.path/"estimated.npz").write_bytes(b"synthetic estimate")
        self.ctl = dict(batch=mug.BATCH,case="both",refused=False,source=dict(trial=self.files),
                        data=sha(b"synthetic estimate"),estimate={"yaw":.8},image="im",cloud="cloud",
                        votes=60,reference=dict(force_N=9.,command="all"),frames=4,pairs=7)
        self.entry = dict(cell="both",estimate={"yaw":.8},image="im",cloud="cloud",command="all",
                          stem=dict(exact=True,repeat=True,angle=.8,rival=20,votes=60,z_span_m=.020),
                          boxes=56,heading="direct_stem",stable=True,ik_ok=True,
                          box_check=dict(passed=True),minimum_check=dict(passed=True),omitted=0,
                          clear_8mm=True,selected_valid=True,approved=True)
        self.freeze()

    def freeze(self):
        raw = json.dumps(self.ctl,sort_keys=True).encode()
        (self.path/"control.json").write_bytes(raw)
        self.entry["control"] = sha(raw)

    def check(self, entry):
        return mug.match_control(entry,dict(files=self.files))

    def test_entire_path_required(self):
        self.assertEqual(self.check(self.entry),(self.ctl,self.entry))
        for change in (dict(stable=False),dict(ik_ok=False),dict(box_check={"passed":False}),
                       dict(minimum_check={"passed":False}),dict(omitted=1),dict(clear_8mm=False),
                       dict(selected_valid=False)):
            veto = dict(self.entry,**change)
            with self.subTest(change=change):
                with self.assertRaises(RuntimeError):
                    self.check(veto)
                self.assertFalse(self.check(dict(veto,approved=False))[1]["approved"])

    def test_no_vote_substitution_or_extra_grip_force(self):
        for field,value in (("angle",.81),("exact",False),("repeat",False),("rival",21),
                            ("z_span_m",.019999),("votes",61)):
            with self.subTest(field=field),self.assertRaises(RuntimeError):
                self.check(dict(self.entry,stem=dict(self.entry["stem"],**{field:value})))
        for change in (dict(image="other"),dict(estimate={"yaw":.7}),dict(command="other"),
                       dict(boxes=55),dict(cloud="other"),dict(heading="fallback")):
            with self.subTest(change=change),self.assertRaises(RuntimeError):
                self.check(dict(self.entry,**change))
        for v in (0.,9.001,math.inf):
            self.ctl["reference"]["force_N"] = v
            self.freeze()
            with self.subTest(force=v),self.assertRaises(RuntimeError):
                self.check(self.entry)
