"""Checks of Phase 2 rescore boundaries and paired diagnostics."""
from dataclasses import asdict
import unittest

from cx.evaluate import agreement, audit_job, clocks, g7_measurements, sensitivity
from cx.panel import Job


def observation():
    return dict(task="bowl", cell="room", seed=1, index=0, block="one", mode="E",
                run="cxexample", batch="cxcontrol01-A", configuration="A",
                source="codex-checkpoint-01", variant=None, valid=True, robot_overlap_mm=0.,
                credited=1, stage="complete", executed=1, passed=1, peak_N=10., plan_s=.5,
                events=[], room="1"*64, screen_mm=0., duration=1., assets_sha256="2"*64,
                preflight_assets="2"*64, path_sha256="3"*64, reset_sha256="4"*64,
                metrics=dict(initial_sha256="4"*64, final_sha256="5"*64, interference=None))


class Inference(unittest.TestCase):
    def test_registered_boundary_and_touches(self):
        a = observation()
        b = observation()
        b["metrics"]["interference"] = ["wrist", "wall"]
        out = sensitivity([a,b])
        self.assertEqual((out["credit"], out["no_touch_credit"]), (2,1))
        self.assertEqual(out["credited_contact_pairs"], {"wrist/wall":1})
        self.assertEqual((out["collision_events"],out["over_ten"]), (0,0))
        job = Job(dict(task="bowl", cell="room", seed=1, index=0, block="one"),"A",("E",))
        rec = dict(request=asdict(job), job=job.key, rows=[a], cpu_s=1., wall_s=1.,
                   human_interventions=0, peak_kib=32)
        self.assertEqual(audit_job(job, rec, "cxcontrol01", "id"), [a])
        for change in (dict(variant="flatmixed"),dict(mode="M"),dict(reset_sha256="0"*64),
                       dict(peak_N=10.000001), dict(events=["contact"]),dict(screen_mm=-1e-12)):
            with self.assertRaises(ValueError):
                audit_job(job, dict(rec, rows=[dict(a,**change)]), "cxcontrol01", "id")

    def test_disagreement_even_with_credit(self):
        left = {1:observation()}
        right = {1:observation()}
        right[1]["metrics"]["final_sha256"] = "6"*64
        right[1]["peak_N"] = .5
        data = agreement(left, right, g7_measurements)
        self.assertEqual(data["counts"]["credit"]["matched"], 1)
        self.assertEqual(data["counts"]["end"]["matched"], 0)
        self.assertEqual(set(data["changed"]["cxexample"]), {"end", "peak_N"})
        with self.assertRaises(ValueError):
            agreement(left, {1:dict(observation(),room="9"*64)}, g7_measurements)

    def test_missing_fields_not_equal(self):
        r = observation()
        del r["metrics"]
        self.assertNotIn("end", agreement({1:r}, {1:observation()}, g7_measurements)["counts"])
        self.assertNotIn("first_pair", agreement({1:r}, {1:observation()}, g7_measurements)["counts"])

    def test_retry_clock_is_not_watch(self):
        rec = dict(plan_s=[3.,1.,2.5], sim_s=138., policy="watch", strict=True,
                   decisions={"right":True})
        w = clocks(rec)
        t = clocks(dict(rec, policy="retry"))
        self.assertEqual((w["optimistic_s"],t["optimistic_s"]),(139.5,142.5))
        self.assertEqual((w["over_two"],t["over_two"]),(1,1))
        self.assertEqual((w["over_hold"],t["over_hold"]),(1,2))
        self.assertFalse(w["strict_with_replan_time"])
        self.assertTrue(clocks(dict(rec,plan_s=[1.,2.]))["right_with_replan_time"])
        self.assertEqual(clocks(dict(rec, plan_s=[]))["extra_s"],0.)
        with self.assertRaises(ValueError):
            clocks(dict(rec, plan_s=[float("nan")]))
