"""Verdicts from hand-made records and from the owner's 443 rows. No physics."""
from collections import Counter
import copy
import csv
from pathlib import Path
import unittest

from rig import record
from score import verdict

ROOT = Path(__file__).resolve().parents[1]
WINDOWS = dict(grip=5., take=6.7, share=None, release=12., stop=16.)


PHASES = [["Stand by", 0.], ["Grip", 5.], ["Release", 12.], ["Settle", 14.]]


def run(events=(), task="mug", drop=None, felt=None, tap=None, accident=True, off=0., refusal=None, phases=PHASES, **metrics):
    """``felt``: peak force of a deliberate touch at 4.8 s. ``tap``: of another one, shorter than 20 ms, at 13 s.
    ``accident``: whether the collision was one, or its time."""
    hit = dict(events).get("collision") if accident is True else accident or None
    touches = [dict(start=t, peak_N=n) for t, n in ((4.8, felt), (13., tap)) if n is not None]
    seen = dict(windows=WINDOWS, drop=drop, accident_s=hit, feel_N=felt, feel_s=None if felt is None else 4.8, touches=touches, phases=phases,
                tip_N=max((z["peak_N"] for z in touches), default=None), at_release=dict(off_mm=off, tilt_deg=0.))
    m = dict(dict(screen_mm=8., free=True, first_loss=None, observed=seen), **metrics)
    r = dict(format="run/1", source="sim", request=dict(set="x", index=0, task=task, cell="same", familiar=True, start="held", offset="scene"),
             controller="known", options={}, body="outboard155", hand="broad", stepper="c", executed=refusal is None, refusal=refusal,
             condition=dict(name="none", pos_mm=0, low_mm=0, zero_mrad=0, play_mrad=0, mu_scale=1), events=[e for e, _ in events],
             event_s=dict(events), metrics=m, hashes={}, plan_s=0., sim_s=0., duration_s=16.)
    return record.check(verdict.judge(r))


class Verdicts(unittest.TestCase):
    def three(self, r):
        return r["delivered"], r["strict"], r["delivered_with_touch"]

    def test_clean_run(self):
        self.assertEqual(self.three(run()), (True, True, True))

    def test_strict_only_gates(self):
        for e in "park disturb acquire pair slip lift shared housing traction reach stop speed duty jaw_speed wrist_clamp deep_contact".split():
            self.assertEqual(self.three(run([(e, 6.)])), (True, False, True), e)
        self.assertEqual(self.three(run([("release", 16.)])), (True, False, True))              # hands free, retreat too short
        self.assertEqual(self.three(run([("release", 16.)], free=False)), (False, False, False))
        self.assertEqual(self.three(run(screen_mm=-1.)), (True, False, True))
        self.assertEqual(self.three(run(task="plate", peak_N=10.5)), (True, False, True))
        self.assertEqual(self.three(run(task="plate", peak_N=9.5)), (True, True, True))
        self.assertEqual(self.three(run(task="plate")), (True, False, True))                    # no load reading, no credit

    def test_a_renamed_release_is_not_strict(self):
        for phases in ([["Release", 0.], ["Stand by", .005], *PHASES[1:]], [["Grip", 5.], ["Release", 11.98]], [["Grip", 5.], ["Release", 12.02]], PHASES[:2]):
            self.assertEqual(self.three(run(phases=phases)), (True, False, True), phases)
        for t in (11.999, 12.005):
            self.assertEqual(self.three(run(phases=[["Grip", 5.], ["Release", t]])), (True, True, True))

    def test_failures(self):
        for e in ("place", "stable", "reorient", "open", "work", "tip", "schedule", "solver", "error"):
            self.assertEqual(self.three(run([(e, 6.)])), (False, False, False), e)
        r = run(drop=dict(t=9., held=True, phase="Transfer", fall_mm=14.))
        self.assertEqual(self.three(r) + (r["metrics"]["gates"],), (False, False, False, True))

    def test_touch(self):
        hit = [("collision", 4.8)]
        self.assertEqual(self.three(run(hit, felt=6., accident=None)), (False, False, True))
        self.assertEqual(self.three(run(hit, felt=verdict.TOUCH_N, accident=None)), (False, False, True))
        self.assertEqual(self.three(run(hit, felt=verdict.TOUCH_N + .1, accident=None)), (False, False, False))
        self.assertEqual(self.three(run(hit, felt=6., accident=7.)), (False, False, False))     # something else was hit too
        self.assertEqual(self.three(run(hit)), (False, False, False))                           # a finger that brushed the table
        self.assertEqual(self.three(run([*hit, ("place", 16.)], felt=6., accident=None)), (False, False, False))
        self.assertEqual(self.three(run(felt=50.)), (True, True, False))                        # under 20 ms: no collision, but too hard
        self.assertEqual((run(felt=50.)["cause"], run(tap=50.)["cause"]), ("reaching", "releasing"))
        self.assertEqual(self.three(run(tap=50.)), (True, True, False))                         # whatever the finger was doing
        self.assertEqual(self.three(run(tap=9.9)), (True, True, True))
        self.assertEqual(self.three(run(hit, felt=6., tap=50., accident=None)), (False, False, False))
        felt = run(hit, felt=6., accident=None)
        self.assertEqual((felt["cause"], "stage" in felt["metrics"]), ("none", False))          # the cause belongs to the headline
        self.assertEqual(run([*hit, ("place", 16.)], felt=6., accident=None, first_loss=[9., "Transfer", "a"])["cause"], "carrying")

    def test_causes(self):
        lost = [6.75, "Lift", "a"], [9., "Transfer", "a"]
        fall = dict(t=9., held=True, phase="Transfer", fall_mm=100.)
        for want, r in (
                ("none", run()),
                ("refusing", run(refusal="no_path")),
                ("seeing", run(refusal="not_seen")),
                ("seeing", run([("place", 16.)], pose=dict(meets=False))),
                ("carrying", run([("place", 16.)], pose=dict(meets=True), first_loss=lost[1])),
                ("seeing", run([("collision", 4.)], pose=dict(meets=True), unseen=["upper_unit"], interference=["apalm", "upper_unit"])),
                ("reaching", run([("collision", 4.)], pose=dict(meets=True), unseen=["upper_unit"], interference=["apalm", "case"])),
                ("simulation", run([("solver", 3.)])),
                ("simulation", run([("error", 3.)], pose=dict(meets=False))),
                ("reaching", run([("collision", 4.)])),
                ("reaching", run([("disturb", 5.), ("place", 16.)])),
                ("gripping", run([("collision", 5.5)])),
                ("gripping", run([("acquire", 6.7), ("place", 16.)], first_loss=lost[0])),
                ("gripping", run([("place", 16.)], first_loss=lost[0])),
                ("carrying", run([("collision", 8.)])),
                ("carrying", run([("place", 16.)], first_loss=lost[1])),
                ("carrying", run(drop=fall)),
                ("carrying", run([("place", 16.)], off=40.)),
                ("carrying", run([("open", 16.)], task="drawer")),
                ("releasing", run([("place", 16.)], off=3.)),
                ("releasing", run([("collision", 13.)])),
                ("releasing", run(drop=dict(fall, t=12.2)))):
            self.assertEqual(r["cause"], want, r["events"])
        self.assertEqual(run([("place", 16.)], pose=dict(meets=False), off=3.)["metrics"]["stage"], "releasing")


class OwnersRows(unittest.TestCase):
    def test_counts(self):
        """The CSV has no drop, load or clearance column. Those are taken as good, so delivered here is an upper bound."""
        n, strict, delivered, same = Counter(), Counter(), Counter(), 0
        with open(ROOT / "score" / "error_test_runs.csv") as f:
            rows = list(csv.DictReader(f))
        for x in rows:
            r = dict(executed=True, refusal=None, events=x["events"].replace("|", " ").replace(";", " ").split(), request=dict(task=x["task"]), metrics=dict(screen_mm=0., peak_N=0.))
            n[x["condition"]] += 1
            self.assertEqual(verdict.gates(r), x["strict_pass"] == "1")
            self.assertEqual(not verdict.wrong_end(r), x["end_state_right"] == "1")
            strict[x["condition"]] += verdict.strict(r)
            delivered[x["condition"]] += verdict.delivered(r)
        self.assertEqual(len(rows), 443)
        table = {k: (n[k], strict[k], delivered[k]) for k in ("base", "tuned", "mid", "firstbuild")}
        self.assertEqual(table, dict(base=(30, 30, 30), tuned=(30, 27, 28), mid=(30, 22, 23), firstbuild=(30, 15, 18)))


if __name__ == "__main__":
    unittest.main()
