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
                tip_N=max((z["peak_N"] for z in touches), default=None), at_release=dict(t=WINDOWS["release"], off_mm=off, tilt_deg=0.))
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

    def test_a_lowering_is_no_retreat(self):
        """The hand let go and has not gone away: strict fails, the rest stands."""
        for away, strict in ((60., True), (94., True), (59.9, False), (0., False), (None, False)):
            r = run()
            r["metrics"]["observed"]["retreat_mm"] = away
            self.assertEqual(self.three(verdict.judge(r)), (True, strict, True), away)

    def test_a_run_that_ends_early_has_not_delivered(self):
        for end, good in ((16., True), (15.995, True), (15.99, False), (12., False), (0., False)):
            r = run(end_s=end)
            self.assertEqual(self.three(r), (good,) * 3, end)
            self.assertEqual((r["cause"], r["metrics"]["cut_short"]), ("none" if good else "controller", not good))
        for stopped in ("overload: too much for me", "solver: not my fault"):
            self.assertEqual(run(end_s=9., stopped=stopped)["cause"], "controller")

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

    def test_hard_hits(self):
        """They cost the headline and nothing else, at the moment of the first one."""
        hit = lambda t, n, thing="case": dict(kind="room", part="apalm", thing=thing, start=t, peak_N=n)
        self.assertEqual(self.three(run(hits=[])), (True, True, True))
        self.assertEqual(self.three(run(hits=[hit(4., verdict.HIT_N)])), (True, True, True))
        for t, cause in ((4., "reaching"), (5.5, "gripping"), (9., "carrying"), (13., "releasing")):
            r = run(hits=[hit(t, verdict.HIT_N + .01), hit(14., 500.)])
            self.assertEqual((self.three(r), r["cause"]), ((True, True, False), cause))
            self.assertEqual((verdict.headline(r), verdict.headline(r, hits=False)), (False, True))
            old = verdict.by_the_old_rule(r)
            self.assertEqual((self.three(old), old["cause"], "stage" in old["metrics"], verdict.knows_hits(old)), ((True, True, True), "none", False, False))
            self.assertEqual((self.three(r), len(r["metrics"]["hits"])), ((True, True, False), 2))       # and the record itself is left alone
        self.assertEqual(run(hits=[hit(4., 90., "upper_unit")], unseen=["upper_unit"], pose=dict(meets=True))["cause"], "seeing")
        both = run([("collision", 9.)], hits=[hit(4., 90.)])
        self.assertEqual((self.three(both), both["cause"], verdict.headline(both, hits=False)), ((False, False, False), "reaching", False))
        self.assertEqual(verdict.by_the_old_rule(both)["cause"], "carrying")
        felt = dict(felt=6., accident=None)                                                     # an honest touch and a blow
        self.assertEqual((self.three(run([("collision", 4.8)], **felt)), self.three(run([("collision", 4.8)], hits=[hit(2., 11.)], **felt))), ((False, False, True), (False, False, False)))

    def test_hits_never_change_the_other_two_columns(self):
        blow = [dict(kind="room", part="apalm", thing="case", start=4., peak_N=600.)]
        for events in ((), *(((e, 6.),) for e in "park collision place release tip deep_contact schedule solver error traction".split())):
            for more in ({}, dict(felt=6., accident=None), dict(tap=50.), dict(free=False), dict(screen_mm=-1.), dict(end_s=9.), dict(task="plate", peak_N=10.5), dict(drop=dict(t=9., held=True, phase="x", fall_mm=20.))):
                without, none, hit = (run(events, **more, **z) for z in ({}, dict(hits=[]), dict(hits=blow)))
                self.assertEqual(self.three(without), self.three(none))
                self.assertEqual(self.three(hit), (*self.three(none)[:2], False), (events, more))
                self.assertEqual((without["cause"], verdict.headline(hit, hits=False)), (none["cause"], none["delivered_with_touch"]))

    def test_who_knows_the_hits(self):
        self.assertEqual([verdict.knows_hits(r) for r in (run(), run(hits=None), run(hits=[]), run(refusal="no_path"))], [False, False, True, True])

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
                ("controller", run([("error", 0.)], broke="planner")),                              # raised
                ("controller", run([("error", 3.)], broke="controller", end_s=3.)),
                ("controller", run([("park", 3.), ("acquire", 3.), ("place", 3.)], end_s=3.)),      # these gates only say that it did not go on
                ("controller", run([("collision", 4.8), ("error", 4.9)], felt=6., accident=None, broke="controller", end_s=4.9)),   # after an honest touch
                ("reaching", run([("collision", 2.), ("error", 3.)], broke="controller", end_s=3.)),    # something had gone wrong before
                ("reaching", run([("error", 4.9)], felt=50., broke="controller", end_s=4.9)),
                ("gripping", run([("acquire", 6.7), ("place", 8.)], end_s=8.)),                     # gave up after it had missed the article
                ("simulation", run([("solver", 3.)], end_s=3.)),                                    # the simulator ended it
                ("simulation", run([("error", 3.)], broke="run", end_s=3.)),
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
