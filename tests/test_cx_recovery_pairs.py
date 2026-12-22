"""Targeted trial selection, intervention gates and matching without local session data."""
from copy import deepcopy
from unittest import TestCase

from cx import panel, recovery_pairs as p
from cx.archive import recovery_score


def matrix():
    names = ("right","silent","placed","delivered","strict","placed_clear","strict_clear",
             "confirmed_absence","missed","collision","tip","interference","deadline")
    def row(idx,kind,sides):
        prior = {k:False for k in names}
        new = prior.copy()
        if sides and idx==2 and kind=="push_wait":
            new.update(strict=True,strict_clear=True,right=True,placed=True,placed_clear=True,delivered=True)
        return dict(index=idx,kind=kind,sides=sides,prior=prior,new=new)
    return [row(idx,"none",False) for idx in p.ROOTS[:2]]+[
        row(idx,kind,True) for kind in p.SCENARIOS for idx in p.ROOTS]


def event():
    a = dict(task="cup",cell="room",index=2,seed=123,kind="removed",mode="A",set="eval",
             assets_sha256="a",room="r",code="code",source="stale",policy="watch",condition={"step":3},
             final_sha256="b",declared="absent",claimed=False,placed=False,strict=False,sim_s=12.,
             looks=1,log=[dict(what="look",seen=True,image_sha256="i"),dict(what="plan",path_sha256="x")],
             delivered=False,strict_events=["declared"],monitor_events={},attempts=[],
             session_events={"declared":12.},task_failures={},first_collision=[],retries=0,alarms=[],
             physical=dict(initial_sha256="q",delay_ms=25.),removed=True,fired=[3],plan_s=[.3])
    return dict(**a,decisions=recovery_score(a))


class Recovery(TestCase):
    def test_ordered_cases_keep_two_controls_separate(self):
        jobs = [panel.Job(dict(index=i,seed=100+i),tag,("A",),kind)
                for i in (*p.ROOTS,5) for tag in ("retry","watch") for kind in p.SCENARIOS]
        selected = list(p.selection(jobs).values())
        self.assertEqual(len(selected),22)
        self.assertEqual([j.case["index"] for _,j in selected[:4]],[2,201,2,201])
        self.assertEqual([j for sides,j in selected if not sides],[j for sides,j in selected[2:4]])
        self.assertEqual(len({j.key for sides,j in selected if sides}),20)
        self.assertEqual({j.variant for _,j in selected},{"watch"})

    def test_never_count_a_removed_request_without_an_observed_removal(self):
        observed = event()
        actual = p.snapshot(observed)
        self.assertTrue(actual["confirmed_absence"])
        self.assertEqual(actual["command_delay_ms"],25.)
        for edit in (dict(removed=False,fired=[None]),dict(declared="obstructed")):
            result = p.snapshot(dict(observed,**edit))
            self.assertTrue(result["right"])
            self.assertFalse(result["confirmed_absence"])
        self.assertTrue(p.snapshot(dict(observed,removed=False,fired=[None]))["missed"])

    def test_match_initial_assets_even_when_goals_differ(self):
        observed = event()
        p.matches(observed,observed,True)
        for change in (dict(room="?"),dict(assets_sha256="?"),dict(condition={}),
                       dict(physical=dict(observed["physical"],delay_ms=10.)),
                       dict(log=[dict(observed["log"][0],image_sha256="?"),observed["log"][1]])):
            with self.assertRaises(ValueError):
                p.matches(observed,dict(observed,**change),False)
        new = dict(observed,final_sha256="changed")
        p.matches(observed,new,False)
        with self.assertRaises(ValueError):
            p.matches(observed,new,True)

    def test_veto_includes_disturbance_exposure_and_regressions(self):
        case = matrix()
        report = p.compare(case)
        self.assertEqual(report["pairs"],20)
        self.assertEqual({k:v["strict"]["n"] for k,v in report["groups"].items()},
                         dict(all=20,disturbed=16,kept=12,removed=4,none=4))
        self.assertTrue(report["advance"])
        for side,flag in (("prior","placed"),("prior","strict"),("prior","right"),
                          ("new","collision"),("new","tip"),("new","missed"),("new","silent")):
            r = deepcopy(case)
            r[-1][side][flag] = True
            self.assertFalse(p.compare(r)["advance"])
        for r in case:
            r["new"]["strict"] = False
        case[2]["new"]["strict"] = True
        self.assertFalse(p.compare(case)["advance"])
        with self.assertRaises(ValueError):
            p.compare(case[:4])
