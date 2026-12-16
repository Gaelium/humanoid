"""Replay identity and timing gate. No scene generation or controller execution."""
import unittest

from cx import plan_bench, reach_follow


def sample():
    fields = dict.fromkeys(plan_bench.SAME)
    fields.update(search=dict(tried=8,stages={"reach":5}),source="fixed",seed=5,
                  task="cup",block=0,index=3,cell="item",mode="plan",wall=2.,cpu=1.,
                  checks=30,cache={"hits":9},planned=False,calls=8)
    b,v = dict(fields,configuration="B",checks=39,cache={}),dict(fields,configuration="V")
    return {"B":{5:b},"V":{5:v}},dict(fields,configuration="N",
        audit=dict(packets=0,skip_changed=0,unsafe_skip=0,changed=0,max_error=0.),
        screening=dict(requested=8,screened=4,skipped=2,predictions=16))


class Continuation(unittest.TestCase):
    def test_replay_checks_decisions_and_cache_counts(self):
        controls,n = sample()
        self.assertEqual(reach_follow.check(5,controls,n)["tried"],8)
        for key,value in (("program","changed"),("checks",31),("witnesses","changed"),
                          ("audit",dict(n["audit"],unsafe_skip=1)),("screening",{})):
            with self.assertRaises(ValueError):
                reach_follow.check(5,controls,dict(n,**{key:value}))

    def test_wall_and_cpu_gates_and_preservation_of_slow_rows(self):
        controls,n = sample()
        entries = [dict(reach_follow.check(5,controls,n),seed=i) for i in range(5)]
        for entry in entries:
            entry["N"].update(cpu=.91,wall=1.95)
        spec = {"order":list(range(5))}
        entries[0]["N"]["wall"] = 2.1
        r = reach_follow.report(spec,entries,6)
        self.assertTrue(r["advance"])
        self.assertEqual(r["comparison"]["V"]["wall"]["slower"],[0])
        entries[1]["N"]["wall"] = 125.
        r = reach_follow.report(spec,entries,6)
        self.assertFalse(r["advance"])
        self.assertEqual(r["over_120_s"],[1])
        with self.assertRaises(ValueError):
            reach_follow.report(spec,entries[::-1],6)
