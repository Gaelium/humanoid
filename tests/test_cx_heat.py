"""Synthetic read-only evidence tests. No reliance on the host processor layout."""
import unittest
from cx.heat_probe import active_cpus, components, decode
from cx.heat_report import Window, classify, report


class ThreadAccounting(unittest.TestCase):
    def test_task_field_positions_and_redaction(self):
        tail = ["S"]+["0"]*38
        tail[11],tail[12],tail[19],tail[36] = "400", "2", "12580", "22"
        row = ("42 (du) "+" ".join(tail)).encode()
        self.assertEqual(decode(row), ("du",402,12580,22))
        self.assertEqual(decode(row.replace(b"du", b"odd) thread (val")), ("other",402,12580,22))

    def test_active_counter_omits_idle_io_guest_and_steal(self):
        data = b"cpu 0\ncpu0 1 2 3 500 200 4 5 100 100 1\ncpu2 9 0 0 0 0 0 0 0\nintr 1111\n"
        self.assertEqual(active_cpus(data), {0:15,2:9})
        self.assertEqual(components(data), {0:(1,2,3,9),2:(9,0,0,0)})

    def test_attribution_conservative(self):
        row = dict(t=100.1, tasks=[("du",20,20,8,9,0)], active={"8":10,"22":1})
        self.assertEqual(classify(100.,row,100), ("du",8,(20,20)))
        self.assertEqual(classify(99.,row,100), ("gap",None,None))
        moved = dict(row,tasks=[("du",20,20,8,9,1)])
        self.assertEqual(classify(100.,moved,100), ("unassigned",8,None))
        tied = dict(row,active={"8":10,"22":10})
        self.assertEqual(classify(100.,tied,100), ("mixed",None,None))
        self.assertEqual(classify(100.,dict(row,tasks=[]),100), ("unassigned",8,None))

    def test_burst_alignment_and_counters(self):
        state = Window([(99.99,"run"), (100.18,"rest")])
        self.assertEqual(state.at(100.2),"rest")
        self.assertEqual(state.at(100.5),"outside")
        initial = dict(cores={"8":16},utc=100.,ticks=100,throttle={"16":2})
        row = dict(t=100.1, tasks=[("du",55,56,8,9,0)], active={"8":10}, p=85)
        later = dict(row,t=100.2,p=94,throttle={"16":3},sensors={"16":63})
        end = dict(row,t=101.0,p=86)
        output = report([initial,row,later,end],state)
        self.assertEqual(output["throttle_changes"],{"16":1})
        self.assertEqual(output["bursts"],2)
        self.assertEqual(output["core_peak"],{"16":63})
        self.assertEqual(output["critical"][0]["group"],"du")
        self.assertEqual(output["critical"][0]["state"],"rest")
        self.assertEqual(output["critical"][0]["core"],16)
        self.assertEqual(output["episodes"][-1]["group"],"gap")
        self.assertFalse(output["complete"])
