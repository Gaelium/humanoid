"""Only selected scheduler totals and roles can leave the host."""
from unittest import TestCase
import json

from cx import heat_period, heat_focus_report as report


class Period(TestCase):
    def test_exclude_kernel_and_reused_process(self):
        state = ["S"]+["0"]*38
        for k,v in ((1,"3"),(11,"30"),(12,"2"),(16,"19"),(19,"500"),(36,"10")):
            state[k] = v
        raw = ("33 (private name) "+" ".join(state)).encode()
        row = heat_period.parse(raw)
        self.assertEqual(row,("other",500,32,10,19))
        self.assertEqual(heat_period.delta({90:row},{90:("other",501,80,8,19)}),[])
        self.assertEqual(heat_period.delta({90:row},{90:("other",500,80,8,19)}),
                         [["other",90,48,8,True,19]])
        self.assertIsNone(heat_period.parse(raw.replace(b"S 3 ",b"S 2 ")))
        self.assertEqual(heat_period.parse(raw.replace(b"private name",b"Isolated Web Co"))[0],
                         "browser content")

    def test_prediction_uses_all_other_bins_including_higher_alternatives(self):
        head = dict(pid=1234567,watched=1,ticks=100,cores={"10":20})
        rows = [dict(t=i*.2,end=i*.2+.0002,p=86 if i==50 else 53,
                     ticks=18 if i==50 else 0,threads=[[1234567,10,False,180000000]] if i==50 else [],
                     lanes={"10":[18,0,1,0]} if i==50 else {},watched=1)
                for i in range(100)]
        end = dict(samples=len(rows),peak_C=86,elapsed_s=20.,cpu_pct=.6,throttle_delta={})
        record = report.profile(head,rows,end,t=10.)
        self.assertTrue(record["periodic"] and record["high"])
        self.assertEqual(record["busiest"],[dict(cpu=10,core=20,ticks=19)])
        self.assertEqual(record["leading_threads"][0]["last_cores"],[20])
        self.assertNotIn("1234567",json.dumps(record))
        rows[12]["ticks"] = 22
        self.assertFalse(report.profile(head,rows,end,t=10.)["periodic"])
        self.assertRaises(ValueError,report.profile,head,rows,dict(end,throttle_delta={"20":1}),10.)
