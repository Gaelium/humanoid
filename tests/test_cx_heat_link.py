from io import StringIO
import json
from unittest import TestCase
from unittest.mock import Mock, patch

from cx import cool, heat_link


class GuardEvents(TestCase):
    def test_record_heat_during_suspension(self):
        proc = Mock()
        proc.poll.side_effect = [None]*3+[0,0]
        proc.returncode = 0
        stream = StringIO()
        with patch.object(cool.thermal,"read",side_effect=[60,93,55]), \
                patch.object(cool.thermal,"notify"), \
                patch.object(cool.time,"monotonic",side_effect=[0,.05,.10,.15,.21]), \
                patch("sys.stderr",new=StringIO()):
            cool.supervise(proc, [], stream, paced=True)
        self.assertIn(",0.1,93,rest,0.05,93",stream.getvalue())

    def test_link_all_samples_once_and_hide_identity(self):
        traces = [dict(utc=0.,ticks=100,cores={"10":20,"28":44},throttle={}),
                  dict(t=.2,p=51,groups=[["code",345678,25],["python",987654,3]],
                       active={"10":16,"28":3},tasks=[["code",345678,456789,10,3,1]],
                       components={"10":[5,0,8,3],"28":[0,3,0,0]}),
                  dict(t=.4,p=51,groups=[["code",345678,0]],active={"28":4},tasks=[]),
                  dict(end=.42,throttle={},peak=51,cpu_pct=.51,samples=2)]
        entries = [(-.1,55,"run"),(.04,86,"rest"),(.2,90,"rest"),(.32,52,"run"),(.45,91,"abort")]
        got = heat_link.link(traces,entries)
        self.assertEqual((got["guard_hot"],got["linked_hot"]), (3,2))
        self.assertEqual((got["hot_during_burst"],got["hot_other"]), (1,0))
        self.assertEqual(got["events"][0]["busiest"],
                         [dict(core=20,lane=10,ticks=16,user=5,nice=0,system=8,irq=3)])
        self.assertTrue(got["events"][0]["threads"][0]["moved"])
        self.assertEqual(got["events"][0]["state_before"],"rest")
        for pid in ("345678","456789","987654"):
            self.assertNotIn(pid,json.dumps(got))
        with self.assertRaises(ValueError):
            heat_link.link(traces,list(reversed(entries)))
        with self.assertRaises(ValueError):
            heat_link.link(traces[:-1],entries)
