import json
import unittest

from cx.heat_bursts import describe


class Pulses(unittest.TestCase):
    def fixture(self):
        rows = [dict(utc=0., cores={"0":0,"7":12}, throttle={"12":9}, ticks=100)]
        for i in range(1, 133):
            active = 24 if i in (3,4,63,123) else 0
            rows.append(dict(t=i/10., p=88 if i in (3,5) else 61,
                             groups=[("code",6789,active), ("python",2112,42)],
                             tasks=[("code",6789,6789,7,5,1)],active={"7":5}))
        rows.append(dict(end=13.3,samples=132,seconds=13.3,peak=88,cpu_pct=1.3,throttle={"12":9}))
        return rows

    def test_cadence_and_redaction(self):
        result = describe(self.fixture())
        self.assertEqual(result["bursts"],3)
        self.assertEqual(result["gaps_5p5_through_6p6_s"],2)
        self.assertEqual(result["above"][85],dict(tracked=2,total=2,same_sample=1))
        self.assertEqual(result["high_or_max_samples"][0]["busiest"][0]["physical"],12)
        self.assertNotIn("6789",json.dumps(result))

    def test_incomplete_or_throttled(self):
        data = self.fixture()
        with self.assertRaises(ValueError):
            describe(data[:-1])
        data[-1]["throttle"]["12"] += 1
        with self.assertRaises(ValueError):
            describe(data)
