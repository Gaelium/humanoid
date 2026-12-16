from unittest import TestCase
from cx.heat_desktop import assess


class Attribution(TestCase):
    def test_prior_decision_does_not_backdate_rest_or_publish_identifier(self):
        rows = [dict(cores={"10":20},ticks=100)]
        rows.extend(dict(t=float(i),temp=61,lanes={"10":[46,0,0,0]}) for i in range(1,8))
        rows[-1].update(sweep=[0.,1.1,6.9,7.],groups=[["code",123456,244,10,True,0]])
        rows.append(dict(cpu_pct=.7,throttle_delta={},samples=7,elapsed_s=7.,peak_C=61.))
        guard = [(0.,55.,"run"),(3.,85.,"rest"),(4.99,89.,"rest"),(5.,86.,"rest"),(8.,56.,"run")]
        stats = assess(rows,guard)
        self.assertEqual((stats["guard_highs"],stats["resting_highs"]),(3,1))
        self.assertNotIn("123456",str(stats))
        self.assertEqual(stats["warm"]["leaders"],{"code":1})
        self.assertRaises(ValueError,assess,rows,guard[1:])
