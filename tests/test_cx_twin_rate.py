import unittest
from cx import twin_rate as rate


class Secondary(unittest.TestCase):
    def test_controls(self):
        self.assertEqual([rate.reference(k)["frames"] for k in ("drawer","cup")],[361,334])
        for i in range(12):
            self.assertEqual(i,rate.decode("rate"+str(i)))
        for task in ("rate-1","rate01","rate12","rate0a","0"):
            with self.assertRaises(RuntimeError):
                rate.decode(task)

    def test_thermal_vetoes(self):
        g = dict(peak_package_C=82,peak_guard_C=69,peak_worker_C=68,p95_C=65,max_gap_ms=1000.,
                 native=dict(change_pp=-2.,overlap=dict(peak_logged_C=84)))
        self.assertTrue(rate.acceptable(g))
        for field,value in (("peak_package_C",83),("peak_guard_C",70),("peak_worker_C",69),
                            ("p95_C",66),("max_gap_ms",1001)):
            self.assertFalse(rate.acceptable(dict(g,**{field:value})))
        g["native"]["overlap"]["peak_logged_C"] = 85
        self.assertFalse(rate.acceptable(g))
        self.assertTrue(rate.fallback(82,70))
        self.assertTrue(rate.fallback(83,65))
        self.assertFalse(rate.fallback(82,69))

    def test_promotion(self):
        for i in range(3):
            a = [dict(case=case,ratio=t,cpu_s=12.,wall_s=wall,elapsed_s=wall+8.,eligible=True)
                 for (case,t),wall in zip(rate.ORDER[4*i:4*i+4],(140.,108.,120.,160.))]
            self.assertTrue(rate.tier(a,i)["eligible"])
            for key,value in (("eligible",False),("wall_s",145.),("elapsed_s",180.)):
                candidate = [a[0],dict(a[1],**{key:value}),*a[2:]]
                self.assertFalse(rate.tier(candidate,i)["eligible"])
            with self.assertRaises(RuntimeError):
                rate.tier(a[::-1],i)
