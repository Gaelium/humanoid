import unittest
from cx import join_pace as pace
from cx import twin_rate as timing


def guard():
    return dict(peak_package_C=81,peak_guard_C=62,peak_worker_C=62,p95_C=59,
        native=dict(change_pp=-1.,overlap=dict(peak_logged_C=82)),max_gap_ms=85.,elapsed_s=120.)


def sample(count):
    rows = [dict(case=case,ratio=ratio,guard=guard(),eligible=True,
                 wall_s=ratio*20.,elapsed_s=ratio*20.+3.,cpu_s=20.) for case,ratio in timing.ORDER[:count]]
    return dict(batch="cxtwin02",advance=False,rows=rows,
                tiers=[timing.tier(rows[4*i:4*i+4],i) for i in range(len(rows)//4)])


class Qualification(unittest.TestCase):
    def test_tiers_and_slowdown(self):
        for n,q in ((0,7),(2,7),(4,5),(8,3),(9,3),(12,2)):
            r = sample(n)
            self.assertEqual(pace.qualified(r),q)
        data = sample(8)
        data["rows"][5]["wall_s"] *= 2.
        data["tiers"][1] = timing.tier(data["rows"][4:],1)
        self.assertEqual(pace.qualified(data),5)

    def test_disallow_promotion(self):
        a = sample(12)
        a["rows"][5]["guard"]["peak_package_C"] = 83
        with self.assertRaises(RuntimeError):
            pace.qualified(a)
        b = sample(4)
        b["advance"] = True
        with self.assertRaises(RuntimeError):
            pace.qualified(b)
        c = sample(4)
        c["tiers"][0]["eligible"] = False
        with self.assertRaises(RuntimeError):
            pace.qualified(c)

    def test_review(self):
        g = guard()
        self.assertFalse(pace.resource(g)["warning"])
        g["peak_package_C"] = 83
        self.assertTrue(pace.resource(g)["warning"])
        g["native"]["change_pp"] = -2.1
        self.assertFalse(pace.resource(g)["eligible"])
        g["elapsed_s"] = 48.
        self.assertTrue(pace.resource(g)["eligible"])
        g["native"]["overlap"]["peak_logged_C"] = 85
        self.assertFalse(pace.resource(g)["eligible"])

    def test_registered(self):
        self.assertEqual(pace.task("view","4","s"),("join4s","cx.join"))
        self.assertEqual(pace.task("watch","10","r"),("joinwatch10r","cx.join_recovery"))
        for x in (("watch","12","m"),("view","5","f"),("sleep","0","k")):
            with self.assertRaises(RuntimeError):
                pace.task(*x)
