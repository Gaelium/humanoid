from unittest import TestCase
from cx.overlap import attach,iso,LAUNCH


def row(a,b):
    return dict(job=str(a),request=dict(case=dict(task="plate")),execution=LAUNCH,
                started=iso(a),finished=iso(b),wall_s=b-a,cpu_s=.1*(b-a))


class Overlap(TestCase):
    def test_half_open_and_multiple(self):
        intervals = [dict(id="a",kind="gpu",start=5.,end=11.),dict(id="b",kind="cpu",start=11.,end=14.)]
        d = attach([row(1.,5.),row(5.,9.),row(9.,12.),row(12.,13.)],intervals)
        self.assertEqual(d["counts"],dict(none=1,cpu=1,gpu=1,**{"cpu+gpu":1}))
        self.assertEqual(d["seconds"],dict(gpu=6.,cpu=2.))
        self.assertEqual([s["id"] for s in d["rows"][2]["slices"]],["a","b"])

    def test_double_counts_and_wrong_lease(self):
        item = dict(id="a",kind="gpu",start=5.,end=11.)
        for trials in ([item,item],[item,dict(item,id="x")]):
            with self.assertRaises(RuntimeError):
                attach([row(1.,10.)],trials)
        with self.assertRaises(RuntimeError):
            attach([dict(row(1.,6.),execution="old")],[item])

    def test_missing_terminal_interval(self):
        with self.assertRaises(RuntimeError):
            attach([dict(row(1.,6.),wall_s=1.)],[])
