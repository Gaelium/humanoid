"""No private process data or hardware required."""
from copy import deepcopy
from unittest import TestCase

from cx import heat_birth as probe, heat_birth_report as report


def fixture():
    head = dict(target=10.,initial=80,hz=100,cores={"4":9,"6":10})
    rows = []
    for i in range(201):
        t = i/10.
        n = min(3,max(0,i-98))
        rows.append(dict(t=t,end=t+.0005,p=87 if i==100 else 55,
                         ticks=i+6*n,lanes={"4":4*i,"6":i},
                         new=[[1,60000000,4,True,0]] if 99<=i<=101 else []))
    return [head,*rows,dict(seconds=20.,samples=201,changes={},cpu_pct=.7,peak_C=87,unseen=0,created=1)]


class Birth(TestCase):
    def test_migrations_and_boundary_changes(self):
        self.assertEqual(probe.migrations(b"name\nse.nr_migrations   :    13\n"),13)
        self.assertRaises(ValueError,probe.migrations,b"no data")
        old = (33,8,0)
        self.assertEqual(probe.account(None,old),(33,8,True))
        self.assertFalse(probe.account(None,(33,8,1))[-1])
        for new in ((44,10,0),(44,8,1)):
            self.assertFalse(probe.account(old,new)[-1])
        self.assertEqual(probe.account((33,8,1),(44,8,1)),(11,8,True))
        self.assertRaises(ValueError,probe.account,old,(32,8,1))

    def test_window_leader_requires_an_uncensored_nonmigrating_thread(self):
        rows = fixture()
        good = report.profile(rows)
        self.assertEqual(good["strongest_ms"],180.)
        self.assertEqual(good["busiest_core"],9)
        self.assertTrue(good["group_burst"] and good["new_burst"] and good["stable_leader"] and good["high"])
        for value in ("moves","miss","tie","tick_gap"):
            x = deepcopy(rows)
            if value=="moves":
                for r in x[100:102]:
                    r["new"][0][3] = False
            elif value=="miss":
                x[-1]["unseen"] = 1
            elif value=="tie":
                for r in x[1:-1]:
                    r["lanes"]["6"] = r["lanes"]["4"]
            else:
                for r in x[1:-1]:
                    r["ticks"] = 0
            self.assertFalse(report.profile(x)["stable_leader"])
        rows[-1]["changes"] = {"20":1}
        self.assertRaises(ValueError,report.profile,rows)

    def test_guard_window_requires_boundary_witnesses(self):
        entries = [(0.,58.,"run"),(2.2,60.,"rest"),(9.95,89.,"rest"),(20.,58.,"run")]
        self.assertEqual(report.held(entries,10.),dict(rest=True,prior_rest_lead_s=7.8,logged_peak_C=89.))
        self.assertRaises(ValueError,report.held,entries[:-1],10.)
        self.assertRaises(ValueError,report.held,entries[:2]+[(9.96,95.,"abort"),entries[-1]],10.)
        self.assertFalse(report.held(entries[:2]+[(9.,65.,"run")]+entries[2:],10.)["rest"])
