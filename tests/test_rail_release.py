import math
import unittest
from scripts import rail_release as rail


def series(soft):
    rows=rail.template()
    for r in rows:
        angle=r["direction"]*r["incline"]
        movement=rail.continuous(.111,angle,2.25)-rail.continuous(.111,angle,.25)
        r.update(state="read",angle_deg=angle,angle_error_deg=.1,mass_g=111.,mass_error_g=1.,
                 t0_s=.25,t1_s=2.25,time_error_s=.02,x0_mm=50.,x1_mm=50.+1000.*movement*soft,
                 position_error_mm=.15)
    return rows


class Tilt(unittest.TestCase):
    def test_separation(self):
        for mode in (False,True):
            ok,obs,result=rail.analyze(reversed(series(mode)))
            self.assertTrue(ok)
            self.assertEqual(len(obs),30)
            for j in rail.GROUPS:
                self.assertEqual(result[j][int(mode)],"overlap")
                if j[1]:
                    self.assertTrue(result[j][int(not mode)].startswith("excluded"))

    def test_incomplete_and_level(self):
        z=series(True)
        z[5]["state"]="stopped"
        self.assertEqual(rail.analyze(z)[2][-1,5],("incomplete",)*2)
        z[0]["x1_mm"]+=1.
        ok,obs,result=rail.analyze(z)
        self.assertFalse(ok)
        self.assertEqual(result[-1,10],("level control unresolved",)*2)
        self.assertRaises(ValueError,rail.analyze,z[:-1])
        self.assertRaises(ValueError,rail.analyze,z+[z[0]])
        self.assertFalse(rail.analyze(rail.template())[0])

    def test_limits(self):
        q=series(False)[10]
        self.assertEqual(rail.interval(dict(q,mass_g=175.))["state"],"out_of_range")
        for bad in (dict(angle_deg=10.),dict(mass_g=math.nan),dict(position_error_mm=0.),
                    dict(t0_s=.2),dict(angle_error_deg=0.),dict(state="success")):
            self.assertRaises(ValueError,rail.interval,dict(q,**bad))
        for name in ("file","../file.csv","x/y.csv",".csv"):
            self.assertRaises(ValueError,rail.local,name)

    def test_monotone_interval(self):
        for ang in (-10.,0.,10.):
            a,b=rail.envelope(112.,2.,ang,.1,.25,2.25,.02)
            for m in (.110,.112,.114):
                for f in (-.1,.0,.1):
                    delta=rail.continuous(m,ang+f,2.25)-rail.continuous(m,ang+f,.25)
                    self.assertTrue(a<=delta*1000.<=b)
