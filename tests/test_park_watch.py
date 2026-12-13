import unittest

import numpy as np

from robot import home_view,reacquire,park_watch
from scripts.park_watch_trials import all_cases


class ParkView(unittest.TestCase):
    def test_pairs(self):
        cases=all_cases()
        self.assertEqual(len(cases),9)
        self.assertEqual(len({(c["task"],c["pulse"]) for c in cases}),9)
        self.assertTrue(all(c["policy"]=="park" for c in cases))

    def test_registration(self):
        cam=home_view.calibration("right")
        view=park_watch.shifted(cam,.31)
        im=np.zeros((cam.height,cam.width),dtype=np.uint16)
        im[::53,::47]=795
        np.testing.assert_allclose(cam.cloud(im)+[.31,0,0],view.cloud(im),atol=1.e-12)
        np.testing.assert_allclose(cam.axes,view.axes,atol=1.e-12)

    def test_parked_stop(self):
        case=all_cases()[0]
        d=home_view.environment(case)
        p,first=reacquire.planning(case,d)
        changed=park_watch.fixed(dict(d,y=d["y"]-.086),first["stop_m"])
        q,last=reacquire.planning(case,changed)
        self.assertEqual(first["stop_m"],last["stop_m"])
        self.assertTrue(park_watch.same_rest(p,q))
        self.assertTrue(all(t["mm"]==0. for t in last["stops"]))
        # An impossible fixed stop may not jump to another one to force a join.
        distant=park_watch.fixed(d,.035)
        v,info=reacquire.planning(case,distant)
        self.assertTrue(all(t["mm"]==0. for t in info["stops"]))
        self.assertTrue(v is None or not park_watch.same_rest(p,v))
