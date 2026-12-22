import unittest

import numpy as np

from cx import watch_pulse as pulse


class Pulse(unittest.TestCase):
    def test_control_direction_and_grid(self):
        f = pulse.forces([0.,1.41,0.],.2)
        self.assertEqual(len(f),770)
        np.testing.assert_array_equal(f[:2],[[0.,1.41,0.],[0.,0.,0.]])
        np.testing.assert_allclose(f[2],[1.1,0.,0.])
        np.testing.assert_allclose(np.linalg.norm(f[2:],axis=1),np.repeat(.2*np.linspace(5.5,8.,8),96))
        for measured in ([0.,0.,0.],[0.,0.,1.4],[1.1,0.,0.]):
            with self.assertRaises(RuntimeError):
                pulse.forces(measured,.2)

    def test_receding_shift_and_last_frame(self):
        def pos():
            return np.array([0.,0.,.7,1.,0.,0.,0.])
        x = dict(first=pos(),midpoint=pos())
        p = np.tile(pos(),(317,3,1))
        p[116:,0,1] = .011
        p[117:,0,1] = .009
        p[117:,2,0] = .012
        p[:,1,1] = .01
        s = np.zeros(p.shape[:2])
        s[-1,2] = .051
        out = pulse.timing(p,s,x,83)
        self.assertEqual((out["midpoint"],out["end"],out["recrossed"]),(1,1,1))
        self.assertEqual((out["missed_midpoint"],out["midpoint_only"],out["too_fast"]),(1,1,1))
        self.assertEqual((out["earliest"],out["latest"]),(200,201))
        self.assertFalse(out["still"]["end"])
        x["midpoint"][1] = -.011
        out = pulse.timing(p[-116:],s[-116:],x,284)
        self.assertEqual(out["midpoint"],3)
        self.assertEqual(out["midpoint_only"],2)
        with self.assertRaises(RuntimeError):
            pulse.timing(p,s,x,84)
