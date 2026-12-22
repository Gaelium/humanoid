import unittest

import numpy as np

from cx import cuff_lift, isolated_device, garment_epoch


class ReducedTravel(unittest.TestCase):
    def setUp(self):
        self.names = ["Touch","Grip","Lift","Hold","Lower cloth","Release","Withdraw"]
        self.rows = np.zeros((8,14))
        self.rows[:,0] = np.arange(8)
        self.rows[3:5,4] = .06825
        self.rows[5:7,4] = .00625
        self.rows[7,4] = .09225

    def test_only_the_lift_and_hold_height_change(self):
        changed = cuff_lift.motion(self.rows,self.names)
        expected = self.rows.copy()
        expected[3:5,4] = .044
        np.testing.assert_array_equal(changed,expected)
        self.assertEqual(self.rows[3,4],.06825)
        np.testing.assert_array_equal(changed[:3],self.rows[:3])

    def test_refuse_different_program(self):
        for i,j in ((4,0),(3,4),(5,4),(4,8)):
            x = self.rows.copy()
            x[i,j] = np.nan if j==0 else .05
            with self.assertRaises(RuntimeError):
                cuff_lift.motion(x,self.names)

    def test_separate_folder_and_mandatory_pacing_evidence(self):
        self.assertEqual(garment_epoch.directory("lift44"),cuff_lift.PATH)
        self.assertNotEqual(garment_epoch.directory("short1").parent,cuff_lift.PATH.parent)
        with self.assertRaises(RuntimeError):
            garment_epoch.directory("../short1")
        with self.assertRaises(RuntimeError):
            isolated_device.sources(None,"lift44")
        name = "audit-"+"0"*32
        self.assertEqual(isolated_device.sources(name,"lift44"),isolated_device.sources(name)+cuff_lift.FILES)
        self.assertEqual(isolated_device.sources(name,"short1"),isolated_device.sources(name))
