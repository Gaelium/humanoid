"""Geometry and comparison tests, without a physical rollout."""
import unittest

import numpy as np

from cx import contact_transfer as ct


class PhysicalPush(unittest.TestCase):
    def test_primitives(self):
        a,b = [ct.model(k) for k in ct.KINDS]
        for m in (a,b):
            np.testing.assert_array_equal(m.geom("block").size,[.045,.045,.0065])
            np.testing.assert_array_equal(m.body("slider").inertia,a.body("slider").inertia)
            self.assertEqual(m.body("slider").mass[0],.837)
            self.assertTrue(m.geom("block").conaffinity[0]&m.geom("tip").contype[0])
            self.assertFalse(m.geom("surface").conaffinity[0]&m.geom("tip").contype[0])
            self.assertTrue(m.geom("tip").priority[0] > m.geom("block").priority[0])
        self.assertEqual(a.geom("block").conaffinity[0],3)
        self.assertEqual(b.geom("block").conaffinity[0],2)
        points = b.geom_pos[2:6]
        np.testing.assert_allclose(points[:,:2].mean(0),0,atol=1.e-15)
        np.testing.assert_allclose((points[:,:2]**2).sum(1),2*.045**2/3)
        np.testing.assert_allclose(points[:,2]-b.geom_size[2:6,0],-.0065)

    def test_path(self):
        self.assertEqual(ct.N,35)
        self.assertEqual(ct.STEPS,30000)
        np.testing.assert_allclose(ct.PATH[0,0],[-.0225,.04975])
        np.testing.assert_allclose(ct.PATH[-1,0],[-.0225,-.10025])
        np.testing.assert_allclose(np.linalg.norm(ct.PATH[-1]-ct.PATH[0],axis=1),.15)
        np.testing.assert_allclose(np.linalg.norm(ct.STROKE[:,2:],axis=1),.02)
        self.assertEqual(ct.REPORT[0],0)
        self.assertEqual(ct.REPORT[-1],1499)

    def test_recorded_targets_remain_distinct_for_shared_prediction(self):
        x = np.zeros((ct.N,3))
        x[ct.WORLD.index((.28,0.,0.))] = [36.4,-93.6,70.2-360]
        results = ct.physical(x)
        self.assertEqual(results["plywood-initial"]["mm"],0.)
        self.assertAlmostEqual(results["plywood-initial"]["deg"],0.)
        self.assertGreater(results["pu-worn"]["mm"],0.)
        self.assertAlmostEqual(results["pu-worn"]["deg"],.9)
        self.assertFalse(ct.contrast(results,results)["improved"])
        a = {k:dict(v,mm=v["mm"]+1.,deg=v["deg"]+1.) for k,v in results.items()}
        self.assertTrue(ct.contrast(a,results)["improved"])
        a["delrin-initial"]["yaw_spreads"] -= 1.1
        self.assertFalse(ct.contrast(a,results)["improved"])

    def test_finite_quaternion_and_independent_velocities(self):
        x = np.zeros((ct.INTERVALS,1,17))
        x[:,:,3] = 1.
        x[:,:,2] = .0065
        x[:,:,7:9] = ct.PATH[1:,:1]
        y = x.copy()
        y[:,:,3] = -1.
        y[:,:,15] = .5
        self.assertEqual(ct.divergence(y,x)["failed_samples"],0)
        for j,t in ((0,.000251),(9,.05001),(14,.1001)):
            altered = y.copy()
            altered[19,0,j] += t
            diff = ct.divergence(x,altered)
            self.assertEqual(diff["onset_ms"],100)
            self.assertEqual(diff["failed_samples"],1)
        states = np.repeat(x,ct.N,axis=1)
        states[:,:,7:9] = ct.PATH[1:]
        self.assertTrue(ct.plane(states)["valid"])
        states[52,3,8] += .000101
        self.assertFalse(ct.plane(states)["valid"])
        states[52,3,8] = float("nan")
        with self.assertRaises(RuntimeError):
            ct.validate(dict.fromkeys(ct.KINDS,states))
