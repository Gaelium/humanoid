"""Signed counterexamples in identical worlds. No prediction, integration or real controls."""
import json
import unittest

import numpy as np

from cx import mug_descent as study


def sample():
    y = np.zeros((5,25))
    y[:,3] = 1
    y[:,9] = y[:,12] = np.array([0.,.25,-.25,.50,-.50])*.001
    now = np.arange(5)
    late = np.zeros(4,dtype=int)
    phases = np.array(["Grip","Lift","Transfer","Place","Place"])
    views = {name:dict(features=y.copy()) for name in ("native","host","gpu")}
    projections = np.array([0.,.25,-.25,.50,-.50])
    pair = (projections,np.array([[.25,0.],[-.25,0.],[.5,1.],[-.5,-1.]]))
    scores = dict(violations=[],candidate=dict(higher_coverage=True,positive_retained=1))
    return phases,views,y,now,late,np.zeros((4,3)),pair,scores


class Descent(unittest.TestCase):
    def test_signed_inputs_for_each_registered_motion(self):
        from cx import warp_run
        self.assertEqual(tuple("lag"+k for k in study.TAGS),warp_run.DESCENT)
        for task in warp_run.DESCENT:
            self.assertEqual(set(warp_run.TASKS[task]),set(study.FILES))
            self.assertTrue(set(study.FILES) <= warp_run.sources(task).keys())
        self.assertNotIn("lagdescent",warp_run.TASKS)
        self.assertNotIn("mug_descent.py",warp_run.TASKS["lagbar"])

    def test_rotation_sign_and_body_translation(self):
        y = np.zeros((4,25))
        y[:,3:7] = [[1,0,0,0],[.5,.5,.5,.5],[-.5,-.5,-.5,-.5],[0,0,1,0]]
        y[:,0:3] = [.20,.2,-.3]
        y[:,7:10] = [.21,.3,-.2]
        y[:,10:13] = [.25,.1,-.3]
        np.testing.assert_allclose(study.heights(y),[50.,30.,30.,-50.],rtol=0.,atol=1.e-10)
        y[0,3] = 0.
        with self.assertRaises(RuntimeError):
            study.heights(y)

    def test_equality_ties_and_referred_contacts(self):
        data = sample()
        report = study.score(*data)
        for p in ("Lift","Transfer"):
            self.assertEqual(report["phases"][p]["retained_frames"],[])
        self.assertTrue(report["supports_screen"])
        self.assertEqual(report["phases"]["Place"]["retained_frames"],[3,4])
        data[5][2:,2] = [1,4]
        self.assertFalse(study.score(*data)["supports_screen"])

    def test_unanimity_preserves_original_veto(self):
        data = sample()
        data[1]["host"]["features"][3,9] = -.001
        r = study.score(*data)
        self.assertEqual(r["direction_disputes"],[3])
        self.assertEqual(r["missed"],[3])
        self.assertFalse(r["supports_screen"])
        data[5][2,2] = 1.
        data[-1]["violations"] = [4]
        r = study.score(*data)
        self.assertEqual(r["missed"],[4])
        self.assertEqual(r["phases"]["Place"]["retained_frames"],[])
        self.assertFalse(r["supports_screen"])
        for k in ("positive_retained","higher_coverage"):
            data = sample()
            data[-1]["candidate"][k] = 0
            self.assertFalse(study.score(*data)["supports_screen"])

    def test_corrupted_projection_or_sign_fails(self):
        for component,i in ((0,0),(1,(0,0)),(1,(1,1))):
            with self.subTest(component=component,i=i),self.assertRaises(RuntimeError):
                data = sample()
                data[6][component][i] += .00001
                study.score(*data)

    def test_no_predicted_world_before_control_read(self):
        with self.assertRaises((RuntimeError, KeyError, ValueError)):
            study.gate(json.dumps({}).encode(),b"{}")
        with self.assertRaises(RuntimeError):
            study.inputs("mugboth")
