"""Software replay selection, telemetry and frame cadence with no original images."""
import unittest

import numpy as np

from cx.replay import annotation, select, validate


class Replay(unittest.TestCase):
    def test_disagreements(self):
        groups = {k:{"S":dict(credited=1),"H":dict(credited=1)} for k in
                  [("mug","both"),("plate","room")]+[(str(i),"a") for i in range(7)]}
        groups["mug","both"]["S"]["credited"] = 0
        groups["plate","room"]["H"]["credited"] = 0
        for m in "SH":
            groups["0","a"][m]["credited"] = 0
        self.assertEqual(set(select(groups)), {"mug","plate"})
        groups["1","a"]["H"]["credited"] = 0
        with self.assertRaises(ValueError):
            select(groups)

    def test_discrete_event_is_not_a_video_estimate(self):
        row = dict(task="plate", credited=0, metrics=dict(support_audit=dict(
                   peak_N=10.684,phase="Grip",t_peak=13.795)))
        self.assertAlmostEqual(annotation(row).cue,13.795)
        self.assertFalse(annotation(row).passed)
        with self.assertRaises(ValueError):
            annotation(dict(row,credited=1))
        self.assertTrue(annotation(dict(task="mug",credited=1,metrics=dict(drift_mm=8.),
                                        event_s={},duration=1.)).passed)

    def test_missing_frame(self):
        z = dict(t=np.array([0.,.05,.1]),phase=np.array(["one","two","three"]),
                 model=np.zeros(1,np.uint8),qpos=np.zeros((3,2)),qvel=np.zeros((3,2)),
                 item=np.zeros((3,3)),ctrl=np.zeros((3,2)))
        header = dict(fps=20,frames=3)
        validate(z,header,.15)
        with self.assertRaises(ValueError):
            validate(z,header,.16)
        z["t"][1] = .073
        with self.assertRaises(ValueError):
            validate(z,header,.15)
