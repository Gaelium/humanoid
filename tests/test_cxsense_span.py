import unittest
from unittest.mock import patch

import numpy as np

from cxsense import lag, optics, span, still_study as base
from robot import depth, home_view


class ExposureIntervals(unittest.TestCase):
    def test_refusal_is_never_undone(self):
        for a in (base.CLEAR,base.UNKNOWN,base.MOTION):
            for b in (base.CLEAR,base.UNKNOWN,base.MOTION):
                self.assertEqual(lag.combine(a,b),b if a==base.CLEAR else a)
        with self.assertRaises(ValueError):
            lag.combine("bad",base.CLEAR)

    def test_shifted_rolling_exposure(self):
        with patch.object(lag.reverse,"raster",return_value=np.ones(512*384)) as scan:
            frame = lag.earlier(None,None,7,"creep")
        self.assertEqual(scan.call_args.args[3:],(-.100,.08,0.,0.))
        self.assertEqual(frame.camera,home_view.calibration("right"))
        self.assertEqual(frame.image.shape,(384,512))

    def test_unchanged_mount_and_illumination_masks(self):
        original = np.random.default_rng
        cameras = []
        def cast(m,v,eye,rays,mask=None):
            cameras.append((eye.copy(),rays.copy()))
            return np.ones(len(rays)),np.zeros(len(rays),dtype=int)
        with patch.object(optics,"_cast",cast):
            previous = optics.observe(None,None,12,"R2","dusk")
            extra = lag.earlier(None,None,12,"dusk")
            again = lag.earlier(None,None,12,"dusk")
        self.assertIs(np.random.default_rng,original)
        for eye,rays in cameras[1:]:
            self.assertTrue(np.array_equal(eye,cameras[0][0]))
            self.assertTrue(np.array_equal(rays,cameras[0][1]))
        self.assertNotEqual(previous.digest,extra.digest)
        self.assertEqual(extra.digest,again.digest)
        mask = np.random.default_rng([12,6593,0]).random((12,16))<=.15
        for frame in (previous,extra):
            self.assertFalse(frame.image[mask.repeat(32,axis=0).repeat(32,axis=1)].any())

    def test_older_nominal_changes_only_read_noise(self):
        def read(sensor, model, data):
            return np.full((384,512),sensor.rng.integers(1,60000),np.uint16)
        with patch.object(depth.Synthetic,"read",read):
            actual = lag.earlier(None,None,20,"nominal")
        expected = np.random.default_rng([20,12361,3]).integers(1,60000)
        self.assertTrue((actual.image==expected).all())

    def test_gate_checks_slow_motion_and_false_alarms(self):
        self.assertEqual(len(span.TRAVEL),10)
        groups = {p:dict(vs_short=dict(both=dict(n=35 if p=="glass" else 75,
                                                after=72 if p in span.TRAVEL else 0)),
                         lost_scenes=dict(T=0,TV=0),extra=0) for p in span.PROFILES}
        self.assertTrue(span.decide(groups)["advance"])
        groups["creep"]["vs_short"]["both"]["after"] = 71
        groups["still_half"]["extra"] = 3
        groups["dusk"]["lost_scenes"]["TV"] = 1
        self.assertEqual(span.decide(groups),dict(low_detection=["creep"],false_alarms=["still_half"],
                                                   static_losses=["dusk"],advance=False))
        del groups["glass"]
        with self.assertRaises(ValueError):
            span.decide(groups)
