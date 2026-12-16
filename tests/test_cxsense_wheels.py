import unittest

import numpy as np

from cxsense.standstill import COUNT, LIMIT, RADIUS, envelope, veto
from cxsense.wheels import score, summarize, target_motion


class WheelTest(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(5)*.05
        self.zeros = np.zeros((5, 2))
        self.root = np.zeros((5, 7))
        self.root[:, 3] = 1.

    def observations(self, ticks=None, commands=None):
        return veto(self.t, self.zeros if ticks is None else ticks,
                    self.zeros if commands is None else commands, self.t[2:])

    def test_quiet_and_slip_are_indistinguishable(self):
        g = self.observations()
        self.assertTrue(g.valid.all())
        self.assertFalse(g.combined.any())
        self.root[2, 1] = .008
        motion = target_motion(self.root)
        np.testing.assert_allclose(motion, np.full(3, .008), atol=1.e-14)
        s = score(g.combined, self.t[2:], motion)
        self.assertEqual(s, dict(missed=3, quiet_holds=0, worst_mm=8., first_s=.1, last_s=.2))

    def test_creep_yaw_and_return(self):
        for tick in ((62, 62), (-62, -62), (-10, 10), (10, -10)):
            counts = self.zeros.copy()
            counts[1] = tick
            g = self.observations(counts)
            self.assertFalse(g.command.any())
            np.testing.assert_array_equal(g.combined, [True, True, False])
            np.testing.assert_array_equal(g.combined, g.encoders)
        self.assertGreater(62*COUNT*RADIUS, LIMIT)
        self.assertLess(10*COUNT*RADIUS, LIMIT)

    def test_current_command_misses_a_previous_request(self):
        commands = self.zeros.copy()
        commands[2, :] = .08/RADIUS
        g = self.observations(commands=commands)
        self.assertTrue(g.combined.all())
        self.assertFalse(g.encoders.any())
        np.testing.assert_array_equal(g.command, [True, False, False])

    def test_scale_and_tick_corners(self):
        reach = 1.4
        r = np.array([[50., -20.]])*COUNT
        center = envelope(r, reach, False)
        larger = envelope(r, reach, True)
        self.assertGreater(larger.item(), center.item())
        self.assertLess(envelope(self.zeros, reach, True).max(), LIMIT)
        self.assertTrue(np.all(center == envelope(-r, reach, False)))

    def test_invalid_evidence_holds(self):
        early = self.t[2:]-.001
        late = self.t[2:]+.05
        for now in (early, late, np.full(3, np.nan)):
            gate = veto(self.t, self.zeros, self.zeros, now)
            self.assertTrue(gate.combined.all())
            self.assertFalse(gate.valid.any())
        gap = self.t.copy()
        gap[2] += .003
        self.assertTrue(veto(gap, self.zeros, self.zeros, gap[2:]).combined.all())
        for value in (np.nan, np.inf, 1.01):
            counts = self.zeros.copy()
            counts[2, 0] = value
            self.assertTrue(self.observations(counts).combined.all())
        with self.assertRaises(ValueError):
            veto(self.t[:2], self.zeros[:2], self.zeros[:2], [])

    def test_roll_pitch_full_rigid_scoring(self):
        self.root[1, 3:5] = np.cos(.005), np.sin(.005)
        motion = target_motion(self.root)
        self.assertTrue((motion[:2] > LIMIT).all())
        self.assertEqual(motion[2], 0.)
        self.root[1, 3] = .5
        with self.assertRaises(ValueError):
            target_motion(self.root)

    def test_paired_request_resampling_keeps_modes_together(self):
        t = np.arange(11)*.05
        m = np.zeros(11)
        m[0] = .008
        a = np.arange(11) == 0
        b = np.arange(11) <= 1
        row = dict(task="unit", cell="one", windows=11, moving=1, policies={
            k: score(h, t, m) for k, h in zip(("C", "O", "P", "late"), (~a, a, b, ~b))})
        result = summarize([row, row])
        self.assertEqual(result["requests"], 1)
        self.assertEqual(result["policies"]["P"]["missed"], 0)
        self.assertTrue(result["advance"])
        self.assertEqual(result["deltas"]["missed"]["P-C"]["mix95_pp"], [-100., -100.])
        self.assertEqual(result["deltas"]["quiet_holds"]["P-O"]["delta_pp"], 10.)
