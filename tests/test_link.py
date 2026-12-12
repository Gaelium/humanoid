import unittest
import numpy as np

from robot.link import (inputs, evaluate, LOCKED, READY, MOVING, BRAKING, CHAIN,
                        OVERLOAD, ARM, RESET, REST, FEEDBACK, solve)


class Supervisor(unittest.TestCase):
    def test_expiry_at_deadline_including_wrap(self):
        e = inputs(220)
        e[10,2:] = [1,101,2,10,1000,1]
        e[70,2:] = [1,101,3,70,1000,1]
        e[90,2:] = [1,101,4,90,1000,1]
        base = evaluate(e)
        self.assertEqual(base[69,0],MOVING)
        self.assertEqual(base[70,0],BRAKING)
        self.assertEqual(base[150,0],LOCKED)
        self.assertEqual(base[69,5],1)
        self.assertTrue((base[70:,5]==0).all())
        self.assertTrue((base[70:150,4]==1).all())
        self.assertLessEqual(np.max(np.diff(base[70:,3])),0.)
        for j in (0,5):
            e[:,j] += np.uint32(2**32-20)
        np.testing.assert_array_equal(evaluate(e),base)

    def test_ignore_stale_epoch_reordered_and_future_packets(self):
        e = inputs(150)
        e[10,2:] = [1,101,6,10,800,1]
        e[25,2:] = [1,100,8,25,1000,1]
        e[30,2:] = [1,101,5,30,1000,1]
        e[40,2:] = [1,101,7,50,1000,1]
        e[41,2:] = [1,101,7,9,1000,1]
        e[65,2:] = [1,101,8,4,1000,1]
        v = evaluate(e)
        np.testing.assert_allclose(v[10:70,3],.8)
        self.assertEqual(v[70,0],BRAKING)

    def test_reset_needs_separate_safe_edges_and_epoch(self):
        e = inputs(120)
        e[10,2:] = [1,101,2,10,1000,1]
        e[20,1] ^= CHAIN
        e[21:35,1] |= RESET | ARM
        e[36,1] |= RESET  # moving
        e[40:,1] |= REST
        e[41,1] |= RESET
        e[42,2:] = [1,101,3,42,0,1]
        e[43,1] |= ARM
        e[44,2:] = [1,102,1,44,750,1]
        e[45,1] |= ARM
        e[46,2:] = [1,102,2,46,0,1]
        e[47,1] |= ARM
        v = evaluate(e)
        np.testing.assert_array_equal(v[20:41,0],LOCKED)
        np.testing.assert_array_equal(v[41:47,0],READY)
        self.assertEqual(v[47,0],MOVING)
        np.testing.assert_array_equal(v[20:47,4],0)

    def test_shutdown_overrides_ramp(self):
        e=inputs(160)
        e[10,2:] = [1,101,2,10,1000,1]
        e[90,1] |= OVERLOAD
        v=evaluate(e)
        self.assertEqual(v[89,0],BRAKING)
        self.assertEqual(v[90,0],LOCKED)
        self.assertTrue((v[90:,3:]==0).all())

    def test_directed_streams(self):
        for task in ("chain","deadline","invalid","overload","feedback","burst","disconnect","limit","drop"):
            r = {}
            solve(dict(seed=112,task=task),r)
            self.assertEqual(r["outcome"],"pass",r)
