"""Keep the original pile task limits and pressure windows independent of model selection."""
import json
import math
from pathlib import Path
import unittest

import numpy as np

from cxcloth import carry


class PickupChecks(unittest.TestCase):
    def setUp(self):
        path = Path(carry.__file__).parent/"results/cxcloth09_both2_full.json"
        self.m = json.loads(path.read_bytes())["metrics"]

    def test_full_limits(self):
        self.assertEqual(carry.test_limits(self.m,1.), [])
        for k, v, event in [("bite",.89,"acquire"), ("raised",.049,"lift"), ("hold_mm",39.9,"lift"),
                            ("slip_mm",12.01,"slip"), ("held",.89,"pair"), ("carry",.89,"pair"),
                            ("lower_N",.05,"lower_bite"), ("lower_drag_mm",10.,"second"),
                            ("lower_lift_mm",8.,"second"), ("retreat_mm",39.9,"release"),
                            ("end_gap_mm",29.99,"release"), ("tail_N",.0011,"release"),
                            ("peak_strain",.26,"strain"), ("dock_mm",15.1,"park"),
                            ("indent_mm",1.01,"penetration"), ("min_z_mm",-.01,"penetration"),
                            ("airborne_min_mm",4.99,"activation"), ("settle_m_s",.051,"settle")]:
            with self.subTest(k):
                self.assertEqual(carry.test_limits({**self.m,k:v},1.),[event])
        with self.assertRaises(ValueError):
            carry.test_limits({**self.m,"hold_mm":math.nan},1.)

    def test_pressure_not_just_at_observation_times(self):
        values = np.zeros((81,2,3,3))
        values[:,:,2,0] = .05
        values[11,1,2,0] = .049
        values[10,0,2,1] = .053
        result = carry.load_window(values,carry.FIRST+1,carry.FIRST+81)
        self.assertEqual(result,dict(exchanges=80,paired=79,minimum_N=.049,lower_peak_N=.053,
                                     samples=4,sample_paired=4))
