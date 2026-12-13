import unittest
import numpy as np
from scripts.valve_timing import starts,trials,repeats,choose
from robot.sink import trajectory,valve_motion


class ValveTiming(unittest.TestCase):
    def test_dish_schedule_and_button_stay_fixed(self):
        controls={c["wrist_case"]:c for c in starts()}
        self.assertEqual(len(trials()),16)
        self.assertEqual(len(repeats(.25)),24)
        for c in trials()+repeats(.25):
            ref=controls[c["wrist_case"]]
            first,old=trajectory(ref)
            other,new=trajectory(c)
            self.assertEqual(old,new)
            self.assertEqual(first.t,other.t)
            np.testing.assert_array_equal(first.values,other.values)
            a=valve_motion(ref,old)
            b=valve_motion(c,new)
            np.testing.assert_array_equal(a.values,b.values)
            np.testing.assert_allclose(np.subtract(a.t,b.t),[0.,c["valve_lead"],c["valve_lead"],0,0,0,0,0,0])
            peak=lambda p:abs(p.at((p.t[2]+p.t[3])/2)[1][4])
            self.assertLess(peak(b),peak(a))
            for t in (old["rinse"],old["drain"],old["release"]):
                np.testing.assert_allclose(a.at(t),b.at(t))
            self.assertEqual(c["wrist_clock"],ref["wrist_clock"])
        with self.assertRaises(ValueError):
            valve_motion(dict(c,sidebar=False),new)

    def test_only_complete_runs_can_set_the_lead(self):
        rows=[dict(initial=c,outcome="pass",metrics={"wrist_pwm":{"axes":{"a":{"peak_command":.74}}}})
              for c in trials()]
        self.assertEqual(choose(rows),.1)
        rows[0]["metrics"]["wrist_pwm"]["axes"]["a"]["peak_command"]=.751
        self.assertEqual(choose(rows),.25)
        rows[-1]["outcome"]="fail"
        self.assertEqual(choose(rows),.1)
        rows[0]["outcome"]="fail"
        with self.assertRaises(ValueError):
            choose(rows)
