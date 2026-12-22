import unittest

import numpy as np

from cx import mug_prediction as mug


class CommandInterval(unittest.TestCase):
    def test_delayed_input_reuses_state_not_position_history(self):
        tape = dict(qpos=np.eye(4),qvel=np.arange(8,dtype=float).reshape(4,2),
                    ctrl=np.array([[1.],[1.],[3.],[2.]]))
        states,now,late = mug.pair_states(tape)
        self.assertEqual(now.tolist(),[0,1,2,3])
        self.assertEqual(late.tolist(),[1,4,5])
        for key in tape:
            np.testing.assert_array_equal(states[key][now],tape[key])
            np.testing.assert_array_equal(states[key][late],tape[key][:-1] if key == "ctrl" else tape[key][1:])
        tape["ctrl"][3,0] = np.nan
        with self.assertRaises(RuntimeError):
            mug.pair_states(tape)

    def test_either_veto_withholds_pair_and_version_disagreement_is_visible(self):
        a = np.zeros((7,25))
        a[:,3] = 1.
        b,y = a.copy(),a.copy()
        a[[4,5],22] = .11
        b[4,22] = .12
        y[6,22] = .11
        result = mug.sensitivity(dict(native=a,host=b),[y],[dict(flagged=[1,5],supported=[3])],
                                 np.arange(4),np.arange(4,7))
        self.assertEqual(result["disputed"],[2])
        row, = result["runs"]
        self.assertEqual(row["predicted"],[3])
        self.assertEqual(row["missed"],[1,2])
        self.assertEqual(row["transition"],dict(withheld=2,missed=[],extra=[3]))
        self.assertEqual(row["support"],dict(withheld=3,missed=[],extra=[]))

    def test_command_difference_can_fail_when_each_endpoint_passes(self):
        a = np.zeros((3,25))
        a[:,3] = 1.
        y = a.copy()
        y[1,22],y[2,22] = -.06,.06
        self.assertFalse(mug.batch.limits(a,y)["failures"])
        result = mug.sensitivity(dict(native=a,host=a),[y],[dict(flagged=[],supported=[])],
                                 np.arange(2),np.array([2]))
        self.assertEqual(result["runs"][0]["extra"],[1])
