import unittest

import numpy as np

from cx import plate_batch as batch


class SimultaneousStates(unittest.TestCase):
    def test_loop_memory_is_bounded_aligned_and_never_recycled(self):
        from types import SimpleNamespace
        memory = batch.IntervalScratch(SimpleNamespace(ptr=4096,capacity=1024))
        self.assertEqual(memory.allocate(17),4096)
        self.assertEqual(memory.allocate(257),4352)
        memory.deallocate(4096,17)
        with self.assertRaises(RuntimeError):
            memory.allocate(257)
        self.assertEqual(memory.allocate(256),4864)
        with self.assertRaises(RuntimeError):
            memory.allocate(1)
        with self.assertRaises(RuntimeError):
            batch.IntervalScratch(SimpleNamespace(ptr=1,capacity=1024))

    def test_changing_storage_cannot_hide_a_previously_retained_error(self):
        x = np.zeros((4,25))
        x[:,3] = 1.
        y = x.copy()
        y[2,24] = .11
        old = dict(clocks=[dict(flagged=[1])],median_batch_s=2.)
        clock = [dict(elapsed_s=.5,flagged=[1,2],supported=[])]
        score = batch.evaluate(dict(native=x,host=x),[y],clock,[np.arange(4)],previous=0)
        self.assertTrue(score["runs"][0]["transition"][0]["clear"])
        result = batch.compare_layouts((old,x),clock,[y],score)
        self.assertEqual(result["speed"],4.)
        row, = result["comparisons"]
        self.assertEqual(row["changed_referrals"],[2])
        self.assertEqual(row["previously_retained_failures"],[2])
        self.assertFalse(row["clear"])

    def test_identical_states_only(self):
        a = {k:np.eye(3) for k in batch.FIELDS}
        b = {k:x.copy() for k,x in a.items()}
        b["ctrl"][1,2] = 1.e-14
        data,where = batch.unique([a,b])
        self.assertEqual(where.tolist(),[[0,1,2],[0,3,2]])
        for k,table in data.items():
            np.testing.assert_array_equal(table[where[1]],b[k])
        b["qvel"][0,0] = np.inf
        with self.assertRaises(RuntimeError):
            batch.unique([a,b])

    def test_no_dropped_tail_or_cancellation_across_references(self):
        a = np.zeros((67,25))
        a[:,3] = 1.
        b = a.copy()
        b[48,23] = .12
        prediction = a.copy()
        prediction[66,23] = .11
        result = batch.evaluate({"native":a,"host":b},[prediction],
                [{"flagged":[48],"supported":[66]}],np.arange(64)[None,:])
        row, = result["runs"]
        self.assertEqual(row["native"]["failures"],[66])
        self.assertEqual(row["host"]["failures"],[48,66])
        self.assertEqual(row["transition"][1]["missed"],[66])
        self.assertTrue(row["support"][0]["clear"])
        self.assertEqual(row["support"][1]["retained"],2)
        self.assertEqual(row["slot_violations"],[1])
        self.assertEqual(result["versions"]["failures"],[48])
