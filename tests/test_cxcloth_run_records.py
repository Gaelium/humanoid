"""The last complete checkpoint, shutdown and original execution are all retained."""
from unittest import TestCase

from cxcloth import run_records as records


class Restarts(TestCase):
    def test_every_boundary(self):
        self.assertEqual(records.blocks(9682),49)
        self.assertEqual(records.blocks(33882),170)
        self.assertEqual(records.blocks(34082),171)
        self.assertEqual(records.blocks(34201),172)
        for n in (9681,34083,34200,34202):
            self.assertRaises(ValueError,records.blocks,n)

    def test_guard_shutdown_and_duty(self):
        raw = (b"utc,s,cpu,state,temp,free,worker,util,foreign,locked,power\n"
               b"000,0,61,run,54,6000,166,40,0,0,13\n"
               b"001,.05,82,rest,54,6000,166,45,0,0,14\n"
               b"002,.16,94,abort,52,6100,166,30,0,0,11\n")
        summary = dict(samples=3,peak_cpu_C=94,peak_gpu_C=54,peak_activity_pct=45,
                       peak_worker_MiB=166,min_free_MiB=6000,peak_W=14,paced=True,rest_s=.11,
                       max_interval_ms=110,observed_worker_samples=3,exit=-9)
        self.assertEqual(records.reconcile(raw,summary),("000","002"))
        for change in (dict(rest_s=.05),dict(exit=0),dict(paced=False),dict(peak_cpu_C=82)):
            self.assertRaises(ValueError,records.reconcile,raw,dict(summary,**change))
        self.assertRaises(ValueError,records.reconcile,raw.replace(b"94,abort",b"94,rest"),summary)
        self.assertRaises(ValueError,records.reconcile,raw.replace(b"45,0,0",b"45,0,1"),summary)

    def test_archive_failure_survives_two_attempts(self):
        from cxcloth.pile_table import read
        row,_ = read("nodes8")
        self.assertEqual(row["continuations"],2)
        self.assertEqual((row["outcome"],row["cpu_peak_C"]),("fail",94))
        self.assertEqual([row[k] for k in ("acquisition_samples_24","carry_paired_6120",
                                           "hold_paired_1400")],[0,0,0])
        self.assertEqual(row["failures"],"collision acquire pair lift slip")
