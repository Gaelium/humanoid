import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from cx import garment_read as reader


class Audit(TestCase):
    def test_every_forward_boundary_required(self):
        with TemporaryDirectory() as root:
            d = Path(root)
            def write(key,tick,t):
                (d/(key+".json")).write_text(json.dumps(dict(utc=t,tick=tick,cpu=t*.1)))
            write("fresh",47001,0.)
            records = [dict(utc=t,state="run",worker=99,util=65,bandwidth=3,power=28)
                       for t in [0.,.5,1.]]
            with self.assertRaises(RuntimeError):
                reader.activity_window(d,records,9482,47201,False)
            self.assertIsNone(reader.activity_window(d,records,9482,47201,True))
            write("tick-47200",47200,1.)
            m = reader.activity_window(d,records,9482,47201,False)
            self.assertEqual((m["timed"],m["mean_GPU_pct"],m["cpu_pct"]),(200,65.,10.))
            with self.assertRaises(RuntimeError):
                reader.activity_window(d,records,9481,47201,False)
            write("tick-47201",47201,1.1)
            with self.assertRaises(RuntimeError):
                reader.activity_window(d,records,9482,47201,False)

    def test_all_rate_changes_must_join(self):
        with TemporaryDirectory() as root:
            d = Path(root)
            def write(n,before,after):
                row = dict(minute=n,begin=60.*n,end=60.*(1+n),run_s=18.,package=80,worker=65,
                           gpu=59,free=7100,hot=False,before=before,after=after)
                (d/f"window-{n:04d}.json").write_text(json.dumps(row))
            write(1,1.,2.)
            write(2,2.,2.)
            self.assertEqual(reader.windows(d)["opening_ratios"],{"1":1,"2":1})
            write(2,1.,1.)
            with self.assertRaises(RuntimeError):
                reader.windows(d)

    def test_code_and_report_identity_required(self):
        with self.assertRaises(RuntimeError):
            reader.audit("short0","grip","../../outside")
        with self.assertRaises(RuntimeError):
            reader.jobs("unknown","grip")
