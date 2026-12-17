"""Independent limits on the GPU companion. No launches or device queries."""
from io import StringIO
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from cx import co_run as c


class Companion(TestCase):
    def test_cpu_charge_with_blocking_and_overrun(self):
        samples = iter([12_000_000,13_000_000,13_000_000,13_000_000,23_000_000,20_000_000])
        budget = c.Budget(lambda:next(samples))
        self.assertTrue(budget.charge(.05,False))
        self.assertAlmostEqual(budget.debt,.054)
        self.assertTrue(budget.charge(.05,True))
        self.assertFalse(budget.charge(.05,True))
        self.assertFalse(budget.charge(1.,True))
        self.assertTrue(budget.charge(.05,False))
        with self.assertRaises(RuntimeError):
            budget.charge(.05,False)

    def test_device_thresholds_leave_the_native_limits_unchanged(self):
        nv = SimpleNamespace(nvmlDeviceGetCurrentClocksThrottleReasons=lambda _:0,
                             nvmlClocksThrottleReasonHwThermalSlowdown=64)
        reader = object()
        limit = c.Limit(nv,None,reader,7.)
        def sample(temp=60.,worker=62.,gpu=44.,free=7484):
            limit.observe(1.,temp,worker,False,reader,dict(temp=gpu,free=free))
        sample()
        for args in (dict(temp=85.),dict(worker=76.),dict(gpu=74.),dict(free=2303)):
            with self.assertRaises(RuntimeError):
                sample(**args)
        nv.nvmlDeviceGetCurrentClocksThrottleReasons = lambda _:64
        with self.assertRaises(RuntimeError):
            sample()
        self.assertEqual((c.device.MAX_GPU,c.device.FREE,c.cool.ABORT),(85,1332,94.))

    def test_extra_lease_cannot_be_a_substitute_for_the_gpu_lock(self):
        with patch.object(c.Path,"read_text",return_value=""):
            with self.assertRaises((RuntimeError,FileNotFoundError)):
                c.native()
        self.assertEqual(c.GPU_LOCK,c.ROOT/".local/accelerator.lock")
        self.assertNotEqual(c.SECOND,c.JOBS/"cpu.lock")
        with self.assertRaises(RuntimeError):
            c.launch("arbitrary")

    def test_native_observer_requires_a_cool_recent_history(self):
        import json
        base = ["CPU [28], start","Pacing cpu 2 qualified","Restore 1:7"]
        current = dict(peak_C=82,p95_C=60,worker_C=66,other=.7)
        lines = ["Production minute 7 "+json.dumps(current)]*5
        for source,ok in ((lines,True),(lines[:4],False),(lines+["Elapsed 70 s"],False),
                          (lines+["Production minute 7 "+json.dumps(dict(current,peak_C=86))],False)):
            with patch.object(c.Path,"read_text",return_value="\n".join(base+source)):
                if ok:
                    self.assertEqual(c.ambient(),50)
                else:
                    with self.assertRaises(RuntimeError):
                        c.ambient()

    def test_previous_guard_decision_drives_debt_accounting(self):
        reader = SimpleNamespace(paused=False)
        target = StringIO()
        feedback = c.Feedback(target,reader)
        feedback.write("utc,s,cpu,state\r\n")
        feedback.write("0,.0,49.,rest,40\r\n")
        self.assertTrue(reader.paused)
        feedback.write("0,.05,50.,run,42\r\n")
        self.assertFalse(reader.paused)
        self.assertIn("rest,40",target.getvalue())

    def test_weight_elapsed_instead_of_counting_samples(self):
        from cx.co_report import activity
        def at(t,util):
            return dict(utc=t,util=util,bandwidth=1,power=10,worker=util,state="run" if util else "rest")
        sample = [at(0,0),at(.1,90),at(.5,20),at(1,100)]
        actual = activity(sample,.05,.75)
        self.assertAlmostEqual(actual["mean_GPU_pct"],(90*.4+20*.25)/.7)
        self.assertAlmostEqual(actual["mean_W"],10.)
        self.assertAlmostEqual(actual["allocated_s"],.65)
        self.assertAlmostEqual(actual["unsuspended_s"],.65)
        with self.assertRaises(RuntimeError):
            activity(sample,.2,1.1)

    def test_compare_exact_preceding_native_window(self):
        from datetime import datetime,timezone
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from cx.co_report import native
        with TemporaryDirectory() as d:
            log = Path(d)/"native.csv"
            with log.open("x") as f:
                print("utc,elapsed_s,sample_C,state,rest_s,peak_C",file=f)
                rest = 0
                for i in range(11):
                    state = "run" if i in (1,4,7) else "rest"
                    t = datetime.fromtimestamp(1000+i,timezone.utc)
                    print(t.isoformat(),i,53,state,rest,53,sep=",",file=f)
                    rest += state=="rest"
            result = native(log,1005.5,1010.)
            self.assertAlmostEqual(result["prior"]["unsuspended_pct"],200/4.5)
            self.assertAlmostEqual(result["overlap"]["unsuspended_pct"],100/4.5)
            self.assertAlmostEqual(result["change_pp"],-100/4.5)
            with self.assertRaises(RuntimeError):
                native(log,1005.5,1010.4)

class NativeDescriptor(TestCase):
    def test_direct_lease_requires_pid_inode_and_whole_lock(self):
        key = 0x103,5,300
        raw = "lock:\t1: FLOCK  ADVISORY  WRITE 101 103:05:300 0 EOF"
        c.direct(raw,key,101)
        self.assertEqual(c.owner(raw[5:],key),101)
        for bad in ("",raw.replace("WRITE","READ"),raw.replace("101","110"),
                    raw.replace("300","301"),raw.replace("0 EOF","1 EOF"),
                    raw.replace("FLOCK","POSIX"),raw+"\n"+raw):
            with self.assertRaises(RuntimeError):
                c.direct(bad,key,101)

    def test_kernel_stat_command_can_contain_spaces(self):
        from unittest.mock import MagicMock
        p = MagicMock()
        (p/"stat").read_bytes.return_value = b"99 (a large title) S "+b"0 "*18+b"67890 42"
        self.assertEqual(c.birth(p),67890)
