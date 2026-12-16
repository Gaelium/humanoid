from io import StringIO
from unittest import TestCase
from unittest.mock import patch,MagicMock

from cx import twin,twin_read


class Twin(TestCase):
    def test_preserve_counters_and_lease(self):
        lanes = MagicMock()
        lanes.read.return_value = dict(core_worker=53.,core_guard=47.)
        log = StringIO()
        with patch.object(twin.core_watch,"Lanes",return_value=lanes),patch.object(twin.common,"native",return_value=99):
            state = twin.Meter(99,100.,log)
            self.assertEqual(53.,state.temperature())
            lanes.check.assert_called_once()
            state.observe(state.start+.5,61.,53.,True,None)
            self.assertEqual("0.500000,61.0,53.0,47.0,1",log.getvalue().strip())
            for seconds,package,worker in ((1.,85.,60.),(1.,60.,76.),(100.,55.,55.)):
                with self.assertRaises(RuntimeError):
                    state.observe(state.start+seconds,package,worker,False,None)
            with patch.object(twin.common,"native",return_value=101),self.assertRaises(RuntimeError):
                state.observe(state.start+3.,60.,59.,False,None)

    def test_wrong_program_and_files(self):
        for name in ("other","../drawer","../../room"):
            with self.assertRaises(RuntimeError):
                twin.launch(name)
            with self.assertRaises(RuntimeError):
                twin_read.drawer(name)

    def test_gates(self):
        valid = dict(work_cpu_pct=10.,native=dict(change_pp=-2.),wall_ratio=1.35,
                     p95_C=65,peak_package_C=84,peak_worker_C=68)
        self.assertTrue(twin_read.qualifies(valid))
        for k,v in dict(work_cpu_pct=8.9,native=dict(change_pp=-2.1),wall_ratio=1.36,
                        p95_C=66,peak_package_C=85,peak_worker_C=69).items():
            self.assertFalse(twin_read.qualifies(dict(valid,**{k:v})))
