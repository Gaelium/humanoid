from unittest import TestCase
from unittest.mock import patch
from cx import native_repeat as study


class Native(TestCase):
    def test_idle_uses_elapsed_time_including_guards(self):
        now = [3.]
        called = []
        def rest(t):
            called.append(t)
            now[0] += t+.3
        study.until(3.,lambda:now[0],rest)
        self.assertGreaterEqual(now[0],18.)
        self.assertLess(now[0],18.33)
        self.assertLessEqual(max(called),.02)
        study.until(3.,lambda:99.,self.fail)

    def test_entire_idle_includes_overshoot_and_veto(self):
        rows = [dict(t=i,package=(93 if i==60 else 60),worker=48,after_rest_s=3.,off=.9)
                for i in range(120)]
        report = study.exposure(rows,dict(idle=5.,start=80.,end=118.))
        self.assertEqual((report["phase"],report["peak_C"],report["idle_s"]),("idle",93,75.))
        self.assertEqual(report["resting_highs"],1)
        candidate = dict(batch="cxpace02",whole_run_veto=[],
                         primary=dict(rows=list(range(4)),steps=[{}],approved=5))
        study.accepted(candidate)
        for change in (dict(whole_run_veto=[1]),dict(batch="cxpace01"),
                       dict(primary=dict(candidate["primary"],approved=7)),
                       dict(primary=dict(candidate["primary"],rows=[1,2]))):
            self.assertRaises(RuntimeError,study.accepted,dict(candidate,**change))

    def test_primary_gate_and_workload_binding(self):
        # Keep the test independent of private observations.
        with patch.object(study.trial,"history",return_value={"mode":"cpu","steps":[]}):
            self.assertRaises(ValueError,study.pin)
        self.assertEqual(study.trial.BASE,study.ORIGINAL)

    def test_wrong_affinity_and_priority_cannot_launch(self):
        with patch.object(study.os,"sched_getaffinity",return_value={28}), \
                patch.object(study.os,"getpriority",return_value=0), \
                patch.object(study.subprocess,"Popen") as popen:
            self.assertRaises(RuntimeError,study.launch,{})
            popen.assert_not_called()

    def test_public_clocks_and_failed_gates_are_preserved(self):
        import json
        root = study.ROOT/"cx/results"
        four = json.loads((root/"cxpace01_cloth_04.json").read_bytes())
        full = json.loads((root/"cxpace01_cloth_full.json").read_bytes())
        cpu = json.loads((root/"cxpace01_cpu_04.json").read_bytes())
        self.assertEqual(four["rows"],full["primary"]["rows"][:4])
        self.assertEqual(full["primary"]["approved"],5)
        self.assertEqual(cpu["approved"],7)
        for result in (cpu,full["primary"]):
            for step,gate in enumerate(result["steps"]):
                self.assertEqual(study.trial.step(result["rows"][step*4:(step+1)*4]),gate)
        self.assertEqual(cpu["steps"][0]["failures"],["work-temperature-3"])
        self.assertEqual(full["primary"]["steps"][1]["failures"],["work-temperature-5","slower-deep8"])
