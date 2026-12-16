"""Check the fresh timing instrument without loading a CUDA environment."""
from unittest import TestCase
from unittest.mock import patch

from cx import coupled_load as load


class Trial(TestCase):
    def test_only_exact_fresh_interval(self):
        recorder = load.Span()
        calls = []
        def step(obj,tick,shell):
            calls.append((obj,tick,shell))
            return True
        with self.assertRaises(RuntimeError):
            recorder.call(step,None,47000,None)
        for i in range(47001,47201):
            self.assertTrue(recorder.call(step,1,i,2))
        self.assertEqual(calls,[(1,i,2) for i in range(47001,47201)])
        self.assertGreater(recorder.data["wall_s"],0.)
        with self.assertRaises(RuntimeError):
            recorder.call(step,1,47201,2)

    def test_failed_exchange(self):
        s = load.Span()
        with self.assertRaises(RuntimeError):
            s.call(lambda *_:False,None,47001,None)
        self.assertEqual(s.next,47001)

    def test_admission_needs_attestation(self):
        with patch.object(load,"CONTACT","different"):
            with self.assertRaises(RuntimeError):
                load.previous("shell")
        with self.assertRaises(RuntimeError):
            load.previous("unknown")

    def test_all_protections_are_required(self):
        from cx.coupled_read import eligible
        base = dict(p95_C=65,peak_package_C=84,peak_core_C=68,peak_GPU_C=67,
                    min_free_MiB=3072,observed_process_pct=12.5,native={"change_pp":-2.})
        self.assertTrue(eligible(base))
        for key,value in dict(p95_C=66,peak_package_C=85,peak_core_C=69,peak_GPU_C=68,
                              min_free_MiB=3071,observed_process_pct=12.6,native={"change_pp":-2.01}).items():
            self.assertFalse(eligible(dict(base,**{key:value})))
