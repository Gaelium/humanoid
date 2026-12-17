from unittest import TestCase

from cx.work_rates import device,group


class Throughput(TestCase):
    def sample(self):
        return (b"s,state,util,power,bandwidth,cpu,temp,core_worker,worker,free\n"
                b"0.01,run,50,12,2,58,52,48,111,7100\n"
                b"0.31,rest,10,7,1,56,49,45,111,7010\n"
                b"1.01,abort,95,4,3,88,47,48,111,6800\n")

    def test_time_weighted_and_terminal_included_in_peaks(self):
        value = group([device(self.sample())])
        self.assertEqual(value["board_pct"],22.)
        self.assertEqual(value["free_MiB"],6800.)
        self.assertEqual(value["unsuspended_pct"],30.)
        self.assertEqual(value["CPU_C"],88.)
        self.assertEqual(value["abort"],1)

    def test_censor_missing_or_post_stop_intervals(self):
        for invalid in (self.sample().replace(b"0.31,rest",b"0.31,abort"),
                        self.sample().replace(b"1.01",b"2.01")):
            with self.assertRaises(RuntimeError):
                device(invalid)
