import unittest
from cx.device_cool import Rule,evaluate


def sample(n,p=80,hot=False,**kw):
    return dict(dict(minute=n,package=p,worker=55,median=51,p95=61,
                gpu=48,free=6000.,hot=hot,n=1130,run_s=7.,before=2.),**kw)


class WholeInvocation(unittest.TestCase):
    def test_steady_and_empty(self):
        self.assertEqual(evaluate([(sample(i),0) for i in range(1,18)])["allowance_ratio"],1.)
        self.assertIsNone(evaluate([])["allowance_ratio"])

    def test_limited_after_one(self):
        test = Rule()
        for n in range(1,31):
            row = test.close(sample(n,83,True),1) if n==1 else test.close(sample(n),0)
            self.assertEqual(row["after"],7. if n<=3 else 5. if n<=6 else 3.)
        rows = [test.close(sample(n),0) for n in range(31,37)]
        self.assertEqual(rows[-1]["after"],2.)

    def test_two_and_many(self):
        test = Rule()
        for n in range(1,11):
            if n in (1,5,10):
                self.assertEqual(test.close(sample(n,83,True),1)["after"],7.)
            else:
                self.assertGreaterEqual(test.close(sample(n),0)["after"],5.)
        self.assertTrue(all(test.close(sample(n),0)["after"]==7 for n in range(11,31)))

    def test_sustained_or_bad(self):
        for p,n in ((83,2),(84,1)):
            test = Rule()
            test.close(sample(1,p,True),n)
            self.assertTrue(all(test.close(sample(j),0)["after"]==7 for j in range(2,32)))
        with self.assertRaises(RuntimeError):
            Rule().close(sample(1,83,True),0)
        test = Rule()
        self.assertEqual(test.close(sample(1,p95=64),0)["after"],3.)
        self.assertEqual(test.close(sample(2,median=56),0)["after"],5.)
