import unittest
from functools import lru_cache

from scripts import paired_end as p,stitch_pair


@lru_cache(maxsize=1)
def paired():
    return p.results(p.groups(p.INPUTS))


class TransferTests(unittest.TestCase):
    def test_gates(self):
        rows,faces=paired()
        self.assertEqual(len(faces),56)
        self.assertEqual([q["case"] for q in rows if q["finish"]],[6,7,8,9])
        self.assertTrue(all(q["retreat"] for q in rows))
        self.assertTrue(all(q["carry"] and q["alternate_flags"] for q in rows[10:]))
        self.assertTrue(all(q["faces"]>0 and not q["geometry"] for q in rows[2:6]))
        self.assertEqual(rows[0]["hold_fraction"],0.)

    def test_finer_comparison(self):
        a=paired()[0]
        b=[dict(q,prior=q["id"]) for q in a]
        x=p.compare(a,b)
        self.assertEqual(sum(q["qualifies"] for q in x),4)
        self.assertFalse(x[2]["agreement"])
        for key,delta in (("lift_mm",2.01),("shift_mm",2.01),("carry_fraction",-.051),
                          ("hold_fraction",-.051),("overlap",-.021),("center_mm",2.01),
                          ("jaw_N",2.),("motor_mm_s",2.01),("slide_mm_s",2.01),("down_N",2.)):
            y=b.copy()
            y[6]=dict(y[6],**{key:y[6][key]+delta})
            out=p.compare(a,y)[6]
            self.assertEqual(out["issues"],key)
            self.assertFalse(out["qualifies"])

    def test_prescribed_loads(self):
        z=stitch_pair.compare(p.groups(stitch_pair.INPUTS))
        self.assertEqual(sum(q["n"] for q in z),768)
        self.assertTrue(all(q["gpu_ppm"]<=100. for q in z))
        self.assertLess(max(q["max_delta_N_m"] for q in z),.0001)
        self.assertTrue(all(q["cuda_ms"]>0. and q["gpu_mib"]>0. for q in z))
