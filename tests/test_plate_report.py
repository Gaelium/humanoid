from unittest import TestCase

from scripts import cover_report as cover,roll_report as roll


class Comparison(TestCase):
    def test_threshold(self):
        self.assertEqual(cover.status(2.,2.01),"clear")
        self.assertEqual(cover.status(1.99,2.),"uncertain")
        self.assertEqual(cover.status(1.98,1.99),"miss")

    def test_intervals(self):
        def box(x):
            return dict(lower_mm=x,upper_mm=x+.01)
        a=box(1.)
        for x,gate in ((1.2,"yes"),(2.,"uncertain"),(2.03,"no")):
            value=cover.interval(a,box(x))
            self.assertEqual(value,cover.interval(box(x),a))
            self.assertEqual(value["agreement"],gate)
            self.assertAlmostEqual(value["max_delta_mm"],x-.99)
        self.assertEqual(cover.interval(a,a)["min_delta_mm"],0.)

    def test_stops(self):
        def row(dt,x):
            m=dict(trace=[[0.,0.,0.,0.],[1.,.2,0.,0.],[2.,.3,0.,x]],
                   rackout={"move_s":.5},first_contact_s={"wellstop-1":1.2,"wellstop1":2.5},
                   plate_mm=x+.3,correction_mm=[x+.1])
            return dict(id=str(dt),initial=dict(dt=dt,mode="E"),metrics=m)
        a=roll.compare(row(.00025,0.),row(.000125,1.2))
        self.assertEqual(a["first_s"],2.)
        self.assertTrue(a["after_stop"])
        self.assertFalse(a["within_mm"])
        b=roll.compare(row(.00025,0.),row(.000125,.9))
        self.assertIsNone(b["after_stop"])
        self.assertTrue(b["within_mm"])
