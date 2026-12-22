"""Nominal dimensions for the longer carriage are necessary but insufficient."""
import unittest

from hardware.cx_cost import guide_access as seat


class Bracket(unittest.TestCase):
    def test_projections(self):
        d = seat.stack()
        rows = {(x["row_mm"],x["length_mm"]):x for x in d["depths"]}
        self.assertEqual(len(rows),6)
        for y in (-20.,-7.,6.):
            five,six = rows[(y,5.)],rows[(y,6.)]
            self.assertEqual(five["projection_mm"],2.3 if y<0 else 2.)
            self.assertEqual(six["nominal_bottom_mm"],-.3 if y<0 else 0.)
            self.assertGreater(five["nominal_bottom_mm"],0.)
            self.assertAlmostEqual(five["thickness_mm"]+five["projection_mm"],5.)

    def test_access(self):
        d = seat.stack()
        self.assertEqual(d["top_edge_mm"],.38)
        self.assertEqual(d["rear_tab_mm"],.10)
        self.assertEqual(d["front_access_radial_mm"],.25)
        self.assertEqual(d["shank_radial_mm"],.10)
        self.assertEqual(d["max_iso_access_radial_mm"],-.31)
