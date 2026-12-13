import unittest

from scripts.dense_report import cuts,intersection,indexed,SIDE
from scripts import press_repeat


class DenseComparison(unittest.TestCase):
    def test_count_and_pressure(self):
        for shape,q,expected,low in ((25,2,49*37,3.),(25,4,97*73,12.),(49,2,97*73,12.),
                                     (25,12,289*217,108.),(49,6,289*217,108.)):
            n,a,b=cuts(shape,q)
            self.assertEqual(expected,n)
            self.assertAlmostEqual(low,a)
            self.assertAlmostEqual(low*4,b)

    def test_lattice(self):
        # Matching labels in different encodings need not mark the same material.
        u={6*SIDE+6:100,12*SIDE+6:347}
        v={6*SIDE+6:117,6*SIDE+7:900,12*SIDE+12:305}
        x=intersection((u,6),(v,1))
        self.assertEqual((x["total_after"],x["n_1"],x["n_2"],x["shared"],x["union"]),(3,2,2,1,3))
        self.assertAlmostEqual(x["delta_mm"],.017)
        self.assertEqual(x["step_mm"],5.)
        self.assertIsNone(intersection((u,3),({},1))["delta_mm"])
        self.assertIsNone(intersection(({},1),({},1))["jaccard"])

    def test_origin_and_boundary(self):
        def point(key):
            return dict(sites=[[key,101]],count=1,simultaneous_mm=.100,individual_mm=.101,peak_mm=.101)
        k=97*73-1
        dense=289*217-1
        p=dict(spacing_mm=5.,near=point(k),loaded=[dict(pad=point(k))])
        q=dict(spacing_mm=.833333,near=point(k),loaded=[dict(pad=point(dense))],
               material_grid=[289,217],reference_grid=[97,73])
        self.assertEqual(indexed(p,"near"),indexed(q,"near"))
        self.assertEqual(indexed(p,"left"),({dense:101},6))
        self.assertEqual(indexed(q,"left"),({dense:101},1))
        q["loaded"][0]["pad"]=point(dense+1)
        self.assertRaises(AssertionError,indexed,q,"left")

    def test_replayed_grid(self):
        rows=list(press_repeat.cases())
        self.assertEqual(len(rows),30)
        self.assertEqual([c["order"] for c in rows[-2:]],[12,6])
        self.assertEqual([c["order"] for c in (rows[7],rows[18])],[2,4])
