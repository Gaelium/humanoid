import json
import unittest
import numpy as np

from robot import stand,depth,register
from robot.ledger import records,digest,ROOT
from robot.run import check_initial,exact_case,expand


class Precision(unittest.TestCase):
    def test_no_rounding_future(self):
        short=dict(id="x",batch="staticview",initial={"offset":.123456})
        full=dict(offset=.1234564)
        check_initial(short,full,2)
        for row,schema in [(short,3),(dict(short,batch="new"),2)]:
            with self.assertRaises(ValueError):
                check_initial(row,full,schema)

    def test_matching_grid_order(self):
        for key in ("vacuum","rimstop","foldcross"):
            cases=expand(json.loads((ROOT/"scenes"/(key+".json")).read_text()))
            for row in records(batch=key):
                self.assertEqual(exact_case(row),cases[row["case"]])

    def test_original_sensor_image(self):
        r=next(records(batch="staticview"))
        case=exact_case(r)
        self.assertNotEqual(case,r["initial"])
        _,m,v,xml,_=stand.build(case)
        self.assertEqual(digest(xml.encode()),r["assets_sha256"])
        z=depth.Synthetic(register.FLOOR,r["seed"]).read(m,v)
        self.assertEqual(digest(z.tobytes()),r["metrics"]["frame_sha256"])
