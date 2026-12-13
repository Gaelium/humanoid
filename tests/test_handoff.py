"""A pause statement cannot silently hide a regression or a missing result."""
import unittest
from robot.ledger import canonical,digest
from scripts.paused import describe,require
from scripts.history_audit import source_digest


class CheckpointTest(unittest.TestCase):
    key="a"*64
    setup={"common":{"model":"test"},"grid":{"seed":[0,1,2]}}

    def row(self,i,outcome="fail"):
        return dict(id=f"{i}-{outcome}",outcome=outcome,case=i,config_sha256=self.key)

    def test_registered(self):
        entry=describe(self.key,self.setup,[])
        self.assertEqual(entry["status"],"registered_only")
        self.assertEqual(entry["remaining"],[0,1,2])
        self.assertEqual(entry["finished"],0)
        require(entry,self.key,self.setup,[])

    def test_retained_and_interrupted(self):
        settings=dict(self.setup,retain=[0],replaces="previous")
        rows=[self.row(1,"interrupted"),self.row(2)]
        entry=describe(self.key,settings,rows)
        self.assertEqual(entry["status"],"interrupted")
        self.assertEqual(entry["remaining"],[1])
        self.assertEqual((entry["attempts"],entry["interrupted"],entry["finished"]),(2,1,1))
        require(entry,self.key,settings,rows[::-1])
        retried=rows+[self.row(1)]
        self.assertIsNone(describe(self.key,settings,retried))
        with self.assertRaises(ValueError):
            require(entry,self.key,settings,retried)
        with self.assertRaises(ValueError):
            describe(self.key,settings,rows+[self.row(0)])

    def test_reject_new_or_modified_records(self):
        rows=[self.row(0)]
        entry=describe(self.key,self.setup,rows)
        self.assertEqual(entry["status"],"partial")
        for changed in ([self.row(0,"pass")],[dict(rows[0],metrics={"peak":42})],rows+[self.row(1)],[]):
            with self.subTest(rows=changed),self.assertRaises(ValueError):
                require(entry,self.key,self.setup,changed)

    def test_reject_invalid_rows(self):
        for rows in ([self.row(0),self.row(0,"pass")],[self.row(3)],
                     [self.row(1,"interrupted")]*2,[self.row(-1,"interrupted")],
                     [dict(self.row(0),config_sha256="b"*64)]):
            with self.subTest(rows=rows),self.assertRaises(ValueError):
                describe(self.key,self.setup,rows)

    def test_historical_source_bytes(self):
        files={"robot/main.py":"blob1","native/test.cpp":"blob2"}
        blobs={"blob1":digest(b"one"),"blob2":digest(b"two")}
        expected=digest(canonical({"native/test.cpp":digest(b"two"),"robot/main.py":digest(b"one")}).encode())
        self.assertEqual(source_digest(files,blobs),expected)
        self.assertNotEqual(source_digest(files,dict(blobs,blob2=digest(b"three"))),expected)
        with self.assertRaises(KeyError):
            source_digest(files,{"blob1":blobs["blob1"]})
