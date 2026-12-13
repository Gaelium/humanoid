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

class ArchiveTest(unittest.TestCase):
    def test_round_trip_a_published_snapshot_against_terminal_row(self):
        from unittest.mock import patch
        from scripts import pause_state as pause

        key=dict(revision="a"*40,config_sha256="b"*64,assets_sha256="c"*64,case=2)
        token=digest(canonical(key).encode())
        source=dict(key,id="probe-0002-1234abcd",outcome="interrupted")
        completed=dict(key,id="probe-0002-1234ffff",outcome="fail")
        state=dict(file="flex-"+token+".npz",steps=400,source=source["id"])
        with patch.object(pause,"records",return_value=[source,completed]):
            saved=pause.associate(state)
            self.assertEqual(saved["completed"],completed["id"])
            self.assertEqual(pause.associate(saved),saved)
            for name,value in (("batch","other"),("case",1),("revision","d"*40),("completed",None)):
                altered=dict(saved,**{name:value})
                self.assertNotEqual(pause.associate(altered),altered)
            with self.assertRaises(ValueError):
                pause.associate(dict(saved,file="flex-"+"a"*64+".npz"))

    def test_snapshot_copy_keeps_its_own_file_and_checks_internal_digest(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory

        import numpy as np

        from robot.shell_resume import pack
        from scripts.pause_state import preserve,progress

        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            token="b"*64
            path=root/("flex-"+token+".npz")
            saved=root/"archive"
            data=dict(meta=json.dumps(dict(token=token,steps=400,run="test-0002-0011ffee")),solver=np.arange(4))
            pack(path,data)
            r=preserve(path,saved)
            self.assertEqual(preserve(path,saved),r)
            self.assertFalse(path.samefile(saved/path.name))
            self.assertEqual((r["kind"],r["source"],r["steps"]),("native","test-0002-0011ffee",400))
            pack(path,dict(data,solver=np.arange(5)))
            with self.assertRaises(ValueError):
                preserve(path,saved)
            self.assertEqual(progress(saved/path.name),r)
            np.savez(path,**data,sha256="forged")
            with self.assertRaises(ValueError):
                progress(path)

    def test_foreign_token_and_invalid_step_do_not_enter_inventory(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from robot.shell_resume import pack
        from scripts.pause_state import progress

        with TemporaryDirectory() as tmp:
            path=Path(tmp)/("b"*64+".npz")
            for token,n in (("c"*64,400),("b"*64,0)):
                pack(path,dict(meta=json.dumps(dict(token=token,steps=n,run="test-0002-0011ffee"))))
                with self.assertRaises(ValueError):
                    progress(path)

class CostReproductionTest(unittest.TestCase):
    def test_generated_cost_ledgers_keep_architecture_notes(self):
        import io
        from contextlib import redirect_stdout
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from scripts import bom,hand_cost

        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            out=Path(tmp)/"BOM.md"
            bom.make(out)
            self.assertEqual(out.read_bytes(),(bom.H/"BOM.md").read_bytes())
            self.assertEqual(hand_cost.report(),(bom.H/"hand-cost.md").read_text())

class PlaybackTest(unittest.TestCase):
    def test_local_media_optional_and_replay_separate(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from scripts import watch_checkpoint as watch

        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            local=root/".local"
            clips=local/"clips"
            clips.mkdir(parents=True)
            with patch.multiple(watch,ROOT=root,LOCAL=local):
                item=dict(id="b-0001-abcd",file=".local/clips/b-0001.mp4",fps=20,frames=17,
                          sha256=digest(b"original"),trace_sha256=digest(b"trace"))
                self.assertEqual(watch.local_video(item,False),(None,False))
                with self.assertRaises(FileNotFoundError):
                    watch.local_video(item,True)
                stem=clips/item["id"]
                stem.with_suffix(".mp4").write_bytes(b"replay")
                stem.with_suffix(".csv").write_bytes(b"trace")
                props=dict(item,replay=True,sha256=digest(b"replay"))
                stem.with_suffix(".json").write_text(json.dumps(props))
                self.assertEqual(watch.local_video(item,False),("clips/b-0001-abcd.mp4",True))
                stem.with_suffix(".csv").write_bytes(b"different")
                self.assertEqual(watch.local_video(item,False),(None,False))
                (root/item["file"]).write_bytes(b"original")
                self.assertEqual(watch.local_video(item,True),("clips/b-0001.mp4",False))
                (root/item["file"]).write_bytes(b"wrong")
                with self.assertRaises(ValueError):
                    watch.local_video(item,False)
                with self.assertRaises(ValueError):
                    watch.local_video(dict(item,file="../external.mp4"),False)

    def test_guide_scores_load_and_keeps_denominators(self):
        from scripts import watch_checkpoint as watch

        scores=watch.transfer_summary()
        self.assertIn("869 / 1,500",scores)
        self.assertEqual(scores.count("94 / 375"),2)
        shots=[x for x in watch.entries() if x[0]=="unseen"]
        self.assertEqual(len(shots),9)
        self.assertEqual(sum(x[-1] for x in shots),5)
        _,_,_,text,row,credit=shots[6]
        self.assertEqual(row["outcome"],"pass")
        self.assertFalse(credit)
        self.assertIn("10.485 N",text)
        self.assertIn("12.245 s",text)
        self.assertIn("6.57 s",shots[3][3])
