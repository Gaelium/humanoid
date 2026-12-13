from pathlib import Path
import tempfile
import unittest

from robot.ledger import attempt, context, pack, records


class LedgerTest(unittest.TestCase):
    def test_recovered_film_has_own_id(self):
        from robot.run import media_source
        row=dict(batch="film",id="take2",parent="stop1")
        self.assertEqual(media_source(row),("take2",False))
        self.assertEqual(media_source(dict(row,batch="replay-abcdef",parent="take1")),("take1",True))

    def test_shard_recovery(self):
        from unittest.mock import patch
        from robot.ledger import atomic
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            common=context("long",dict(test=True),root)
            case=dict(design="test",mode="M",seed=1)
            def add(n):
                with attempt(root,common,n,case) as row:
                    row.update(outcome="pass",metrics=dict(text="a"*380000))
            add(0)
            add(2)
            pack(root,"long")
            add(1)
            def interrupt(path,body):
                if path.name=="long.0000.jsonl":
                    raise KeyboardInterrupt
                atomic(path,body)
            with patch("robot.ledger.atomic",side_effect=interrupt),self.assertRaises(KeyboardInterrupt):
                pack(root,"long")
            self.assertEqual([r["case"] for r in pack(root,"long")],[0,1,2])
            self.assertEqual(len(list(records(root))),3)
            self.assertTrue(all(p.stat().st_size<950000 for p in (root/"runs").glob("*.jsonl")))

    def test_source_race_before_first_attempt(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            config=root/"configs/race.json"
            def reject(revision,digest):
                raise RuntimeError("source changed")
            with self.assertRaisesRegex(RuntimeError,"source changed"):
                context("race",{},root,frozen=True,verify_source=reject)
            self.assertFalse(config.exists())
            seen=[]
            c=context("race",{},root,frozen=True,verify_source=lambda a,b:seen.append((a,b)))
            self.assertEqual(seen,[(c["revision"],c["code_sha256"])])
            saved=config.read_bytes()
            with self.assertRaisesRegex(RuntimeError,"source changed"):
                context("race",{},root,frozen=True,verify_source=reject)
            self.assertEqual(config.read_bytes(),saved)

    def test_log(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            common = context("example", {"a": 1}, root)
            with self.assertRaises(ValueError):
                context("example", {"a": 2}, root)
            case = dict(design="unit-test", mode="M", seed=42)
            with self.assertRaises(KeyboardInterrupt), attempt(root, common, 1, case) as first:
                raise KeyboardInterrupt
            with attempt(root, common, 1, case, first["id"]) as row:
                row.update(outcome="fail", metrics={"slip_mm": 100}, events=["slip"])
            with attempt(root, common, 2, case) as row:
                row["outcome"] = "excluded"
            self.assertEqual(len(pack(root, "example")), 3)
            self.assertEqual(len(pack(root, "example")), 3)
            rows = list(records(root))
            self.assertEqual(set(r["outcome"] for r in rows), {"fail", "interrupted", "excluded"})
            self.assertEqual(len(set(r["id"] for r in rows)), 3)

    def test_verified_resume_keeps_input_and_revision_on_new_checkout(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            config=dict(grid=dict(speed=[1,2],height=[3,4]))
            saved=context("frozen",config,root)
            with patch("robot.ledger.code_hash",return_value="changed"):
                with self.assertRaises(ValueError):
                    context("frozen",config,root)
                self.assertEqual(context("frozen",config,root,frozen=True),saved)
                with self.assertRaises(ValueError):
                    context("frozen",dict(grid=dict(height=[3,4],speed=[1,2])),root,frozen=True)

    def test_replace_interrupted_batch(self):
        from robot.run import replace_interrupted,successor,expand
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            plan=dict(common=dict(design="belt"),grid=dict(z=[1,2],a=[3,4]))
            old=context("old",plan,root)
            with self.assertRaises(TypeError),attempt(root,old,0,expand(plan)[0]) as failed:
                raise TypeError
            pack(root,"old")
            new=dict(plan,replaces="old")
            context("retry",new,root)
            self.assertEqual(successor(root,"old"),"retry")
            self.assertEqual(replace_interrupted(root,new),{0:failed["id"]})
            with self.assertRaises(ValueError):
                replace_interrupted(root,dict(new,grid={"a":[3,4],"z":[1,2]}))
            with attempt(root,old,1,expand(plan)[1]) as row:
                row["outcome"]="fail"
            pack(root,"old")
            with self.assertRaises(ValueError):
                replace_interrupted(root,new)
            self.assertEqual(replace_interrupted(root,dict(new,retain=[1])),{0:failed["id"]})
            for wrong in ([0],[1,1],[1,2]):
                with self.assertRaises(ValueError):
                    replace_interrupted(root,dict(new,retain=wrong))
