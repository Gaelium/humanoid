import unittest

from scripts.compare_homes import classify,compare,index


class PairedHomesTest(unittest.TestCase):
    example=dict(run="c",task="plate",cell="same",mode="M",seed="10",room="a"*64,valid="1",
                 robot_overlap_mm="0",executed="1",screen_mm="4",passed="1",peak_N="10")

    def test_exact_gates(self):
        row=self.example
        self.assertEqual(classify(row)["four"],1)
        for change,stage in ((dict(valid="False"),"invalid"),(dict(robot_overlap_mm=".01"),"robot_overlap"),
                   (dict(executed="0",screen_mm="",passed="0",peak_N=""),"path"),
                   (dict(screen_mm="-.01",passed="0"),"predicted"),(dict(passed="0"),"action"),
                   (dict(peak_N="10.0001"),"load")):
            with self.subTest(reason=stage):
                result=classify(dict(row,**change))
                self.assertEqual(result["stage"],stage)
                self.assertEqual(result["credited"],0)
        small=classify(dict(row,screen_mm="0"))
        self.assertEqual((small["credited"],small["four"]),(1,0))

    def test_missing_data_are_not_zeros(self):
        for key,val in (("peak_N",""),("peak_N","nan"),("screen_mm","inf"),("executed","0"),
                        ("valid",""),("robot_overlap_mm","-1"),("room","bad")):
            with self.subTest(field=key),self.assertRaises(ValueError):
                index([dict(self.example,**{key:val})])

    def test_reject_changed_requests(self):
        ref=index([self.example])
        for change in (dict(room="b"*64),dict(mode="E"),dict(seed="11"),dict(valid="0")):
            with self.subTest(change=change),self.assertRaises(ValueError):
                compare(ref,index([dict(self.example,**change)]))
        for change in (dict(run="d"),dict(seed="11")):
            with self.assertRaises(ValueError):
                index([self.example,dict(self.example,**change)])

    def test_count_both_directions_and_ignore_row_order(self):
        x=self.example
        y=dict(x,run="d",seed="11",passed="0")
        output=compare(index([x,y]),index([dict(y,passed="1"),dict(x,peak_N="12")]))
        self.assertEqual(len(output),4)
        for row in output:
            self.assertEqual((row["scheduled"],row["gains"],row["losses"],row["delta_pp"]),(2,1,1,0))
            self.assertEqual(row["candidate_load"],1)

    def test_reference_totals_differ_from_just_an_internal_pass(self):
        import csv
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from scripts.compare_homes import STAGES,audit

        def records():
            for task in range(15):
                for cell in ("same","item","room","both"):
                    for mode in "ME":
                        for seed in range(25):
                            score=seed!=0
                            yield dict(self.example,task=str(task),cell=cell,mode=mode,seed=str(seed),
                                       run=f"test-{task}-{cell}-{mode}-{seed}",peak_N="",
                                       screen_mm="4" if score else "-1",stage="complete" if score else "predicted",
                                       credited=str(int(score)),four=str(int(score)))

        lookup=index(records(),baseline=True)
        totals=[]
        for row in compare(lookup,lookup):
            item={name:row[name] for name in ("task","cell","mode","scheduled")}
            item.update(credited=row["baseline"],four=row["baseline_4mm"],ran=row["baseline_ran"])
            for stage in STAGES[:-1]:
                item["stage_"+stage]=row["candidate_"+stage]
            totals.append(item)
        self.assertEqual(len(totals),160)
        self.assertEqual(next(r for r in totals if r["task"]==r["cell"]=="all")["credited"],1440)
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/"summary.csv"
            def write():
                with path.open("w",newline="") as out:
                    writer=csv.DictWriter(out,fieldnames=totals[0])
                    writer.writeheader()
                    writer.writerows(totals)
            write()
            audit(lookup,path)
            totals[1]["credited"]+=1
            write()
            with self.assertRaises(ValueError):
                audit(lookup,path)
