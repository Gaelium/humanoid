"""No unpaired gains, early promotion, alarm erasure or timing credit on still cases."""
from unittest import TestCase
from cx import join_progress as progress


def trial(code, index, watch, passed=True):
    module = progress.join_recovery if watch else progress.join
    if watch:
        outcome = dict(done=True, placed=passed, within_time=True, screen=True, sim_s=10.,
                       post_settled=True, silent=False, raw=True)
    else:
        outcome = dict(ran=passed, credit=passed)
    outcome.update(events=[],strict=passed,contact=False)
    return dict(name=("joinwatch" if watch else "join")+str(index)+code,code=code,
                index=index,case=list(module.CASES[index]),outcome=outcome,image_sha256="frame",
                machine_sha256="body",frames=10 if passed or watch else 0,
                tape_sha256="film" if passed or watch else None)


def sample(view=True, count=None):
    panel = "view" if view else "watch"
    study = progress.join if view else progress.join_recovery
    jobs = [study.job(name) for _,name,module in progress.isolated_join.groups()
            if module == ("cx.join" if view else "cx.join_recovery")]
    rows = [trial(c,i,not view,i != 0 or c not in "ks") for i,c in jobs[:count]]
    items = {(r["index"],r["code"]):r for r in rows}
    segments = {"layouts":range(8)} if view else {"nominal":range(9),"side":range(9,13)}
    data = {}
    for key,indices in segments.items():
        data[key] = {}
        for c in "ks":
            check = progress.compare(items,indices,c,panel)
            data[key][c+"i"] = dict(complete=not check["missing"],warnings={},indices=check["observed"],
                                    gains=check["gains"],losses=check["losses"],strict=check.get("strict"))
    exact = {}
    for pair in progress.join_evidence.REPEATS[panel]:
        found = [dict(index=i,exact=True) for i in progress.interactions.EXTRA[panel]
                 if all((i,c) in items for c in pair)]
        exact[pair] = dict(pairs=found,all_exact=len(found)==4)
    return dict(batch=study.BATCH,expected=len(jobs),completed=len(rows),complete=len(rows)==len(jobs),
                human_interventions=0,rows=rows,contrasts=data,exact=exact)


class Progress(TestCase):
    def test_only_ordered_whole_groups_and_matched_bodies(self):
        for group in ("view", "table", "stem", "watch13", "crossview4", "gpuplace", "spoon0", "../watch0"):
            with self.assertRaises(RuntimeError):
                progress.group_jobs(group)
        for group,expected in (("view2","ksiumf"),("watch5","ksi"),("watch10","ksivrmf")):
            _,jobs = progress.group_jobs(group)
            self.assertEqual(expected,"".join(n[-1] for n,_ in jobs))
        for group,prefix,source in (("crosswatch10","joinwatch10","cx.join_recovery"),
                                    ("crossview3","join3","cx.join")):
            panel,jobs = progress.group_jobs(group)
            self.assertIn(panel,group)
            self.assertEqual(jobs,[(group+c,"cx.interactions") for c in "xy"]+
                                  [(prefix+c,source) for c in "mf"])

    def test_first_triplet_supplies_no_aggregate(self):
        x = sample(count=3)
        result = progress.report(x,"view")
        self.assertEqual("join0u",result["next_missing"])
        self.assertIsNone(result["decision"])
        self.assertNotIn("strict",result["comparisons"]["layouts"]["s"])
        x["rows"][0]["image_sha256"] = "changed"
        with self.assertRaises(RuntimeError):
            progress.report(x,"view")

    def test_disagreement_blocks_complete_screen(self):
        for panel in ("view","watch"):
            x = sample(panel=="view")
            self.assertTrue(progress.report(x,panel)["decision"]["eligible_for_simulation_review"])
            item = next(iter(x["exact"].values()))
            item["pairs"][0]["exact"] = item["all_exact"] = False
            self.assertFalse(progress.report(x,panel)["decision"]["eligible_for_simulation_review"])
            x["rows"][0] = x["rows"][1]
            with self.assertRaises(RuntimeError):
                progress.report(x,panel)

    def test_no_compensation_or_credit_for_waiting(self):
        items = {(i,c):trial(c,i,True) for i in range(9) for c in "si"}
        for i in (1,5,7):
            items[i,"i"]["outcome"]["sim_s"] = 1.
        items[0,"i"]["outcome"].update(strict=False,contact=True,silent=True,events=["tip"])
        items[2,"s"]["outcome"].update(strict=False)
        result = progress.compare(items,range(9),"s","watch")
        self.assertEqual(([2],[0]),(result["gains"],result["losses"]))
        self.assertEqual([0],result["new_silent"])
        self.assertEqual([0],result["new_interference"])
        self.assertEqual({"0":["tip"]},result["new_events"])
        self.assertFalse(result["clean"])
        self.assertFalse(result["disturbed"]["at_least_ten_percent"])
        self.assertEqual([0,2,3,4,6,8],result["disturbed"]["indices"])

    def test_tape_and_deadline(self):
        data = sample(count=3)
        data["rows"][2]["frames"] = 0
        with self.assertRaises(RuntimeError):
            progress.report(data,"view")
        watch = trial("i",0,True)["outcome"]
        watch.update(sim_s=80.01)
        with self.assertRaises(RuntimeError):
            progress.gate_checks(watch,"watch")
        watch.update(strict=False,within_time=False)
        self.assertEqual(["within_time"],progress.gate_checks(watch,"watch"))
