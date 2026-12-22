from copy import deepcopy
from unittest import TestCase

from cx import join_evidence as evidence, verify_epoch
from cx.reference import ROOT


def fixture(code, index=0):
    fast = code in "iv"
    raw = dict(events=[], metrics={"interference":None}, plan_s=1.+fast, sim_s=6.-fast)
    plan = dict(brief=dict(seed=0), calls=15, candidates=1, machine="m", input_sha256="input",
                command="cmd", duration=2., physical=12 if fast else 15,
                cache={"point_hits":3} if fast else {}, cpu_s=2.-fast, wall_s=3.-fast)
    return dict(index=index, code=code, case=["table",-90], plans=[plan],
                binding=dict(scene="a", seed=1, machine="m", assets="b", initial="o"),
                values=dict(image="frame", strict=True, events=[], contact=False,
                            plan_cpu_s=plan["cpu_s"], plan_wall_s=plan["wall_s"], seconds=2.),
                tape=dict(file=code+".npz", frames=40, sha256="tape"), raw=raw,
                guard=dict(native=None,schedule="isolated-1:7"))


def raw(r):
    return r["raw"]


class Exact(TestCase):
    def test_disagreements_survive(self):
        a,b = fixture("u"),fixture("i")
        self.assertTrue(evidence.compare(a,b,"view",raw)["exact"])
        for key, prop, wrong in (("raw", "metrics", dict(interference=True)), ("tape","sha256","new"),
                                 ("values", "strict", False), ("raw","events",["collision"]),
                                 ("plans", "input_sha256", "new"), ("plans","command","new"),
                                 ("plans", "candidates", 0), ("plans","duration",2.1)):
            changed = deepcopy(b)
            data = changed[key][0] if key=="plans" else changed[key]
            data[prop] = wrong
            check = evidence.compare(a, changed, "view", raw)
            self.assertFalse(check["exact"])
            self.assertNotIn("process_ratio", check)
        b["plans"][0]["physical"] += 1
        with self.assertRaises(RuntimeError):
            evidence.compare(a,b,"view",raw)

    def test_no_cross_schedule_wall_ratio_or_partial_advance(self):
        rows = {(i,code):fixture(code,i) for i in range(4) for code in "ui"}
        rows[0,"i"]["guard"] = dict(native=dict(prior={}))
        data = evidence.exact(rows,"view",raw)["ui"]
        self.assertTrue(data["all_exact"])
        self.assertEqual(data["planning"]["elapsed"]["indices"], [1,2,3])
        self.assertEqual(data["planning"]["process"]["indices"], [0,1,2,3])
        self.assertNotIn("elapsed_ratio", data["pairs"][0])
        rows.pop((3,"i"))
        data = evidence.exact(rows,"view",raw)["ui"]
        self.assertFalse(data["all_exact"])
        self.assertFalse(data["planning"])

    def test_watch_motion_is_not_wall_time(self):
        a,b = fixture("r"),fixture("i")
        for i, rec in enumerate((a,b)):
            rec.update(pre_motion=["agree"],scoring=dict(push=[],post="post",target_mm=[0,0,0]))
            rec["binding"]["source_room"] = "same"
            rec["raw"].update(sim_s=9.,wall_s=12.+i,log=[dict(estimate_s=i, seen=True)])
        self.assertTrue(evidence.compare(a,b,"watch",raw)["exact"])
        b["raw"]["sim_s"] += .005
        self.assertFalse(evidence.compare(a,b,"watch",raw)["exact"])
        b["raw"]["sim_s"] = 9.
        b["raw"]["log"][0]["seen"] = False
        self.assertFalse(evidence.compare(a,b,"watch",raw)["exact"])
        b["scoring"]["post"] = "changed"
        with self.assertRaises(RuntimeError):
            evidence.compare(a,b,"watch",raw)

    def test_new_events_disclosed_even_without_loss(self):
        a,b = fixture("k"),fixture("i")
        a["values"].update(strict=False)
        b["values"].update(strict=False, events=["tip"], contact=True)
        results = evidence.paired({(0,"k"):a,(0,"i"):b}, "view", [0,1], "ki")
        self.assertFalse(results["complete"])
        self.assertNotIn("strict",results)
        self.assertTrue(results["warnings"]["0"]["new_interference"])
        self.assertEqual(results["warnings"]["0"]["new_events"], ["tip"])
        self.assertFalse(results["losses"])

    def test_reader_only(self):
        native = ROOT/".venv"
        gpu = ROOT/".local/gpu"
        verify_epoch.validate("cx.join_evidence", ["view"], native)
        verify_epoch.validate("cx.garment_epoch", ["prefix"], gpu)
        verify_epoch.validate("cx.spoon_trial", ["report","spoont0t-"+"b"*32], native)
        for args in (("cx.join",["join0k"],native), ("cx.garment_epoch",["prefix"],native),
                     ("cx.spoon_trial",["spoont0d"],native), ("cx.interactions",["crossview0x"],native),
                     ("cx.join_read",[],gpu), ("cx.join_read",["1"],native)):
            with self.assertRaises(RuntimeError):
                verify_epoch.validate(*args)


class Panel(TestCase):
    @staticmethod
    def study(view):
        from cx.stats import paired
        main = {"layouts":range(8)} if view else {"nominal":range(9),"side":range(9,13)}
        extra = (0,1,2,3) if view else (0,1,9,10)
        rows, contrasts = [], {}
        for j in range(8 if view else 13):
            for c in (("ksiumf" if view else "ksivrmf") if j in extra else "ksi"):
                rows.append(dict(index=j,code=c,case=[j],machine_sha256="base",image_sha256="frame",
                             outcome=dict(strict=True,contact=False,raw=True,credit=True)))
        for group,indices in dict(**main,components=extra).items():
            contrasts[group] = {}
            checks = (("su","ui","im","mf") if view else ("sv","ri","sr","vi","im","mf"))
            n = len(indices)
            for pair in checks if group=="components" else ("ks","ki","si"):
                contrasts[group][pair] = dict(complete=True, indices=list(indices),
                     matches={str(i):dict(same_body=True) for i in indices},layout95=[0.,0.],
                     strict=paired([1]*n,[1]*n),contact=paired([0]*n,[0]*n))
        return dict(batch="cxjoin01" if view else "cxjoin02", expected=len(rows), complete=True,
                    completed=len(rows), rows=rows, contrasts=contrasts,human_interventions=0)

    def test_independent_denominators_and_scores(self):
        from cx.comparison import joined_panel
        for view in (True,False):
            study = self.study(view)
            data = list(joined_panel(study))
            self.assertEqual(len(data), 21 if view else 36)
            self.assertEqual({d["n"] for d in data}, {4,8} if view else {4,9})
            self.assertTrue(all(d["better"]=="lower" for d in data if d["metric"]=="touched"))
            for edited in (dict(study,complete=False),dict(study,rows=study["rows"][:-1])):
                with self.assertRaises(ValueError):
                    list(joined_panel(edited))
            study["rows"][0]["outcome"]["strict"] = False
            with self.assertRaises(ValueError):
                list(joined_panel(study))
