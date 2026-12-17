import unittest
from unittest.mock import patch
from cx import interactions as x


def sample(i,c,ok):
    machine = x.MACHINES.get(c,"original")
    v = dict(image=machine,strict=ok,events=[],contact=False)
    bind = dict(seed=i,scene="counter",machine=machine,assets=machine,
                initial=machine,source_room="counter")
    return dict(index=i,code=c,binding=bind,case=["cup",i],values=v,
                scoring=dict(push=[1,2],target_mm=[1,2,3],post=machine))


class Interactions(unittest.TestCase):
    def test_subset(self):
        for panel in ("view","watch"):
            for i in x.EXTRA[panel]:
                for c in "xy":
                    self.assertEqual(x.job("cross"+panel+str(i)+c),(panel,i,c))
        for key in ("crossview4x","crosswatch2x","crosswatch00x","crossview0s","watch9y"):
            with self.assertRaises(RuntimeError):
                x.job(key)

    def test_scope_and_no_speed_override(self):
        before = x.join.MACHINES.copy()
        def run(folder,name):
            self.assertEqual(name,"join0s")
            self.assertEqual(x.join.MACHINES["s"],x.MACHINES["f"])
            return dict(code="s",index=0,plans=[])
        with patch.object(x.join,"sources",return_value={}),patch.object(x.join,"trial",run):
            self.assertEqual(x.trial(None,"crossview0y")["control"],"y")
        self.assertEqual(x.join.MACHINES,before)

    def test_factorial(self):
        actions = [sample(i,c,c in ("y","i") or (c=="f" and i in (2,3)))
                   for i in x.EXTRA["view"] for c in "ksixmyf"]
        p = x.analyze("view",actions)
        self.assertTrue(p["complete"])
        self.assertEqual(p["pairs"]["ki"]["strict"]["gains"],4)
        self.assertEqual(p["pairs"]["yf"]["strict"]["losses"],2)
        self.assertEqual(p["interactions"]["original_to_flatmixed"]["mean"],-1)
        self.assertEqual(p["interactions"]["original_to_forward"]["cases"],[-2,-2,-1,-1])
        self.assertEqual(p["interactions"]["flatmixed_to_forward"]["mean"],-.5)
        self.assertEqual(p["pairs"]["yf"]["linked"]["by_environment"],[-1.,0.])
        self.assertFalse(x.analyze("view",actions[:-1])["complete"])
        with self.assertRaises(RuntimeError):
            x.analyze("view",actions+[actions[0]])

    def test_no_credit_for_a_mix_of_hardware(self):
        def actions(panel):
            return [sample(i,c,c in "im" or (i==0 and c=="f"))
                    for i in x.EXTRA[panel] for c in "ksixmyf"]
        p = {k:x.analyze(k,actions(k)) for k in x.EXTRA}
        outcome = x.candidates(p)
        self.assertTrue(outcome["i"]["eligible_for_review"])
        self.assertFalse(outcome["m"]["eligible_for_review"])
        self.assertFalse(outcome["f"]["eligible_for_review"])
        self.assertEqual(x.candidates({"watch":p["watch"]}),{})
        p["watch"]["pairs"]["si"]["warnings"] = {"1":dict(new_silent=True)}
        self.assertFalse(x.candidates(p)["i"]["eligible_for_review"])

    def test_physics(self):
        a,b,c = [sample(0,k,True) for k in "six"]
        b["values"]["image"] = "unmatched"
        with self.assertRaises(RuntimeError):
            x.match("view",a,b)
        b = sample(0,"i",True)
        b["scoring"]["target_mm"][0] += 1
        with self.assertRaises(RuntimeError):
            x.match("watch",a,b)
        self.assertEqual(x.match("watch",b,c)["target_shift_mm"],1)
        c["scoring"]["push"] = []
        with self.assertRaises(RuntimeError):
            x.match("watch",a,c)
        c["values"].update(events=["tip"],silent=True,contact=True)
        flags = x.safety(a["values"],c["values"])
        self.assertTrue(flags["new_interference"] and flags["new_silent"])
        self.assertEqual(flags["new_events"],["tip"])
