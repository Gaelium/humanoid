from copy import deepcopy
import json
from unittest import TestCase

from cxcloth import transfer_table as table
from cxcloth.transfer_view import title
from cx import film_audit, garment_guard


class PatternLedger(TestCase):
    def test_film_is_only_a_replay_of_a_scored_full_garment(self):
        data = json.loads(table.read(table.FOLDER,"cxcloth15_setup.json"))
        nonce = "0"*32
        for k in table.ORDER:
            job = "cloth-view-"+k+"-full"
            self.assertEqual(garment_guard.select([job]),("view",[k]))
            self.assertEqual(film_audit.registration(k+"-full-"+nonce),"cxcloth15")
            row = dict(cell=data["records"][k],phase="full",outcome="fail",events=["lift"])
            self.assertIn("sock",title(k,row))
            self.assertRaises(ValueError,title,k,dict(row,outcome="pass"))
            self.assertRaises(ValueError,title,k,dict(row,phase="grip"))
            self.assertRaises(ValueError,garment_guard.select,[job+"-resume"])
            self.assertRaises(ValueError,film_audit.registration,k+"-grip-"+nonce)
        self.assertEqual(film_audit.registration("stagger8-grip-"+nonce),"cxcloth09")
        self.assertRaises(ValueError,film_audit.registration,"short3-full-"+nonce)

    def test_fixed_inputs_and_no_substitutions(self):
        data = json.loads(table.read(table.FOLDER,"cxcloth15_setup.json"))
        table.fixed(data)
        for change in (dict(initial_mesh_sha256="other"),dict(pattern=data["records"]["long1"]["pattern"]),
                       dict(inputs=data["records"]["short0"]["inputs"])):
            wrong = deepcopy(data)
            wrong["records"]["short1"].update(change)
            with self.assertRaises(ValueError):
                table.fixed(wrong)

    def test_only_new_success_on_both_shapes_can_advance(self):
        def score(bits):
            rows = {k:dict(outcome="pass" if n else "fail") for k,n in zip(table.ORDER,bits)}
            return table.decision(rows)
        for n in range(16):
            bits = tuple((n>>j)&1 for j in range(4))
            self.assertEqual(score(bits)["advance"],bits in ((0,1,1,0),(0,1,1,1),(1,1,1,0)))
        with self.assertRaises(ValueError):
            score([0,1,1])
        self.assertEqual(score([0,1,0,1])["losses"],["long"])

    def test_count_suspensions_and_stopped_trials(self):
        m = dict(paced=True,light=True,elapsed_s=200,rest_s=174,peak_cpu_C=94,peak_gpu_C=55,
                 peak_activity_pct=51,peak_worker_MiB=166,min_free_MiB=7200,max_interval_ms=76,
                 observed_worker_samples=100,exit=-9)
        row = dict(cell="short0",stage="grip",restored=0,utc="a",run="ab",device=m)
        last = dict(row,restored=282,run="cd",utc="b",device=dict(m,exit=0,peak_cpu_C=65))
        expected = dict(run="cd",progress=dict(restored=282))
        result = table.work([row,last],"short0","grip",expected)
        self.assertEqual((result["launches"],result["elapsed_s"],result["peak_cpu_C"]),(2,400,94))
        for early in (dict(restored=82),dict(device=dict(m,exit=0)),dict(utc="z")):
            with self.assertRaises(ValueError):
                table.work([dict(row,**early),last],"short0","grip",expected)

    def test_cannot_substitute_nominal_grip(self):
        base = json.loads(table.read(table.FOLDER,"cxcloth15_setup.json"))
        raw = table.read(table.FOLDER,"cxcloth09_both8_grip.json")
        with self.assertRaises(ValueError):
            table.check(base,"long1","grip",raw,{},[])
