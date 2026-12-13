from types import SimpleNamespace
import unittest

import numpy as np
from robot import home_room,home_transfer,work_pad
from scripts.wipe_trials import wipe


class Compliance(unittest.TestCase):
    def test_physical_pairs(self):
        c,f,g=wipe()["cases"][:3]
        for x in c:
            self.assertEqual(c[x],f[x])
        models=[]
        commands=[]
        for q in (c,f,g):
            z,p,i=home_transfer.commands(q)
            _,m,v,_,_=home_room.build(z,p)
            models.append((m,v))
            commands.append(p)
            mass=m.body_mass[m.body_rootid==m.body("article").id]
            self.assertAlmostEqual(mass.sum(),z["room"]["dims"][3])
        self.assertEqual(models[1][0].nv,models[0][0].nv+9)
        np.testing.assert_array_equal(commands[0].path.values,commands[1].path.values)
        for j in range(9):
            self.assertAlmostEqual(models[1][0].joint(f"soft{j}").stiffness[0],2200./9.)
        z=commands[0].names.index("Press")+1
        self.assertAlmostEqual(commands[2].path.values[z,3]-commands[0].path.values[z,3],-.0012)

    def test_audit_without_bridging(self):
        task=SimpleNamespace(support={3},object={7},m=None,v=None,plan=SimpleNamespace(c={}),
                             first_arm="a",pad=[{9,10}],handle={7})
        b=work_pad.Band(task,.00025)
        b.loads=[0.,2.,3.,32.,33.,3.,3.]
        b.held=[True]*len(b.loads)
        b.path=np.arange(len(b.loads))*.001
        x=b.audit()
        self.assertAlmostEqual(x["in_band"],4/7)
        self.assertAlmostEqual(x["within_mm"],2.)
        self.assertAlmostEqual(x["total_mm"],6.)
        self.assertAlmostEqual(x["high_ms"],.5)
        self.assertAlmostEqual(x["longest_lost_ms"],.5)
        b.held[-1]=False
        self.assertAlmostEqual(b.audit()["within_mm"],1.)
