import unittest
import numpy as np

from robot import cad_load,counter,sink,stand
from robot.ledger import canonical
from scripts import guard_house as trials


class HouseGuard(unittest.TestCase):
    def test_coverage(self):
        unique=0
        bases=trials.controls()
        for (n,config),size in zip(trials.settings(),trials.SIZES,strict=True):
            runs=config["cases"]
            self.assertEqual(len(runs),size)
            self.assertEqual(len(set(map(canonical,runs))),size)
            old=bases[trials.INPUTS[n]]
            grid=old+trials.complete(old)
            unique+=len(grid)
            for c in grid:
                self.assertIn(dict(c,dt=.000125),grid)
                self.assertIn(dict(c,dt=.00025),grid)
            self.assertEqual(grid,[{k:v for k,v in c.items() if k!="build_mass"}
                                   for c in runs if c.get("build_mass")=="guard"])
        self.assertEqual(unique,231)

    def test_compile(self):
        models={"counter":counter,"stand":stand,"sink":sink}
        tested=set()
        for old in trials.controls().values():
            for c in old:
                k=(c["model"],c.get("tool"),bool(c.get("marked_diameter")))
                if k in tested:
                    continue
                tested.add(k)
                build=models[k[0]].build
                prior=build(c)[1]
                for name in trials.BUILD:
                    m=build(dict(c,build_mass=name))[1]
                    for field in ("actuator_gainprm","actuator_biasprm","dof_frictionloss","jnt_range",
                                  "geom_friction","geom_conaffinity","geom_contype"):
                        np.testing.assert_array_equal(getattr(m,field),getattr(prior,field))
                    self.assertEqual(m.ngeom,prior.ngeom)
                    for field in ("geom_pos","geom_size"):
                        diff=np.flatnonzero(np.any(getattr(m,field)!=getattr(prior,field),axis=1))
                        self.assertEqual({m.geom(int(i)).name for i in diff},
                                         set() if name=="assembly" else {"acarrier","bguide"})
                    for tag in "ab":
                        if name!="assembly":
                            geom=m.geom("acarrier" if tag=="a" else "bguide")
                            np.testing.assert_allclose(1000*np.array([geom.pos-geom.size,geom.pos+geom.size]),cad_load.BOUND)
                        for j,x in enumerate("lr"):
                            body=m.body(tag+x+"finger")
                            self.assertAlmostEqual(body.mass[0]*1000,cad_load.moving(name,j)[0],places=6)
        self.assertEqual({k[0] for k in tested},set(models))
