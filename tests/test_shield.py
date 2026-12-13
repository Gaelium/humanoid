from collections import Counter
from unittest import TestCase
import xml.etree.ElementTree as et

import mujoco as mj
import numpy as np

from hardware.cad import relief_check
from robot import cad_load,cycle,rim,shield
from robot.ledger import ROOT
from scripts import shield_trials
from tests import test_cad_load


class Shield(TestCase):
    def test_cases(self):
        self.assertEqual((ROOT/"robot/relief_data.py").read_text(),relief_check.source())
        z=list(shield_trials.cases())
        self.assertEqual(len(z),72)
        self.assertEqual(Counter(c["shield"] for c in z),dict(split=12,profile=12,fitted=48))
        self.assertEqual(Counter(round(1./c["dt"]) for c in z),{4000:24,8000:24,16000:24})
        with self.assertRaises(ValueError):
            shield.validate(dict(z[0],cover_probe=True))
        with self.assertRaises(ValueError):
            shield.validate(dict(z[0],build_mass="wrap"))

    def test_mass_and_bounds(self):
        # Full inertias survive MJCF diagonalization including products of inertia.
        for level in ("guard","margin"):
            c=dict(next(shield_trials.cases()),build_mass=level)
            d={k:v for k,v in c.items() if k!="shield"}
            m0=cycle.build(d)[1]
            for name in ("split","profile","fitted"):
                b,m,v,xml,*_=cycle.build(dict(c,shield=name))
                for tag in "ab":
                    rear=m.geom("bguide" if tag=="b" else "acarrier")
                    front=m.geom(tag+"front")
                    self.assertEqual(front.bodyid[0],rear.bodyid[0])
                    for geom,x0,x1,h in ((rear,.0872,.1084,.0264),(front,.1084,.1214,.0238)):
                        np.testing.assert_allclose([geom.pos[0]-geom.size[0],geom.pos[0]+geom.size[0],
                                                    geom.size[1],geom.size[2]],
                                                   [x0,x1,.082,.026 if name=="split" else h])
                        self.assertGreater(geom.contype[0],0)
                if name!="fitted":
                    for key in ("body_mass","body_inertia","body_ipos","body_iquat"):
                        np.testing.assert_array_equal(getattr(m,key),getattr(m0,key))
                    continue
                for tag in "ab":
                    for j,key in enumerate("lr"):
                        components=[shield.component(f"slide{j}")]
                        if level=="margin":
                            components.append(cad_load.box(10.,[124.,8.-16.*j,0.],[8.,6.,15.]))
                        test_cad_load.BuildMass.validate(self,m,tag+key+"finger",cad_load.combine(components))
                    palm=m.geom(tag+"palm")
                    g=float(et.fromstring(xml).find(f".//geom[@name='{palm.name}']").get("mass"))
                    hand,drive=cad_load.stationary(level,g/.365)
                    drive[0]=shield.component("fixed")
                    if tag=="b":
                        test_cad_load.BuildMass.validate(self,m,"bsled",cad_load.combine(drive))
                    test_cad_load.BuildMass.validate(self,m,tag+"wrist",
                                                     cad_load.combine(hand if tag=="b" else hand+drive))

    def test_each_panel_reacts(self):
        c=next(shield_trials.cases())
        b,m,v,*_=cycle.build(c)
        key=m.geom("ceramic").id
        ids=[m.geom(s).id for s in ("bguide","bfront","acarrier","afront")]
        # Isolate one plate and four panels for artificial negative-clearance tests only.
        others=~np.isin(np.arange(m.ngeom),[key,*ids])
        m.geom_contype[others]=m.geom_conaffinity[others]=0
        for i in ids:
            name=m.geom(i).name
            geo=v.geom(i)
            p=v.joint("plate").qpos
            dx=.034 if name.endswith("front") else 0.
            px=dx+m.geom(i).size[0] if dx else 0.
            mj.mju_mat2Quat(p[3:],geo.xmat)
            for gap in (-.00025,.00208):
                z=m.geom(i).size[2]+np.sqrt((c["radius"]+gap)**2-dx*dx)
                p[:3]=geo.xpos+geo.xmat.reshape(3,3)@[px,.066,-z]
                mj.mj_forward(m,v)
                w=np.zeros(6)
                force=0.
                for j,pair in enumerate(v.contact.geom):
                    if key in pair:
                        self.assertIn(i,pair)
                        mj.mj_contactForce(m,v,j,w)
                        force+=w[0]
                self.assertEqual(force>0.,gap<0.)
                if name.startswith("a"):
                    continue
                log={}
                patch=rim.Patch(m,v,key,log)
                patch.guard()
                patch.watch(0.,.001)
                self.assertAlmostEqual(log["contact_N"],force,places=6)
                bound=patch.measure(.001,.001)
                sweep=shield.Sweep(m,v,key,1)
                sweep.record(.001)
                a=sweep.result()
                self.assertEqual(a["upper_part"],"front" if dx else "rear")
                self.assertLessEqual(bound,gap+1.e-8)
                self.assertAlmostEqual(a["upper_mm"],1000*max(gap,0.),delta=.0101)
                self.assertIn("gap_margin",a["outer"]["events"])
                if gap>0.:
                    self.assertGreater(a["lower_mm"],2.)
