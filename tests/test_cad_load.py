import unittest
import numpy as np
import mujoco as mj
from robot import cad_load,cycle
from hardware.cad.pad_check import check
from hardware.cad.pad_source import source
from robot.ledger import ROOT
from scripts.load_profile import cases


class BuildMass(unittest.TestCase):
    def test_cad_source(self):
        self.assertEqual((ROOT/"robot/pad_data.py").read_text(),source())
        data=check()["concepts"]
        for name,a in data.items():
            self.assertAlmostEqual(a["bodies"]["tip0"]["g"],65.)
            self.assertLess(a["bodies"]["slide0"]["g"],a["bodies"]["slide1"]["g"])
            self.assertAlmostEqual(sum(x["mass_g"] for x in a["poses"][0]["parts"].values()),122.,places=4)

    def validate(self,m,name,metric):
        g,r,t=metric
        b=m.body(name)
        rot=np.zeros(9)
        mj.mju_quat2Mat(rot,b.iquat)
        a=rot.reshape(3,3)
        measured=a@np.diag(b.inertia)@a.T*1.e9
        self.assertAlmostEqual(b.mass[0]*1000,g,places=6)
        np.testing.assert_allclose(b.ipos*1000,r,atol=1.e-7)
        self.assertLess(np.linalg.norm(measured-t)/np.linalg.norm(t),1.e-5)

    def test_tensors_and_fixed_draw(self):
        z=list(cases())
        self.assertEqual(len(z),80)
        control=dict(z[0])
        control.pop("build_mass")
        old=cycle.build(control)[1]
        for c in z[:5]:
            key=c["build_mass"]
            m=cycle.build(c)[1]
            for field in ("actuator_gainprm","actuator_biasprm","dof_frictionloss","jnt_range","geom_friction"):
                np.testing.assert_array_equal(getattr(m,field),getattr(old,field))
            for tag in "ab":
                for j,l in enumerate("lr"):
                    self.validate(m,tag+l+"finger",cad_load.moving(key,j))
                if key not in ("wrap","solid"):
                    ratio=old.body(tag+"wrist").mass[0]-(.115 if tag=="a" else 0.)
                    palm,carrier=cad_load.stationary(key,ratio/.365)
                    if tag=="b":
                        self.validate(m,"bsled",cad_load.combine(carrier))
                    self.validate(m,tag+"wrist",cad_load.combine(palm if tag=="b" else palm+carrier))
                if key in ("guard","margin"):
                    geom=m.geom("acarrier" if tag=="a" else "bguide")
                    np.testing.assert_allclose(np.array([geom.pos-geom.size,geom.pos+geom.size])*1000,cad_load.BOUND)
            self.assertEqual(m.ngeom,old.ngeom)
            for k in ("geom_pos","geom_size"):
                delta=np.where(np.any(getattr(m,k)!=getattr(old,k),axis=1))[0]
                diff={m.geom(int(i)).name for i in delta}
                self.assertEqual(diff,{"acarrier","bguide"} if key in ("guard","margin") else set())

    def test_invalid(self):
        c=next(cases())
        for edit in (dict(shoe="round"),dict(cutback=.010),dict(strip_span=.044),dict(build_mass="other"),
                     dict(series=dict(c["series"],face=1.)),dict(design="packed"),dict(center_guides={})):
            self.assertRaises(ValueError,cad_load.validate,dict(c,**edit))
