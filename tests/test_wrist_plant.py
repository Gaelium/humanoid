import unittest
from xml.etree import ElementTree as ET

import numpy as np

from robot.machine import AXES
from robot.pendulum import MODELS
from robot.stand import build
from robot.wrist_load import Plant
from scripts.wrist_inertia import trials,MATCH


class PairedServo(unittest.TestCase):
    def test_paired_inertia_and_loss(self):
        with self.assertRaises(ValueError):
            Plant("light",True)
        with self.assertRaises(ValueError):
            Plant("m1",.5)
        self.assertAlmostEqual(Plant("m1",False).passive(1,.12)[0],.15545417483333)
        self.assertAlmostEqual(Plant("m6",True).passive(0,.12)[1],.29813234046)

    def test_only_six_joint_impedances_change(self):
        allcases=list(trials())
        self.assertEqual([c["wrist_case"] for c in allcases],list(MATCH)*2)
        for c in allcases:
            control=dict(c)
            plant=control.pop("wrist_plant")
            b,m,_,xml,*_=build(c)
            _,reference,_,old,*_=build(control)
            fit=MODELS[plant["model"]]
            xml=ET.fromstring(xml)
            old=ET.fromstring(old)
            np.testing.assert_array_equal(m.actuator_gainprm,reference.actuator_gainprm)
            np.testing.assert_array_equal(m.actuator_biasprm,reference.actuator_biasprm)
            np.testing.assert_array_equal(m.actuator_forcerange,reference.actuator_forcerange)
            for hand in "ab":
                for j,r in enumerate((1.,5/3,1.),3):
                    name=hand+AXES[j]
                    i=m.joint(name).dofadr[0]
                    self.assertAlmostEqual(m.dof_armature[i],2*r*r*fit.inertia)
                    scale=reference.dof_frictionloss[i]/b.d.friction[j]
                    dry=2*r*fit.friction if plant["losses"] else b.d.friction[j]
                    viscous=2*r*r*fit.viscous if plant["losses"] else 0.
                    self.assertAlmostEqual(m.dof_frictionloss[i],scale*dry)
                    self.assertAlmostEqual(m.dof_damping[i],viscous)
                    for doc in (xml,old):
                        a=doc.find(f".//joint[@name='{name}']")
                        for key in ("armature","frictionloss","damping"):
                            a.attrib.pop(key,None)
            self.assertEqual(ET.tostring(old),ET.tostring(xml))
