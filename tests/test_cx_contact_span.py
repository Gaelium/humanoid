from unittest import TestCase

import mujoco as mj
import numpy as np

from cx import contact_span as study


def point(tick,side,z,part="pad",dist=-.1):
    return dict(tick=tick,side=side,part=part,distance_mm=dist,z_mm=z)


class SpanTest(TestCase):
    def test_band_and_boundary(self):
        points = [point(1,"al",32.),point(1,"ar",21.),point(2,"al",-33.),point(2,"ar",-20.)]
        r = study.check_profile(points,(64,48))
        self.assertEqual((r["inside"],r["outside"],r["uncertain"]),(2,1,1))
        self.assertEqual((r["opposed"],r["loss"],r["at_risk"]),(2,1,2))
        self.assertEqual((r["first_risk"],r["first_loss"]),(1,2))
        self.assertEqual(study.band(-5.,.1),study.band(5.,-.1))
        with self.assertRaises(RuntimeError):
            study.band(float("nan"),-.01)

    def test_each_side_and_both_tips(self):
        points = [point(1,"al",30.,"strip"),point(1,"br",9.),
                  point(2,"al",28.,"nose"),point(2,"ar",28.,"strip",.02),
                  point(2,"al",11.),point(2,"bl",11.),point(2,"br",12.)]
        report = study.summary(points)
        self.assertEqual(report["positive_gap"],1)
        self.assertEqual(report["profiles"]["64/48"]["opposed"],1)
        self.assertEqual(report["profiles"]["64/48"]["loss"],1)
        self.assertEqual(report["profiles"]["64/64"]["loss"],0)
        self.assertAlmostEqual(report["witness"]["strip"]["half_mm"],30.050001)
        self.assertEqual(study.summary([])["contacts"],0)

    def test_static_native_and_independent_projection(self):
        parts = []
        for n,s in enumerate(("al","ar","bl","br")):
            parts.append(f'<body pos="{n} 0 0"><joint type="slide" axis="0 1 0"/>'
                         f'<geom type="box" name="{s}pad" size=".022 .008 .052"/>'
                         f'<geom type="box" name="{s}strip" pos=".028 -.006 0" size=".006 .002 .032"/>'
                         f'<geom type="cylinder" name="{s}nose" pos=".034 -.006 0" size=".002 .032"/>'
                         '</body>')
        xml = ('<mujoco><worldbody>'+''.join(parts)+
               '<body pos="0 .017 .034"><freejoint name="object"/>'
               '<geom type="sphere" size=".01"/></body></worldbody></mujoco>')
        m = mj.MjModel.from_xml_string(xml)
        poses = m.qpos0[None,:].copy()
        points,checks = study.observe(m,poses)
        self.assertEqual(len(points),1)
        self.assertAlmostEqual(points[0]["z_mm"],34.)
        self.assertAlmostEqual(points[0]["distance_mm"],-1.)
        self.assertEqual(points[0]["side"],"al")
        self.assertLess(checks["projection_error_m"],1.e-9)
        np.testing.assert_array_equal(poses[0],m.qpos0)
        m.geom_size[m.geom("alnose").id,1] = .024
        with self.assertRaises(RuntimeError):
            study.observe(m,poses)
