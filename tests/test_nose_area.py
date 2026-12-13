import unittest
import numpy as np

from robot.cycle import build
from robot.pad_shape import STRIP,solid,aliases
from scripts.nose_area import SHAPES,cases,reference


class NoseArea(unittest.TestCase):
    def test_equivalent(self):
        for c in reference()[:2]:
            _,m,_,xml,*_=build(c)
            _,other,_,alternate,*_=build(dict(c,strip_span=STRIP))
            self.assertEqual(xml,alternate)
            np.testing.assert_array_equal(m.body_inertia,other.body_inertia)

    def test_controls_and_bounds(self):
        controls=reference()
        self.assertEqual(len(list(cases())),48)
        for i,c in enumerate(cases()):
            l,w=SHAPES[i%3]
            self.assertEqual(c,dict(controls[i//3],cutback=l,strip_span=w))
        _,ref,*_=build(controls[0])
        for c in list(cases())[:3]:
            b,m,*_=build(c)
            length=c["cutback"]
            width=c["strip_span"]
            np.testing.assert_allclose(m.body_mass,ref.body_mass,rtol=0.,atol=1.e-13)
            points,faces=solid("round",width,True,length)
            self.assertEqual(len(faces),2*len(points)-4)
            np.testing.assert_allclose(np.ptp(points,axis=0),[length,.016,width],atol=1.e-11)
            ids=aliases(m)
            for label in ("al","ar","bl","br"):
                pad,strip,nose=(m.geom(label+k) for k in ("pad","strip","nose"))
                self.assertAlmostEqual(2.*pad.size[2],.104)
                self.assertAlmostEqual(2.*strip.size[2],width)
                self.assertAlmostEqual(2.*nose.size[1],width)
                self.assertEqual(ids[nose.id],pad.id)
                self.assertEqual(ids[strip.id],pad.id)
                self.assertAlmostEqual(pad.size[0]+pad.pos[0],strip.pos[0]-strip.size[0])
                self.assertAlmostEqual(nose.pos[0],strip.pos[0]+strip.size[0])
                self.assertAlmostEqual(nose.pos[0]+nose.size[0],b.d.offset+.029)

    def test_bad_width(self):
        for w in (.019,.104,.108):
            with self.assertRaises(ValueError):
                build(dict(reference()[0],strip_span=w))
        with self.assertRaises(ValueError):
            build(dict(reference()[0],shoe="round_pair",strip_span=.044))

    def test_shared_cloth_dimensions(self):
        from robot.fingers import tips,distance
        pose=np.array([0.,0.,0.,0.,0.,0.,1.])
        for length,width in SHAPES:
            t=tips(dict(gripper="stepped",cutback=length,strip_span=width))[0]
            v,_=solid("round",width,True,length)
            p=v[:,[1,2,0]]*[1.,-1.,-1.]
            np.testing.assert_allclose(distance(p,pose,t),0.,atol=1.e-9)
            witness=np.array([[0.,.5*width+.002,-.029],[0.,.5*width+.002,-.029+length]])
            np.testing.assert_allclose(distance(witness,pose,t),[.002,0.],atol=1.e-10)
        with self.assertRaises(ValueError):
            tips(dict(gripper="round",strip_span=.064))

    def test_audit_uses_actual_width(self):
        from scripts.face_bounds import bounds
        from robot.shoulder_depth import shoulder_range
        half=[8.,52.,29.]
        for mm in (64.,80.):
            c=dict(gripper="stepped",cutback=.014,strip_span=mm*.001,order=2,dt=.000125)
            y=mm*.5-1.
            tri=[[0.,y,-20.],[1.,y,-21.],[0.,y+.5,-20.]]
            p=shoulder_range(tri,half,mm*.5,14.,2)
            self.assertTrue(p["lower_mm"]>.99)
            hit=dict(tip=0,kind="stepped",half_mm=half,triangle_mm=tri,step=8,cross_ms=1.,faces=1,**p)
            clear=dict(tip=1,kind="stepped",faces=0)
            rows=bounds(dict(initial=c,events=["face_into_hand"],id="test",case=0,
                             metrics=dict(crossings=[hit,clear])))
            self.assertEqual([x["decision"] for x in rows],["inside","none"])
