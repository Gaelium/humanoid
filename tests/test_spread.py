import unittest
import numpy as np
from robot.fingers import fabric,tips
from robot.spread import request,check,PREP,times,duration,Spreading,widths
from robot.loose import start
from scripts.spread_trials import inputs,settings


class SpreadTests(unittest.TestCase):
    def test_additional_wait_preserves_all_target_frames(self):
        from scripts.settle_trials import cases
        from scripts.face_trials import cases as controls
        from robot.spread import preparation
        starts=list(controls())
        self.assertEqual(len(list(cases())),8)
        for trial in cases():
            c=starts[trial["face_case"]]
            self.assertAlmostEqual(duration(trial)-duration(c),1.)
            self.assertAlmostEqual(preparation(trial)-preparation(c),1.)
            t=np.arange(0.,duration(c),.005)
            np.testing.assert_allclose(request(c,t),request(trial,t+1.),rtol=0.,atol=1.e-12)
            np.testing.assert_array_equal(request(trial,0.),request(trial,3.))
        with self.assertRaises(ValueError):
            preparation(dict(drop_wait=-1.))

    def test_drop_and_motion(self):
        cases=list(inputs())
        self.assertEqual(len(cases),12)
        for r in cases[:6]:
            c=settings()|r
            self.assertTrue(check(c)["feasible"])
            x=times(c)
            t=[0.,2.,PREP,PREP+3.05,PREP+x["crest"],PREP+x["down"],duration(c)]
            q=request(c,t)
            np.testing.assert_allclose(q[0],q[1])
            self.assertGreater((q[1,:,2]-tips(c)[0].support[2]).min(),.12)
            np.testing.assert_allclose(q[4,:,1],[c["end_span"]]*2+[-c["end_span"]]*2)
            np.testing.assert_allclose(q[:,0:2,0].mean(axis=1),[-.119]*3+[-.063]*2+[-.119,-.137])
            np.testing.assert_allclose(q[2],request(c,PREP))
            if c.get("hover"):
                np.testing.assert_allclose(q[2],q[0])

    def test_coverage_and_gain_are_independent(self):
        c=settings()|list(inputs())[2]
        sheet,flat,_=fabric(c)
        x=start(sheet,c)
        a=Spreading(c,sheet,flat,x)
        a.drop=dict(coverage=.80,height_mm=18.,hem_span_mm=210.,end_speed95_m_s=0.,raster=0.)
        m=dict(projection=.92,drop_contact_N=0.)
        tests=[]
        a.finish(flat,m,tests)
        self.assertEqual([k for k,bad in tests if bad],["gain"])
        np.testing.assert_allclose(m["corners_mm"],[320.,320.])
        self.assertLess(widths(x,33).max(),200.)
        self.assertLess(a.initial,.05)

    def test_reject_spurious_spread(self):
        c=settings()|list(inputs())[2]
        sheet,x,_=fabric(c)
        a=Spreading(c,sheet,x,start(sheet,c))
        a.drop=dict(coverage=.96,height_mm=2.,hem_span_mm=312.,end_speed95_m_s=.16,raster=.02)
        m=dict(projection=.78,drop_contact_N=.5)
        tests=[]
        a.finish(x,m,tests)
        self.assertEqual({k for k,bad in tests if bad},{"input","early_touch","covered","gain"})
        self.assertEqual(len(m["start_flags"]),5)
