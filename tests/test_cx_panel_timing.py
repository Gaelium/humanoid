from unittest import TestCase

import numpy as np

from cx import panel_timing as timer, skew


def inputs():
    # Signed y coordinate along a tilted world panel's local x axis.
    d = dict(panel=np.array([0]),capsule=np.array([2]),first=np.array([1]),second=np.array([0]),
             links=np.array([0,3,5]),size=np.array([[.02,.2,.3],[.01,.01,.01],[.005,.04,0.]]),
             q=np.array([[.08],[.09],[.09],[.07]]))
    pose = d["pose"] = np.zeros((4,3,4,3))
    pose[:,:,1:] = np.eye(3)
    r = np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])
    pose[:,0,1:] = r
    pose[:,1:,0,1] = d["q"]
    return d


class ProjectionTest(TestCase):
    def test_axes_and_capsule(self):
        d = inputs()
        (p,a),(u,b) = timer.pairs(d)
        self.assertEqual((p[0],a[0],u[0],b[0]),(0,1,0,2))
        np.testing.assert_allclose(timer.faces(d,p,a,False),np.array([[.05],[.06],[.04]]))
        np.testing.assert_allclose(timer.faces(d,u,b,True),np.array([[.055],[.065],[.045]]))
        d["pose"][:,2,1:] = np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
        np.testing.assert_allclose(timer.faces(d,u,b,True),np.array([[.015],[.025],[.005]]))

    def test_cannot_switch_sides(self):
        d = inputs()
        d["pose"][1,1,0,1] *= -1.
        (p,a),_ = timer.pairs(d)
        self.assertTrue(np.all(timer.faces(d,p,a,False)[:2]<0.))

    def test_stationary_and_orthogonal_required(self):
        for index in ((1,0,0,0),(slice(None),0,2,0)):
            d = inputs()
            d["pose"][index] += .00001
            with self.assertRaises(RuntimeError):
                timer.pairs(d)
        d = inputs()
        d["first"][0] = 0
        with self.assertRaises(RuntimeError):
            timer.pairs(d)

    def test_finite_and_held_boundaries(self):
        d = inputs()
        self.assertEqual(timer.MS,(0,1,2,5,10,20))
        nominal = [np.array([[.01],[.01],[-.01]])]*2
        results = timer.reference(d,nominal,[np.ones((1,1))]*2,np.zeros(1))
        a = results[0]
        expected = np.array([.05-skew.EPS,.06-skew.EPS,-.01])
        np.testing.assert_allclose(a[0].ravel(),expected)
        np.testing.assert_allclose(a[3].ravel(),expected-[.005,.01,.01])
        np.testing.assert_allclose(a[-1].ravel(),expected-.04)

    def test_window_encloses_delays(self):
        q = np.random.default_rng(406).normal(size=(8,3))
        delta = np.abs(np.diff(q,axis=0))
        for ms in timer.MS:
            limit = ms/10.
            window = timer.window(delta,(ms+9)//10)
            for i in range(len(delta)):
                x = np.linspace(i-(limit if i==0 else 0.),i+1+(limit if i==6 else 0.),13)
                for j in range(3):
                    value = np.interp(x,np.arange(8),q[:,j])
                    for dt in np.linspace(-limit,limit,9):
                        shifted = np.interp(x+dt,np.arange(8),q[:,j])
                        self.assertLessEqual(np.max(np.abs(shifted-value)),window[i,j]*limit+1.e-13)
