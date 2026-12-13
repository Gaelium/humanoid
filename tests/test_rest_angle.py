import unittest
import numpy as np

from robot import textile,rest_angle as rest
from scripts.rest_trials import cases


def sample():
    x=textile.rectangle((3,4),(.24,.36)).vertices.reshape(3,4,3)
    x[:,:,2]=np.array([0.,.25,1.])[:,None]*np.array([.006,.012,-.005,-.003])
    return x


class RestAngle(unittest.TestCase):
    def test_sampling(self):
        a,b=list(cases(True)),list(cases())
        self.assertEqual((len(a),len(b)),(3,15))
        self.assertEqual(b[:3],b[-3:])
        self.assertEqual(b[:3],[dict(c,device="cuda:0") for c in a])
        self.assertEqual(len({str(r) for r in b}),12)

    def test_rest(self):
        sheet=textile.rectangle((9,13),(.24,.36))
        def test(frame,sign=1):
            return rest.rest(sheet,frame,(9,13),sign)[0]
        x=sample()
        a=test(x)
        self.assertGreater(np.linalg.norm(a),0.)
        np.testing.assert_array_equal(test(x,-1),-a)
        np.testing.assert_array_equal(test(x,0),np.zeros(len(a)))
        shift=np.array([1.,-2.,3.])
        rot=np.array([[0.,0.,-1.],[1.,0.,0.],[0.,-1.,0.]])
        np.testing.assert_allclose(test(x@rot+shift),a,atol=1.e-12)
        x[:,:,2]=0.
        np.testing.assert_allclose(test(x),0.,atol=1.e-12)
        self.assertRaises(ValueError,test,x,2)
        self.assertRaises(ValueError,test,np.zeros_like(x))
        self.assertRaises(ValueError,test,x[None])
        x[1,:,2]=1.
        self.assertRaises(ValueError,test,x)
