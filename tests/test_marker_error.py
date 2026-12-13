import unittest
import numpy as np
from robot.marker_error import components,analyze,shifts


class Residual(unittest.TestCase):
    def test_bias_amplitude_and_covariance(self):
        x=np.array([[-1.,-1.,-1.],[1.,1.,1.]])
        y=x*np.array([1.,3.,-1.])+np.array([4.,0.,0.])
        np.testing.assert_allclose(components(x,y),np.diag([16.,4.,4.]))

    def test_positive_prediction_lag(self):
        x=np.random.default_rng(16).normal(size=(541,10,3))
        r=shifts(x,np.roll(x,5,axis=0)+.3)
        self.assertEqual(r["shift_frames"],5)
        self.assertEqual(r["interior_frames"],493)
        self.assertLess(r["best_mm"],1.e-12)

    def test_support_frame_and_row_weights(self):
        u=np.zeros((601,3,4,3))
        u[:,:,:,0]=np.arange(4)*.1
        u[:,:,:,2]=np.arange(3)[:,None]*-.1
        p=u.reshape((601,12,3))[1:].copy()
        p[:,8:,2]+=.04
        p[:,0,0]+=.001
        result=analyze(u,p,[.2,.3],np.sqrt(.4*40**2))
        np.testing.assert_allclose(result["mse_mm2"],[640.,0.,0.],atol=1.e-10)
        np.testing.assert_allclose(result["by_row_mm2"][2],[1600.,0.,0.],atol=1.e-10)
        for d in result["chords"]:
            self.assertLess(max(abs(x) for x in d.values()),1.e-12)
        r=np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])
        shift=np.random.default_rng(3).normal(size=(601,1,3))
        moved=analyze(u@r+shift[:,None],p@r+shift[1:],[.2,.3],np.sqrt(640.))
        np.testing.assert_allclose(moved["by_axis_mm2"],result["by_axis_mm2"],atol=1.e-10)
        self.assertRaises(ArithmeticError,analyze,u,p,[.2,.3],1.)
