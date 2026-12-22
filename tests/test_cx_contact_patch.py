from unittest import TestCase

import numpy as np

from cx import contact_patch as patch


class PatchTest(TestCase):
    def test_contained_edge_only_and_empty(self):
        a = np.array([[1.,1.,.052]]*4)
        b = np.array([[.6,.4,.020],[2.,2.,1.],[1.,1.,.043],[.2,.3,.1]])
        t = np.array([[.1,.2,-.01],[0.,0.,0.],[1.8,0.,.075],[0.,0.,.26]])
        rot = np.array([np.eye(3)]*4)
        bounds,exists = patch.planes(a,b,t,rot)
        np.testing.assert_allclose(bounds,[[-.03,.01],[-.052,.052],[.032,.052],[0.,0.]],atol=1.e-12)
        np.testing.assert_array_equal(exists,[1,1,1,0])
        w = patch.widths(bounds,np.array([0,0,0,1]))
        np.testing.assert_allclose(w[:,0],[.04,.104,.020,0.],atol=1.e-12)
        np.testing.assert_allclose(w[:,2],[.034,.048,0.,0.],atol=1.e-12)

    def test_rotated_plane_and_contact_edge(self):
        theta = .37
        s,c = np.sin(theta),np.cos(theta)
        a = np.array([[.05,.06,.052]]*2)
        b = np.array([[.01,.02,.005]]*2)
        t = np.array([[0.,0.,0.],[.06,0.,0.]])
        rot = np.array([[[c,0.,s],[0.,1.,0.],[-s,0.,c]],np.eye(3)])
        limits,exists = patch.planes(a,b,t,rot)
        extent = s*.01+c*.005
        np.testing.assert_allclose(limits,[[-extent,extent],[-.005,.005]],atol=1.e-13)
        self.assertTrue(exists.all())

    def test_controller_frame_counts(self):
        a = np.zeros((4,2,3),bool)
        a[:2,:,0] = True
        b = np.zeros_like(a)
        b[1:3,:,2] = True
        self.assertEqual(patch.changes(a,b),dict(original=2,opposed=2,lost=1,
            gained=1,first_loss=0,only_round=2))

    def test_rows_per_jaw(self):
        labels = np.array([[j,23,edge,0,5] for j in range(8) for edge in range(2)])
        data = dict(opposed=np.array([[i,23] for i in range(8)]),keys=labels,native=np.ones((16,4),bool))
        width = np.full((16,4),.02)
        width[5,2]=0.
        a = patch.summary(width,data)
        self.assertEqual(a[2]["missing"],1)
        self.assertEqual(a[2]["observations"][2]["no_box"],1)
        self.assertEqual(a[0]["observations"][2]["least_mm"],20.)
