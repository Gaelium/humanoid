"""Test scorer boundaries independently of mounted-camera rendering."""
import math
import unittest

import numpy as np

from cx import stereo_draw as draw,stereo_mount as mount


class Calibrate(unittest.TestCase):
    def test_three_pixel_border_includes_missing_estimates(self):
        z = np.ones((36,48))
        mug = np.zeros_like(z,bool)
        mug[5:31,10:38] = True
        z[5:31,24:] += .021
        z[9,16] = np.nan
        region,edge = mount.masks(z,mug)
        np.testing.assert_array_equal(region,mug)
        self.assertFalse(edge[9,16])
        self.assertTrue(edge[8,16])
        self.assertEqual(edge[15,9:14].tolist(),[False,True,True,True,False])
        self.assertEqual(edge[15,20:28].tolist(),[False,True,True,True,True,True,True,False])
        self.assertIsNone(mount.masks(z,np.zeros_like(mug)))

    def test_estimator_refusals_and_wrong_sign_do_not_pass(self):
        world = dict(item="mug",yaw=0.,x=.9,y=0.,z=.73,drive=.2,dims=[.09,.09,.1,.26],shape="variant")
        score = lambda theta:mount.outcome(world,dict(room=dict(world,yaw=theta),votes=99,seconds=.1))
        self.assertTrue(score(math.pi)["meets"])
        self.assertFalse(score(0.)["directed"])
        self.assertFalse(score(0.)["meets"])
        self.assertFalse(mount.outcome(world,dict(refused="stem_unknown",seconds=.1))["meets"])

    def test_marker_centers_reject_inverted_stereo_and_depth_drift(self):
        pair = draw.Pair(512,384,375.,375.,255.5,191.5,.063,.28,3.)
        image = np.zeros((384,512,3),np.uint8)
        depth = np.full(image.shape[:2],1.18125)
        for u,v in draw.GRID:
            image[v-5:v+6,u+5:u+16] = 255
        centers,error = draw.centroid(pair,image,depth,10)
        self.assertEqual(error,0.)
        np.testing.assert_array_equal(centers,np.array(draw.GRID)+[10,0])
        with self.assertRaises(RuntimeError):
            draw.centroid(pair,image,depth,-10)
        with self.assertRaises(RuntimeError):
            draw.centroid(pair,image,depth+.001,10)
