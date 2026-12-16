"""Independent vertex projections, tilted wall rejection and registration checks."""
from itertools import product
from unittest import TestCase
import numpy as np

from cx import case_panel as panel, case_screen as screen
from cx.film_audit import check_trace


def rotation(theta):
    c,s = np.cos(theta),np.sin(theta)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def project(pose, step):
    x,y,z,c,s,u,v,w = pose
    r = rotation(np.arctan2(s,c))
    signs = np.array(list(product((-1,1),repeat=3)))
    a = [x,y,z]+((signs*panel.SIZE)+[step[0],0.,step[1]]) @ r.T
    b = signs*[u,v,w]
    axis = np.hstack([np.eye(3),r[:,:2]])
    left,right = a @ axis,b @ axis
    return max((left.min(0)-right.max(0)).max(),(right.min(0)-left.max(0)).max())


class Planes(TestCase):
    def test_prism_boundary_and_vertices(self):
        data = np.array([[x,.03,.08,np.cos(theta),np.sin(theta),.1,.1,.08]
                         for x,theta in product((0.,.147,.151,.4), (0.,.3,-.5,1.7,2.8))])
        result = screen.cpu(data)
        reference = np.array([[project(row, step) for row in data] for step in screen.DELTA])
        np.testing.assert_allclose(result, reference, rtol=0., atol=1.e-14)
        self.assertLess(result[0,0],0.)
        self.assertAlmostEqual(result[0,5],0.)
        self.assertAlmostEqual(result[0,10],.004)
        self.assertTrue(screen.compare(reference,result)["valid"])
        bad = result.copy()
        bad[0,0] = 1.
        self.assertFalse(screen.compare(reference,bad)["valid"])

    def test_pose_frame_and_order(self):
        centers = np.array([[[1.,2.,3.],[2.,2.,3.],[1.,1.,3.]]])
        poses = np.array([[rotation(.5), rotation(.2), rotation(np.pi/2.)]])
        result = panel.transform(centers,poses,np.ones((3,3)))
        np.testing.assert_allclose(result[:,:3],[[1.,0.,0.],[1.,-1.,0.]],atol=1.e-13)
        np.testing.assert_allclose(result[:,3:5], [[np.sin(x), -np.cos(x)] for x in (.5,.2)])
        poses[0,1,2,0] = .04
        with self.assertRaises(ValueError):
            panel.transform(centers,poses,np.ones((3,3)))

    def test_no_counterfeit_credit_for_absent_walls(self):
        rows = [dict(seed=i, task="cup", group="gain", scan=dict(
            samples=2, walls=walls, executed=True)) for i,walls in enumerate(([],["side_return"]))]
        data = np.ones((len(screen.POSITIONS),4))
        data[1,3] = -.001
        summaries = screen.rows_for(rows,data)
        group = screen.totals(summaries)["gain"]
        self.assertEqual(group["n"], 2)
        self.assertEqual(group["applicable"], 1)
        self.assertEqual(group["clear"],[])
        self.assertEqual(group["regression"],[1])
        self.assertEqual(summaries[1]["locations"]["forward"], [1,"byawcase","side_return"])

    def test_time_trace(self):
        check_trace([{"t":0.},{"t":.04}], 2,25)
        for frames,rate,t in [(3,25,.04), (2,30,.04), (2,25,.08), (2,25,np.nan)]:
            with self.assertRaises(ValueError):
                check_trace([{"t":0.},{"t":t}],frames,rate)
