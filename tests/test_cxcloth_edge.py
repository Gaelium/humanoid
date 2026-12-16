"""Check first onset with a separate scalar root search."""
import math
from unittest import TestCase
import numpy as np
from cxcloth import edge


def scalar(aim, press, angle, xerr, bias):
    t = math.radians(angle)
    u,v = math.cos(t),math.sin(t)
    x = aim+xerr
    z = 9.6+29.-press-27.*u-7.+bias
    def at(h):
        return x-u*h,z-v*h
    def out(h):
        a,b = at(h)
        return math.hypot(min(0.,a),b)
    def start(condition):
        if condition(20.):
            return 20.
        candidates = np.linspace(20.,2.,361)
        for h in candidates[1:]:
            if condition(h):
                lo,hi=h,h+.05
                for _ in range(54):
                    mid=.5*(lo+hi)
                    if condition(mid):
                        lo=mid
                    else:
                        hi=mid
                return lo
        return -1.
    first=start(lambda h:out(h)<=4.)
    a,b=at(first)
    if (not 2.+edge.EPS<first<20.-edge.EPS or at(20.)[1]<=edge.EPS or
            a>=-edge.EPS or b<=edge.EPS or -.78*a-b<=edge.EPS):
        return 0
    if at(20.)[1]<=.65+edge.EPS:
        return 1
    second=start(lambda h:z+v*h<=4.)
    late=min(first,second)
    if late<4.+edge.EPS or out(late)>4.+edge.EPS:
        return 2
    return 3+int(abs(first-second)<=2.-edge.EPS)


class Edge(TestCase):
    def test_independent_onset(self):
        rows=[(1.,.85,0.),(5.5,1.1,0.),(11.,1.9,0.),(11.,1.9,3.5),(11.,1.9,5.),(10.,2.,7.)]
        rows.extend(np.random.default_rng(1213).uniform([1.,.85,0.],[12.,2.,7.],(64,3)))
        table=np.array([[a,c,t,math.cos(math.radians(t)),math.sin(math.radians(t))] for a,c,t in rows])
        found,leads=edge.vector(table)
        expected=np.array([[scalar(a,c,t,x,z) for x,z in edge.ERR] for a,c,t in rows])
        np.testing.assert_array_equal(found,expected)
        self.assertTrue(np.all(leads[found>=3]>=0.))
        self.assertFalse(found[0].any())
        self.assertTrue(np.any(found>=3))

    def test_nested_summary(self):
        controls=np.array([[1.,.85,0.,1.,0.],[11.,1.9,0.,1.,0.],[11.,1.9,3.5,1.,0.],[11.,1.9,5.,1.,0.]])
        a=np.zeros((4,9),np.int32)
        a[2]=4
        a[3,:6]=4
        d=edge.report(controls,a,np.zeros_like(a,float))
        self.assertEqual(d["eligible"],1)
        self.assertEqual(d["best"]["tilt_deg"],3.5)
        self.assertEqual(d["robust"],[1]*4)
        self.assertEqual(d["nominal"],[2]*4)
