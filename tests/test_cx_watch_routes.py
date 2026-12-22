import unittest

import numpy as np

from cx import watch_routes as routes


class RecordedCommit(unittest.TestCase):
    def setUp(self):
        self.room = dict(x=.5,drive=.25,y=.125,z=.7,yaw=.1,dims=[.08,.08,.11,.23],
                         observed_sides=[dict(sign=1)])
        self.first = dict(what="look",why="first",seen=True,t=0.,place=routes.position(self.room))

    @staticmethod
    def moved(a,b,params):
        dx = abs(a["x"]-b["x"])
        return (["xy"] if dx > params else []),dict(xy_mm=1000.*dx)

    def test_use_only_first_commit_and_keep_unseen_separate(self):
        log = [self.first,dict(what="plan")]
        self.assertEqual(routes.response(self.room,log,self.moved,.01)[0],"no_commit")
        log.append(dict(what="look",why="commit",seen=False,place=None))
        log.append(self.first)
        self.assertEqual(routes.response(self.room,log,self.moved,.01),("unseen",None,[]))

    def test_revise_only_measured_position_and_heading_on_a_move(self):
        p = [.78125,.125,.701,.2]
        log = [self.first,dict(what="look",why="commit",seen=True,place=p),
               dict(what="compare",moved=["xy"],xy_mm=31.25)]
        status,view,reason = routes.response(self.room,log,self.moved,.01)
        self.assertEqual((status,reason),("replan",["xy"]))
        self.assertEqual(routes.position(view),p)
        for k in ("drive","dims","observed_sides"):
            self.assertEqual(view[k],self.room[k])
        self.assertEqual(self.room["x"],.5)
        with self.assertRaises(RuntimeError):
            routes.response(self.room,log,self.moved,.05)
        log[2]["moved"] = []
        self.assertEqual(routes.response(self.room,log,self.moved,.05),("keep",None,[]))
        with self.assertRaises(RuntimeError):
            routes.update(self.room,[1.,2.,3.,np.nan])

    def test_reject_parent_loops_and_invalid_joints_before_cuda(self):
        z = np.zeros
        data = dict(links=np.array([0,1],np.int32),body=np.array([[0,-1,0],[0,0,1]],np.int32),
                    joints=np.array([[3,0]],np.int32),q=z((2,1)),zero=z(1),axis=z((1,3)),offset=z((1,3)),
                    bp=z((2,3)),br=z((2,3,3)),gp=z((2,3)),gr=z((2,3,3)),pose=z((2,2,4,3)),
                    first=z(1,np.int32),reference=z((2,1)),near=np.ones((2,1)),
                    panel=np.array([0],np.int32),capsule=np.array([1],np.int32),limbs=z((2,1)),
                    size=np.array([[.2,.3,.4],[.026,.18,0.]]))
        routes.validate(data)
        for k,v in (("body",[[0,-1,0],[1,0,1]]),("body",[[0,-1,0],[0,-1,1]]),
                    ("links",[0,2]),("joints",[[0,0]]),("joints",[[1,0]]),("joints",[[2,-1]]),
                    ("capsule",[-1]),("panel",[2]),("capsule",[0]),("panel",[1])):
            with self.assertRaises(RuntimeError):
                routes.validate(dict(data,**{k:np.array(v,np.int32)}))
        for limbs in (z((2,2)),np.full((2,1),np.inf),np.full((2,1),.013)):
            with self.assertRaises(RuntimeError):
                routes.validate(dict(data,limbs=limbs))
