import unittest

import numpy as np

from robot import side_view as s,home_percept as app,home_domain as domain,home_room
from robot.run import expand
from scripts.sight_trials import sides


class LocalWall(unittest.TestCase):
    def test_require_observed_face_and_bound_top(self):
        x,z=np.meshgrid(np.linspace(.43,.78,22),np.linspace(.29,.95,36))
        side=np.stack([x.ravel(),np.full(x.size,-.53),z.ravel()],axis=-1)
        rear=side+[.50,0.,0.]
        self.assertFalse(s.panels(rear,.62,1.25))
        self.assertFalse(s.panels(np.empty((0,3)),.62,1.25))
        result,=s.panels(side,.62,1.25)
        self.assertEqual(result["sign"],-1)
        self.assertFalse(result["bounded"])
        self.assertGreater(result["height"],1.49)
        self.assertLess(result["clear"],.53)
        self.assertLess(result["start"],.43)
        cap=np.stack([x.ravel(),-.55+z.ravel()*.003,np.full(z.size,.95)],axis=-1)
        result,=s.panels(np.vstack([side,cap]),.62,1.25)
        self.assertTrue(result["bounded"])
        self.assertAlmostEqual(result["height"],.971)

    def test_of_two_planes_the_nearest_is_taken_only_when_asked(self):
        """The inner face beside the camera has few points. The slice through the front end of the same return, 36 mm farther out, has more and looks like a face too."""
        x,z=np.meshgrid(np.linspace(.62-.15,.62-.03,6),np.linspace(.40,.90,8))
        face=np.stack([x.ravel(),np.full(x.size,-.44),z.ravel()],axis=-1)
        x,z=np.meshgrid(np.linspace(.62-.15,.62-.03,8),np.linspace(.40,.90,8))
        end=np.stack([x.ravel(),np.full(x.size,-.476),z.ravel()],axis=-1)
        cloud=np.vstack([face,end])
        far,=s.panels(cloud,.62,1.25)
        near,=s.panels(cloud,.62,1.25,nearest=True)
        self.assertAlmostEqual(far["inner"],.476,delta=.004)
        self.assertAlmostEqual(near["inner"],.44,delta=.004)
        self.assertAlmostEqual(near["clear"],near["inner"]-.006)
        for alone in (face,end):                    # one plane alone is what it is
            self.assertEqual(s.panels(alone,.62,1.25),s.panels(alone,.62,1.25,nearest=True))

    def test_supplemented_estimate_never_moves_world(self):
        cases=expand(sides())
        c=next(k for k in cases if k["task"]=="cupboard" and k["cell"]=="room")
        truth=app.view.environment(c)
        _,m,v,xml=app.view.initial(c,truth)
        cam,_,im=app.view.camera_frame(c,m,v)
        basic,_=app.pose.estimate("cupboard",cam,im)
        obs=s.include(cam,im,basic)
        self.assertNotIn("observed_sides",basic)
        self.assertNotIn("observed_sides",truth)
        self.assertEqual(len(obs["observed_sides"]),1)
        self.assertIn("observed_side0",home_room.room(obs))
        self.assertNotIn("observed_side0",xml)
        shifted=domain.shift(obs,-.07)
        def wall(d):
            return home_room.room(d).split("observed_side0")[1].split("/>")[0]
        self.assertEqual(wall(shifted),wall(obs))
        self.assertTrue(s.score(truth,obs)["faces"][0]["found"])
        self.assertEqual(s.score(truth,obs)["false"],0)

    def test_unchanged_estimate_with_nothing_alongside(self):
        c=expand(sides())[0]
        d=app.view.environment(c)
        _,m,v,_=app.view.initial(c,d)
        cam,_,im=app.view.camera_frame(c,m,v)
        fit,_=app.pose.estimate("cup",cam,im)
        self.assertIs(s.include(cam,im,fit),fit)
        self.assertEqual(s.score(d,fit),dict(detected=0,false=0,faces=[]))
