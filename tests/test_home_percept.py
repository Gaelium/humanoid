import unittest
from unittest.mock import patch
import numpy as np

from robot import depth_pose as pose,home_percept as app,home_view,home_room,home_motion,home_layout
from robot.run import expand
from scripts.sight_trials import sight


class Perception(unittest.TestCase):
    def test_only_pixels_and_request(self):
        c=expand(sight(True))[0]
        original=pose.estimate
        def observing(task,camera,image):
            self.assertIsInstance(task,str)
            self.assertIsInstance(camera,home_view.depth.Camera)
            self.assertEqual(image.dtype,np.uint16)
            return original(task,camera,image)
        with patch.object(pose,"estimate",observing):
            row={}
            app.solve(c,row)
            self.assertEqual(row["outcome"],"pass")
            self.assertTrue(row["metrics"]["error"]["meets"])
            missing={}
            app.solve(dict(c,blind=1),missing)
            self.assertEqual(missing["events"],["range_no_range"])
            self.assertFalse(missing["metrics"]["executed"])
            self.assertFalse("estimate" in missing["metrics"])

    def test_controller_cannot_distinguish_simulated_scene_at_equal_input(self):
        c=expand(sight())[150]
        self.assertEqual(c["mode"],"A")
        d=home_layout.nominal("cup")
        a,p,first=app.policy(c,d)
        b,q,second=app.policy(dict(c,cell="both",seed=8821,room_spec={"x":999},cohort="no"),d)
        self.assertEqual(a,b)
        self.assertEqual(first,second)
        self.assertFalse(set(a)&{"cell","room_spec","cohort"})
        np.testing.assert_array_equal(p.path.values,q.path.values)

    def test_known_and_observed_use_same_physical_start(self):
        cases=expand(sight())
        def dry(c,row,capture,world):
            plan=home_motion.make(c)
            _,m,v,xml,_=home_room.build(dict(c,room=world),plan)
            self.assertEqual(row["assets_sha256"],app.digest(xml.encode()))
            row.update(metrics={"initial_sha256":app.home.state_hash(v)})
        rows=[{} for _ in range(3)]
        with patch("robot.home.solve",dry):
            for c,row in zip(cases[0::75],rows,strict=True):
                app.solve(c,row)
                self.assertTrue(row["metrics"]["executed"])
        self.assertEqual(len({r["assets_sha256"] for r in rows}),1)
        m,e,a=[r["metrics"] for r in rows]
        self.assertEqual(m["path_sha256"],e["path_sha256"])
        self.assertEqual(m["room_sha256"],a["room_sha256"])
        self.assertNotEqual(e["model_sha256"],a["model_sha256"])

    def test_contact_warning_uses_gap_and_timing(self):
        c=expand(sight())[150]
        _,program,_=app.policy(c,home_layout.nominal("cup"))
        class Strips:
            def __init__(self,opening):
                self.opening=opening
            def contacts(self,tag=None):
                return 2 if tag else 0
            def gap(self):
                return np.full(4,.5*self.opening)
        for opening,expected in ((.0005,True),(.045,False)):
            check=app.ContactCheck(program)
            for t in (check.take-.04,check.take+.01,check.duration-.01):
                check.sample(t,"Lift","a",Strips(opening))
            r=check.report()
            self.assertEqual(r["flag_grip"],expected)
            self.assertTrue(r["clear"])

    def test_wide_thin_shape_and_handle(self):
        cam=home_view.calibration("right")
        for k in ("cupboard","spoon","plate","rack"):
            with self.assertRaises(pose.Unseen):
                pose.estimate(k,cam,np.zeros((384,512),np.uint16))
            with self.assertRaises(ValueError):
                pose.estimate(k,cam,np.zeros((64,80),np.float32))
        with self.assertRaises(pose.Unseen):
            pose.fit_circle(np.zeros((34,3)))
        with self.assertRaises(pose.Unseen):
            pose.rectangle(np.zeros((10,3)))
