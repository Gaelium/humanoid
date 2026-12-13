import unittest

import numpy as np

from robot import home_view as h,home_room
from robot.ledger import digest


def case(view="left",task="mug"):
    return dict(camera_mount=view,mode="A",task=task,cell="nominal",seed=71865)


class View(unittest.TestCase):
    def test_camera_sees_real_objects_and_is_installed_on_the_base(self):
        for name in h.EYES:
            c=case(name)
            d=h.environment(c)
            _,m,v,_=h.initial(c,d)
            g=m.geom("depth_unit").id
            self.assertEqual(m.geom_bodyid[g],m.body("base").id)
            camera=h.calibration(name)
            center=v.geom_xpos[g]+.025*v.geom_xmat[g].reshape(3,3)[:,2]
            np.testing.assert_allclose(center,camera.eye,atol=1e-8)
            self.assertTrue(m.geom_contype[g])
            z=h.configuration(c,d)
            _,m0,v0,_,_=home_room.build(z)
            np.testing.assert_allclose(v0.qpos,v.qpos,atol=1.e-10)
            del z["camera_mount"]
            _,bare,_,_,_=home_room.build(z)
            dm=m.body_subtreemass[m.body("base").id]-bare.body_subtreemass[bare.body("base").id]
            self.assertAlmostEqual(dm,.497 if name=="center" else .232)

    def test_label_barrier(self):
        c=case(task="cup")
        _,m,v,_=h.initial(c,h.environment(c))
        camera,sensor,image=h.camera_frame(c,m,v)
        self.assertEqual(image.dtype,np.uint16)
        self.assertEqual(image.shape,(384,512))
        original=m.geom_group.copy()
        record=h.visible(c["task"],m,v,sensor,image)
        self.assertGreater(record["handle_px"],100)
        self.assertLessEqual(record["handle_px"],record["visible_px"])
        self.assertLessEqual(record["visible_px"],record["clear_px"])
        np.testing.assert_array_equal(original,m.geom_group)
        self.assertEqual(record["image_sha256"],digest(image.tobytes()))
        self.assertEqual(sensor.count,1)
        self.assertFalse(hasattr(sensor,"ids"))

    def test_zero_frame_fails_even_when_geometry_is_visible(self):
        row={}
        h.solve(dict(case(),blind=1),row)
        self.assertEqual(row["events"],["visibility"])
        self.assertGreater(row["metrics"]["visible_px"],0)
        self.assertEqual(row["metrics"]["handle_px"],0)
