from types import SimpleNamespace
from unittest import TestCase

import numpy as np

from cx import box_native as box


class Cull(TestCase):
    def test_keep_borderline_pairs(self):
        pos = np.zeros((5,3))
        limit = .13+.09+box.BAND
        pos[1:,0] = [0.,limit,limit+.5*box.PAD,limit+2.*box.PAD]
        select = box.filter_radius(np.zeros(4,dtype=int),np.arange(1,5),
                                   np.array([.13]+[.09]*4),box.BAND)
        np.testing.assert_array_equal(select(pos),np.arange(3))

    def test_rotating_a_solid_box_preserves_radius(self):
        for yaw in (0.,1.e-9,.61,1.57):
            c,s = np.cos(yaw),np.sin(yaw)
            orientation = np.array([[c,-s,0],[s,c,0],[0,0,1.]])
            x = np.array([.12,.06,.04])
            y = np.array([.09,.05,.11])
            near = box.filter_radius(np.array([0]),np.array([1]),
                                     np.array([np.linalg.norm(x),np.linalg.norm(y)]),box.BAND)
            for gap in (-.005,0.,.011999):
                centres = np.array([[0.,0.,0.],orientation@x + y + [gap,0.,0.]])
                self.assertEqual(list(near(centres)),[0])

    def test_restored_even_on_failure(self):
        first,second = np.array([1,2]),np.array([3,4])
        world = SimpleNamespace(_first=first,_second=second)
        with self.assertRaises(ValueError):
            with box.restrict(world,np.asarray([1])):
                self.assertEqual(list(world._second),[4])
                raise ValueError()
        self.assertIs(world._first,first)
        self.assertIs(world._second,second)
        with self.assertRaises(RuntimeError):
            box.filter_radius(first,second,np.array([float("nan")]),box.BAND)

    def test_order_and_bits(self):
        a,b = (1,4),(3,6)
        self.assertNotEqual(box.result({a:0.,b:0.}),box.result({b:0.,a:0.}))
        self.assertNotEqual(box.result({a:0.}),box.result({a:-0.}))

    def test_real_units_and_synthetic_separations(self):
        from cx import box_data
        data = box_data.stress()
        self.assertEqual(data["pose"].shape,(28,2,4,3))
        self.assertEqual(box_data.screened(data,np.ones_like(data["near"]))["omitted"],0)
        self.assertEqual(box_data.screened(data,np.zeros_like(data["near"]))["omitted"],16)
        with self.assertRaises(RuntimeError):
            box_data.screened(data,np.ones((28,1))*-1)
        for name in ("pose","size","radius"):
            other = {k:x.copy() for k,x in data.items()}
            other[name].flat[0] = np.nan
            with self.assertRaises(RuntimeError):
                box_data.validate(other)

    def test_nearly_singular_axes_fail(self):
        from cx import box_data
        data = box_data.stress()
        data["pose"][0,0,1,0] = 1.e-11
        with self.assertRaises(RuntimeError):
            box_data.validate(data)

    def test_batches_pool_by_actual_time(self):
        from cx.box_read import aggregate,ORDER
        rows = [dict(batch=b,queued=q,wall_s=t,states=640,cpu_s=.1,mean_GPU_pct=25.,mean_W=30.)
                for (b,q),t in zip(ORDER,(16.,14.,12.,10.,12.,14.,16.,18.))]
        report = aggregate(rows)
        self.assertEqual(set(report),{"sync1","queued1","queued8","queued64"})
        self.assertEqual(report["queued64"]["states_s"],1280./22.)
        with self.assertRaises(RuntimeError):
            aggregate(rows[1:])
