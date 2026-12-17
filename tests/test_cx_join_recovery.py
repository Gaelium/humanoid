import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from cx import join_recovery as study, join_watch_read as read


def sample(code,post="same"):
    return dict(index=0,case=("cup","late"),code=code,binding=dict(scene="room",seed=42,source_room="input"),
        scoring=dict(post=post,push=list(range(446,470)),target_mm=[2.,1.,1.]),
        plans=[dict(command="x",calls=2,physical=1,cache={},cpu_s=2.)],pre_motion=[],
        values=dict(raw=True,strict=True,placed=True,contact=False,image="first",sim_s=30.,plan_cpu_s=2.))


class Recovery(unittest.TestCase):
    def test_schedule(self):
        keys = [(j,c) for j in range(13) for c in ("ksivrmf" if j in study.EXTRA else "ksi")]
        self.assertEqual(55,len(keys))
        for j,c in keys:
            self.assertEqual((j,c),study.job("joinwatch"+str(j)+c))
        for key in ("2m","roll","13k","2x","00k","7r"):
            with self.assertRaises(RuntimeError):
                study.job("joinwatch"+key)

    def test_move(self):
        ex = SimpleNamespace(P=dict(look_hold=80),hold=Mock(),observe=Mock(return_value=None),note=Mock())
        self.assertEqual(study.precheck(ex,{},None),("unseen",))
        ex.hold.assert_called_once_with(80,"Refresh")
        ex.observe.return_value = seen = {"x":2}
        self.assertIsNone(study.precheck(ex,seen,lambda *args: ([],{})))
        self.assertEqual(study.precheck(ex,{"x":1},lambda *args: (["xy"],dict(xy_mm=50))),("moved",seen))
        self.assertEqual(ex.observe.call_count,3)
        self.assertEqual(ex.hold.call_count,3)

    def test_common_gates(self):
        d = dict(target_mm=[0,0,0],support_s=.25,speed=.05)
        action = dict(xyz_mm=[15.,20.,0.],tilt_deg=12.,speed_m_s=.05,supported_s=.25,free=True)
        def run(**changes):
            options = dict(done=True,events=[],interference=None,clock=80.,scoring=d,action=action,
                           plans=[dict(screen_mm=0.)])
            return study.accepted(**dict(options,**changes))
        self.assertTrue(run()["strict"])
        self.assertTrue(run(clock=80.005)["extended"])
        for v in (run(clock=80.005),run(done=False,action=None),run(interference=["arm","edge"]),
                  run(events=["tip"]),run(action=dict(action,xyz_mm=[15,20,.5])),
                  run(action=dict(action,free=False)),run(scoring=dict(d,support_s=.249)),
                  run(plans=[{"screen_mm":-.001}])):
            self.assertFalse(v["strict"])

    def test_post_wait_mismatch_blocks_comparison(self):
        k,i,v = sample("k"),sample("i","different"),sample("v")
        d = read.panel([k,i])
        self.assertNotIn("strict",d["nominal"]["ki"])
        self.assertFalse(d["nominal"]["ki"]["eligible"])
        self.assertTrue(read.match(k,sample("m","different"))["matched"])
        s = sample("s")
        v["plans"][0]["cpu_s"] = 10.
        self.assertEqual(read.numerical(s),read.numerical(v))
        v["plans"][0]["calls"] = 3
        self.assertNotEqual(read.numerical(s),read.numerical(v))
