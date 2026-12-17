from copy import deepcopy
import unittest
from cx import combine,join,join_read as reader


def sample(index,code,ok):
    return dict(index=index,code=code,case=join.CASES[index],
                plans=[dict(brief={"seed":0},calls=123,command="x",cpu_s=.7)],
                binding=dict(scene="s",seed=222,machine="post",assets="a",initial="i"),
                values=dict(image="im",strict=ok,credit=ok,ran=True,contact=False,path="k"))


class Joined(unittest.TestCase):
    def test_pairs(self):
        rows = [sample(i,k,k in "iumf" and i%2==0) for i in range(8)
                for k in ("ksiumf" if i<4 else "ksi")]
        d = reader.panel(rows)
        self.assertTrue(d["complete"])
        self.assertEqual(d["expected"],len(rows))
        self.assertEqual(d["effects"]["si"]["strict"]["gains"],4)
        self.assertEqual(d["effects"]["ki"]["layout95"],[.5,.5])
        self.assertTrue(all(d["same_commands"].values()))
        with self.assertRaises(RuntimeError):
            reader.panel(rows+rows[:1])

    def test_missing(self):
        d = reader.panel([sample(0,"s",False),sample(0,"i",True)])
        self.assertFalse(d["complete"])
        self.assertNotIn("layout95",d["effects"]["si"])
        self.assertEqual(d["effects"]["ki"]["n"],0)
        for name in ("join8k","join5u","join4m","join0x","join2fextra"):
            with self.assertRaises(RuntimeError):
                join.job(name)

    def test_match(self):
        a,b = sample(0,"u",True),sample(0,"i",True)
        b["plans"][0]["cpu_s"] *= .5
        self.assertTrue(reader.commands(a,b))
        for k in ("calls","candidates","command","input_sha256","force_N"):
            r = deepcopy(b)
            r["plans"][0][k] = 0
            self.assertFalse(reader.commands(a,r))
        b["values"]["image"] = "other"
        with self.assertRaises(RuntimeError):
            reader.match(a,b)
        b["code"] = "m"
        reader.match(a,b)
        b["binding"]["scene"] = "other"
        with self.assertRaises(RuntimeError):
            reader.match(a,b)

    def test_cam(self):
        xml = """<mujoco><worldbody><body name="base"><geom name="depth_unit"/></body>
        <geom name="counter"/></worldbody></mujoco>"""
        self.assertEqual(combine.robot(xml),combine.robot(xml.replace("counter","shelf")))
        with self.assertRaises(RuntimeError):
            combine.robot(xml.replace("depth_unit","depth_unit_l"))


class ErrorField(unittest.TestCase):
    def test_pose_is_data_even_when_imprecise(self):
        pose = dict(dx_mm=1.,dy_mm=0.,dz_mm=10.,xy_mm=1.,angle_deg=5.,
                    width_error_mm=0.,size_error_mm=[1.,2.,3.],meets=False)
        join.validate_observation(dict(estimate={"item":"mug"},error=pose))
        join.validate_observation(dict(events=["range_no_object"]))
        for row in (dict(error="exception"),dict(events=["error"]),
                    dict(error=pose),dict(estimate={},error={}),dict(true_room=dict(error="bad"))):
            with self.assertRaises(RuntimeError):
                join.validate_observation(row)
