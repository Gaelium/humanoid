"""No imported Fable controller, motion execution or scored scenes."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

from cxsense import actions, handle, optics, policy, tape
from robot import depth_pose, home_layout, home_view


def mug(yaw):
    world = dict(home_layout.nominal("mug"), x=.504, y=.103, z=.846, yaw=yaw)
    case = dict(mode="A", camera_mount="right", task="mug", seed=611)
    _, model, data, _ = home_view.initial(case, world)
    return optics.observe(model, data, 611, "R", "nominal")


class ActionTests(unittest.TestCase):
    def test_unknown_direction(self):
        refusal = dict(task="mug", mode="R", events=["range_ambiguous_handle"])
        self.assertEqual(actions.direction(refusal), "unknown_refused")
        old = dict(task="mug", mode="S", estimate={"yaw": 0.})
        self.assertEqual(actions.direction(old), "unknown_axis_prior")
        self.assertEqual(actions.direction(dict(old, estimate={"yaw": .3})), "unknown_axis_only")
        blank = mug(.16)
        view = policy.View(blank.camera, np.zeros_like(blank.image), 1., np.eye(3))
        with self.assertRaises(depth_pose.Unseen):
            handle.exclude(view, home_layout.nominal("mug"))

    def test_hidden_and_visible_handles(self):
        hidden = (mug(.16),)
        with self.assertRaisesRegex(depth_pose.Unseen, "ambiguous_handle"):
            policy.estimate("mug", hidden)
        room, note = handle.estimate("mug", hidden)
        self.assertAlmostEqual(room["yaw"], 0.)
        self.assertTrue(note["handle_exclusion"][1]["excluded"])
        self.assertFalse(note["handle_exclusion"][0]["excluded"])
        visible = (mug(3.01),)
        direct = policy.estimate("mug", visible)
        extended = handle.estimate("mug", visible)
        self.assertEqual(direct, extended)
        self.assertIn("handle_votes", direct[1])

    def test_unknown_yaw_limit(self):
        # The sign test cannot recover the exact hidden angle.
        room, note = handle.estimate("mug", (mug(.58),))
        self.assertIn("handle_exclusion", note)
        self.assertGreater(abs(room["yaw"]-.58), np.deg2rad(15.))

    def test_reuse_guards(self):
        prior = dict(seed=11, room="abc", state="def", image="xyz")
        ref = {("cup", "same", k): prior for k in "AS"}
        rows = [dict(task="cup", cell="same", mode=k, seed=11, room="abc", frame_assets_sha256="ghi",
                     initial_sha256="def", image_sha256="xyz", run=k, events=["refused"], passed=0,
                     executed=0, credited=0, estimate={"x": 1.}) for k in actions.METHODS]
        old = {("cup", "same", r["mode"]): r for r in rows}
        rows[1]["reused_from"] = "A"
        rows[3]["reused_from"] = "R"
        actions.check(rows, old, ref)
        rows[3]["estimate"] = {"x": .9}
        with self.assertRaises(ValueError):
            actions.check(rows, old, ref)

    def test_tape_read_only(self):
        xml = ('<mujoco><worldbody><body name="article"><freejoint/>'
               '<geom type="sphere" size=".01"/></body></worldbody></mujoco>')
        model = mj.MjModel.from_xml_string(xml)
        data = mj.MjData(model)
        task = SimpleNamespace(m=model, v=data, item=data.body("article"))

        def fake_run(*, capture, film):
            for i in range(3):
                data.qpos[0] = .1*i
                mj.mj_forward(model, data)
                before = data.qpos.copy()
                film(capture, task, i*.05, {}, "fixture")
                np.testing.assert_array_equal(before, data.qpos)
            return task

        stub = SimpleNamespace(run=fake_run)
        with tempfile.TemporaryDirectory() as d:
            with tape.record(stub, d, "fixture") as captured:
                self.assertIs(stub.run(), task)
            self.assertIs(stub.run, fake_run)
            self.assertEqual(captured[0]["frames"], 3)
            with np.load(Path(d)/captured[0]["file"], allow_pickle=False) as rec:
                np.testing.assert_allclose(rec["qpos"][:, 0], [0., .1, .2])
                self.assertTrue(rec["model"].size)
                self.assertEqual(rec["phase"].tolist(), ["fixture"]*3)


if __name__ == "__main__":
    unittest.main()
