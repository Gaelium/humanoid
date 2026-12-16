"""Host-only ambiguity, observation and command fixtures. No rendering or Fable imports."""
from copy import deepcopy
from math import atan2, degrees, hypot
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import blind, blind_grip as grip, blind_scene as scene, optics
from robot import depth, home_room, home_view


def info(hits=0):
    return dict(views={"R": dict(hits=hits), "L": dict(hits=2)})


class SceneTests(unittest.TestCase):
    def test_shape_is_the_only_changed_geometry(self):
        self.assertEqual(len(blind.jobs()), 8)
        mug = dict(item="mug", dims=[.080, .080, .100, .285], shape="standard")
        for kind in ("standard", "variant"):
            mug["shape"] = kind
            original = home_room.vessel(mug)
            for profile in scene.PROFILES:
                for sign in scene.SIGNS:
                    with scene.loop(profile, sign):
                        shifted = home_room.vessel(mug)
                    self.assertEqual(original[:-4], shifted[:-4])
                    self.assertNotEqual(original[-4:], shifted[-4:])
                    self.assertEqual(original, home_room.vessel(mug))
                    x, y, z = scene.chain(mug, profile, sign)[2]
                    factor = -1 if kind == "variant" else 1
                    self.assertAlmostEqual(degrees(atan2(y*factor, x*factor)), sign)
                    if profile == "lower":
                        self.assertAlmostEqual(hypot(x, y), .071)
                        self.assertAlmostEqual(z, .041)
        with self.assertRaises(ValueError):
            scene.chain(mug, "lower", 0)

    def test_occlusion_needs_physical_ambiguity_not_just_dropout(self):
        z = dict(R=np.array([-.2, .65, .90]), L=np.array([.7]))
        aliases = dict(R=True, R2=True, L=False)
        valid = [info(), info()]
        self.assertTrue(scene.match(valid, [z, z], aliases)["hidden"])
        self.assertFalse(scene.match([info(), info(1)], [z, z], aliases)["hidden"])
        self.assertFalse(scene.match(valid, [z, z], dict(aliases, R2=False))["hidden"])
        for change in (np.array([.60, .65, .9]), np.array([-.2, .650001, .9])):
            self.assertFalse(scene.match(valid, [z, dict(z, R=change)], aliases)["hidden"])

    def test_saved_exposures_preserve_post_and_sign(self):
        cameras = {k: depth.Camera((0., i, 1.), (1., 0., 0.), 6, 4)
                   for i, k in enumerate(("right", "left"))}
        frames = [{k: optics.Frame(cameras[post], np.full((4, 6), 100*n+i, np.uint16))
                   for i, (k, post) in enumerate(scene.POSTS.items())} for n in (1, 2)]
        cases = [dict(images={k: f.digest for k, f in group.items()}) for group in frames]
        with tempfile.TemporaryDirectory() as temp, patch.object(home_view, "calibration", cameras.__getitem__):
            path = Path(temp)
            entry = dict(archive=scene.save(path, frames), cases=cases)
            a, b = scene.load(path, entry)
            self.assertEqual(a["R2"].camera.eye, cameras["right"].eye)
            self.assertEqual(b["L"].camera.eye, cameras["left"].eye)
            self.assertFalse(a["R"].image.flags.writeable)
            with self.assertRaisesRegex(ValueError, "order"):
                scene.load(path, dict(entry, cases=cases[::-1]))
            entry["archive"]["file"] = "../changed.npy"
            with self.assertRaisesRegex(ValueError, "archive"):
                scene.load(path, entry)


class CommandTests(unittest.TestCase):
    def test_bearing_has_no_implicit_direction_credit(self):
        frame = NS(camera=NS(eye=(0., -.2, 1.)))
        body = dict(x=.45, drive=.35, y=.2, yaw=1.)
        base = (body, dict(direction="axis_only", refusal=None))
        unseen = (None, dict(refusal="stem_unknown"))
        proposed, r = grip.central(frame, base, unseen)
        self.assertEqual(r["direction"], "assumed_bearing")
        self.assertAlmostEqual(proposed["yaw"], atan2(.4, .8))
        self.assertEqual(body["yaw"], 1.)
        self.assertEqual(grip.central(frame, base, base), base)
        missing = (None, dict(refusal="layout"))
        self.assertEqual(grip.central(frame, missing, missing), missing)

    def test_identical_inputs_force_identical_proposals(self):
        first = {k: dict(second={"UT": "R2", "UV": "L"}.get(k), command_sha256="old")
                 for k in grip.METHODS}
        second = deepcopy(first)
        aliases = dict(R=True, R2=True, L=False)
        second["UV"]["command_sha256"] = "new"
        grip.consistent([first, second], aliases)
        with self.assertRaisesRegex(ValueError, "Identical"):
            grip.consistent([first, second], dict(aliases, L=True))
        second["UT"]["second"] = None
        with self.assertRaisesRegex(ValueError, "acquisition"):
            grip.consistent([first, second], aliases)

    def test_open_gaps_follow_tag(self):
        skills = NS(Context=NS)
        for tag in "ab":
            stow, pick = grip.contexts(skills, .31, tag, .104)
            self.assertEqual(stow.base, pick.base)
            self.assertEqual(pick.held, tag)
            self.assertEqual(pick.gaps["ab".index(tag)], .104)
            self.assertEqual(pick.gaps[1-"ab".index(tag)], .092)
        with self.assertRaises(ValueError):
            grip.contexts(skills, .21, "b", .105)

    def test_grip_checks_fixed_and_room_separately(self):
        world = NS(clearance=lambda **_: (0., .005, .003, None), grasp_pair=None, housing=lambda: .007)
        for dist, fixed, expected in ((.0025, True, True), (.00249, True, False), (.01, False, False)):
            planner = NS(within=lambda q: True, clearance=lambda *args: (dist, ("wall", "pad"), fixed))
            result = grip.clearance(NS(w=world, p=planner), NS(held="a"), None, .0025)
            self.assertEqual(result["clear"], expected)
            self.assertEqual(bool(result["witness"]), not expected)

    def test_a_better_heading_alone_cannot_trigger_dynamics(self):
        blocked = dict(accepted=True, clear=False, correct=False, target=False, command_sha256=None,
                       other_clear=False)
        opportunities = [{m: dict(blocked) for m in grip.METHODS} for _ in (0, 1)]
        opportunities[0]["UV"].update(correct=True, target=True)
        entry = dict(decisions=opportunities)
        self.assertEqual(blind.contrast([entry])["qualifying_signs"], 0)
        opportunities[0]["UV"].update(command_sha256="a", clear=True)
        self.assertEqual(blind.contrast([entry])["qualifying_signs"], 1)
        opportunities[0]["C"].update(command_sha256="c", clear=True)
        self.assertEqual(blind.contrast([entry])["qualifying_signs"], 0)
        opportunities[1]["C"].update(command_sha256="c", clear=True)
        summary = blind.contrast([entry])
        self.assertEqual(summary["methods"]["C"]["common_pairs"], 1)
        self.assertEqual(summary["vs"]["C"]["losses"], 1)


if __name__ == "__main__":
    unittest.main()
