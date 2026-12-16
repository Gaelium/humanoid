"""Synthetic restart, force archive and original acquisition checks, no device."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from cxcloth.coupled_log import (
    Frames, Progress, boundary, closing, compare_history, read_block, write_block, write_json,
)
from cxcloth.coupled_setup import ACTIVATE, BASE, BLOCK, GRIP, LIFT, MOVIE, STEPS, SUBSTEPS
from cxcloth.coupled_study import options, register, require_guard
from robot import home, shell_resume


class Buffer:
    def __init__(self, values):
        self.values = np.array(values)

    def numpy(self):
        return self.values

    def assign(self, values):
        self.values[:] = values


def fake():
    v = SimpleNamespace(time=9.4, qpos=np.ones(3), qvel=np.zeros(3), act=np.ones(1),
                        geom_xpos=np.zeros((1, 3)), geom_xmat=np.zeros((1, 9)))
    task = SimpleNamespace(mon=SimpleNamespace(v=v), patches={})
    for key in shell_resume.SCALARS:
        setattr(task, key, 0.)
    for key in shell_resume.ARRAYS:
        setattr(task, key, np.zeros((2, 3)))
    n = boundary(ACTIVATE)-ACTIVATE
    shell = SimpleNamespace(clock=Buffer([n*SUBSTEPS]), x=Buffer([[2., 3., 4.]]))
    probe = SimpleNamespace(rows=[], start=None)
    return task, shell, probe


class Replay(unittest.TestCase):
    def setUp(self):
        BASE.parent.mkdir(exist_ok=True, parents=True)
        tmp = tempfile.TemporaryDirectory(dir=BASE.parent)
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)

    def test_guard_and_flags(self):
        with patch.dict("os.environ", {}, clear=True), self.assertRaises(RuntimeError):
            require_guard()
        args = options(["--cell", "nodes2", "--max-blocks", "2"])
        self.assertEqual(args.through, "grip")
        self.assertEqual(args.max_blocks, 2)
        self.assertFalse(args.resume)

    def test_blocks_and_movie(self):
        starts = []
        i = ACTIVATE
        while i < STEPS:
            j = boundary(i)
            if j != STEPS:
                self.assertEqual((j-1) % BLOCK, 0)
            self.assertLessEqual(j-i, BLOCK)
            starts.append(i)
            i = j
        self.assertIn(LIFT+1, starts)
        self.assertEqual(len(starts), 172)
        self.assertRaises(ValueError, Frames(10, 1).take, ACTIVATE, boundary(ACTIVATE))

    def test_control_mismatch(self):
        x = np.zeros((40, 2, 3, 3))
        y = x[:20].copy()
        x[25, 1, 0, 0] = .05
        self.assertTrue(compare_history(x, y)["exact"])
        y[5, 1, 2, 0] = .03
        result = compare_history(x, y)
        self.assertFalse(result["exact"])
        self.assertEqual(result["first_changed"], ACTIVATE+5)
        self.assertEqual(result["max_normal_delta_N"], .03)

    def test_acquisition_samples(self):
        history = np.zeros((LIFT-ACTIVATE, 2, 3, 3))
        history[-480:, :, 2, 0] = .05
        history[-480:-440, 1, 2, 0] = 0.
        task = SimpleNamespace(acquisition=[0.]*2+[.05]*22)
        score = closing(history, task)
        self.assertTrue(score["carry_eligible"])
        self.assertEqual(score["acquisition_50mN"], 440)
        self.assertEqual(score["closure_ticks"], LIFT-GRIP)
        self.assertEqual(score["preimpact"]["ticks"], 4978)
        self.assertEqual(score["preimpact"]["dropouts"], [4978, 4978])
        task.acquisition[2] = 0.
        with self.assertRaises(AssertionError):
            closing(history, task)
        history[-440, 1, 2, 0] = 0.
        self.assertFalse(closing(history, task)["carry_eligible"])

    def test_immutable_signature(self):
        path = self.folder/"case.npz"
        info = dict(begin=10, end=12)
        arrays = dict(journal=np.zeros((2, 2, 3, 3)))
        sha = write_block(path, "key", info, arrays)
        self.assertEqual(read_block(path, "key", 10, 12)[2], sha)
        self.assertRaises(ValueError, read_block, path, "other", 10, 12)
        self.assertRaises(ValueError, read_block, path, "key", 11, 12)
        self.assertRaises(FileExistsError, write_block, path, "other", info, arrays)
        self.assertRaises(FileExistsError, write_json, path, {})

    def test_split_shell_and_rigid_check(self):
        task, shell, probe = fake()
        end = boundary(ACTIVATE)
        log = Progress(self.folder, "key", probe, 2, 1)
        log.history[:end-ACTIVATE, 0, 0, 0] = .03
        vals = dict(lift=0., raised=0., load=0., tip=3., other=0., wrist_Nm=.1)
        for i in range(0, end, MOVIE):
            log.frames.observe(i, task, vals)
        log.observe_margin(end-1, 4.)
        # The exact state that is needed by the next graph.
        task.second = 1.
        old_hash = home.state_hash(task.mon.v)
        with patch.object(shell_resume, "buffers", lambda s: vars(s)):
            log.record(end, shell, task)
            new = Progress(self.folder, "key", probe, 2, 1)
            self.assertEqual(new.rewind, end)
            self.assertEqual(new.meta["rigid_sha256"], old_hash)
            np.testing.assert_array_equal(log.history, new.history)
            self.assertEqual(new.margin, 4.)
            task.second = 0.
            shell.x.values[:] = 0.
            shell.clock.values[:] = 0
            task.mon.v.time += .00025
            self.assertRaises(ValueError, new.restore, end-1, shell, task)
            task.mon.v.time = 9.4
            new.restore(end-1, shell, task)
            self.assertEqual(task.second, 1.)
            np.testing.assert_array_equal(shell.x.values, [[2., 3., 4.]])
            self.assertEqual(shell.clock.values[0], SUBSTEPS*(end-ACTIVATE))
            self.assertRaises(ValueError, new.restore, end-1, shell, task)
        self.assertRaises(ValueError, Progress, self.folder, "changed", probe, 2, 1)

    def test_gap(self):
        path = self.folder/"block-0001.npz"
        path.touch()
        self.assertRaises(ValueError, Progress, self.folder, "key", fake()[2], 2, 1)

    def test_registration_rejects_changed_or_completed_stage(self):
        args = options(["--cell", "nodes2", "--max-blocks", "2"])
        folder = self.folder/"nodes2"
        data = dict(site_sha="a", asset_sha="b")
        with patch("cxcloth.coupled_study.BASE", self.folder), patch("robot.ledger.revision", return_value="a"):
            first = register(folder, data, args)
            self.assertRaises(ValueError, register, folder, data, args)
            args.resume = True
            self.assertEqual(first, register(folder, data, args))
            self.assertRaises(ValueError, register, folder, dict(data, site_sha="c"), args)
            write_json(folder/"profile.json", {})
            self.assertRaises(ValueError, register, folder, data, args)
            args.max_blocks = None
            self.assertEqual(first, register(folder, data, args))
            write_json(folder/"grip.json", {})
            self.assertRaises(ValueError, register, folder, data, args)
            args.through = "full"
            self.assertEqual(first, register(folder, data, args))
            write_json(folder/"full.json", {})
            self.assertRaises(ValueError, register, folder, data, args)
