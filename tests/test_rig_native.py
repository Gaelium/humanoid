"""The libraries of native/build.sh: a build made after the first look counts, and a failed or stale one says why."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import mujoco as mj

from rig import kernel, native, planner

ROOT = Path(__file__).resolve().parents[1]


class LateBuild(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        (self.root / "rig").mkdir()
        (self.root / "native").mkdir()
        for name in ("rig/fatal.h", "rig/kernel.c", "rig/planner.c", "rig/contacts.c", "native/build.sh"):
            shutil.copy(ROOT / name, self.root / name)
        patch = mock.patch.object(native, "ROOT", self.root)
        patch.start()
        self.addCleanup(patch.stop)

    def build(self):
        return subprocess.run(["bash", "native/build.sh", "--strict"], cwd=self.root, env=dict(os.environ, PYTHON=sys.executable), capture_output=True, text=True)

    def test_late_build_counts(self):
        for module in (kernel, planner):
            self.assertIn("not built", module.library()[2])
        self.assertEqual(self.build().returncode, 0)
        for module in (kernel, planner):
            self.assertIsNone(module.library()[2])
            self.assertIs(module.library()[0], module.library()[0])

    def test_edit_after_the_build(self):
        self.build()
        self.assertIsNone(kernel.library()[2])
        with open(self.root / "rig/kernel.c", "a") as f:
            f.write("/* edited */\n")
        self.assertEqual(kernel.library()[2], "the build is older than rig/kernel.c, run native/build.sh")
        self.build()
        self.assertEqual(kernel.library()[2], "an older build of rig/kernel.c is loaded, start a new process")

    def test_a_stale_build_is_never_loaded(self):
        """Otherwise the loader would keep it, and a build made on finding it stale would not count."""
        self.build()
        with open(self.root / "rig/kernel.c", "a") as f:
            f.write("/* edited before the first look */\n")
        self.assertIn("older than rig/kernel.c", kernel.library()[2])
        self.build()
        self.assertIsNone(kernel.library()[2])

    def test_edit_of_the_shared_header(self):
        self.build()
        with open(self.root / "rig/fatal.h", "a") as f:
            f.write("/* edited */\n")
        for module, name in ((kernel, "kernel"), (planner, "planner")):
            self.assertEqual(module.library()[2], f"the build is older than rig/{name}.c, run native/build.sh")

    def test_file_that_is_no_library(self):
        path = self.root / ".local/native" / mj.__version__ / "kernel.so"
        path.parent.mkdir(parents=True)
        path.write_text(hashlib.sha256(b"".join((self.root / "rig" / n).read_bytes() for n in ("fatal.h", "kernel.c"))).hexdigest())
        self.assertIn("rig/kernel.c does not load", kernel.library()[2])


if __name__ == "__main__":
    unittest.main()
