import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TAG = "codex-checkpoint-01"
FROZEN = ("evidence scenes robot native scripts tests paper video hardware design accelerated requirements.lock "
          "STATUS.md BENCHMARKS.md ENGINEERING_HANDOFF.md RESUME.md OPEN_QUESTIONS.md LOCAL_ARTIFACTS.md "
          "Household_Robot_Codex.md").split()


def git(*args):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True)


class FrozenHistory(unittest.TestCase):
    def test_checkpoint_tag_is_unmoved_and_an_ancestor(self):
        self.assertEqual(git("rev-parse", TAG + "^{commit}").stdout.strip(),
                         "0db3004dc9689f8f8f0aa4af2199df5ce8d044ee")
        self.assertEqual(git("merge-base", "--is-ancestor", TAG, "HEAD").returncode, 0)

    def test_inherited_files_are_byte_identical_in_the_working_tree(self):
        present = [p for p in FROZEN if (ROOT / p).exists()]
        self.assertGreater(len(present), 10)
        out = git("diff", "--name-only", "--diff-filter=MDRT", TAG, "--", *present)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertEqual(out.stdout.strip(), "")


if __name__ == "__main__":
    unittest.main()
