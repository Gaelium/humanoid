"""The licence texts are the official ones, and the notices name what is here."""
import hashlib
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
APACHE = "cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30"      # www.apache.org/licenses/LICENSE-2.0.txt
CERN = "6e471d647db50527d0c75ee5f1a55a74012ab177c73282bef0bdc7f6562b7ded"        # cern_ohl_p_v2.txt, where ohwr.org sends its readers
HARDWARE = "LICENSES/CERN-OHL-P-2.0.txt"
NAMES = {"ISO/TS", "SO-ARM100/101"}         # a slash, but no path
BOTH = ("Copyright 2026 Gaelium", "Copyright (c) 2025 Robonine", "CERN-OHL-P-2.0", "42b4e72ffc3777820dc9d307787ade6a4e7b5bab",
        "https://github.com/roboninecom/SO-ARM100-101-102-Parallel-Gripper", "Source location: https://github.com/Gaelium/humanoid")


def read(name):
    return (ROOT / name).read_text(encoding="utf-8")


def sha(name):
    return hashlib.sha256((ROOT / name).read_bytes()).hexdigest()


def paths(text):
    """Every file and folder that a notice names: words with a slash or a file ending, web addresses left out."""
    words = (w.strip(".,;:()") for w in re.sub(r"https?://\S+", " ", text).split())
    return {w for w in words if w not in NAMES and ("/" in w or re.search(r"\.(md|py|json|csv|txt|xml|svg)$", w))}


class Private(unittest.TestCase):
    def test_no_home_path(self):
        """The folder of a person's home names the person. Work it out from the place of the file, or from the home folder of whoever runs it."""
        found = [f"{f.relative_to(ROOT)}: {x}" for part in ("arm/*.py", "arm/results/*.json", "simq/*.py", "film/*.py", "film/*.json", "hardware/hand/*.py", "hardware/hand/*.json", "tests/*.py")
                 for f in sorted(ROOT.glob(part)) for x in re.findall(r"/(?:home|Users)/[a-z]\w*/", f.read_text(encoding="utf-8"))]
        self.assertEqual(found, [])


class Licences(unittest.TestCase):
    def test_official_texts(self):
        self.assertEqual(sha("LICENSE"), APACHE)
        self.assertEqual(sha(HARDWARE), CERN)
        self.assertEqual(sha("hardware/hand/LICENSE.CERN-OHL-P-2.0.txt"), CERN)
        for copy in ("arm/models/LICENSE", "arm/bridge/LICENSE", "bodies/data/XLEROBOT_LICENSE"):
            self.assertEqual(read(copy).strip(), read("LICENSE").strip(), copy)

    def test_every_path_exists(self):
        named = paths(read("NOTICE"))
        self.assertGreater(len(named), 40)
        for name in sorted(named):
            self.assertTrue((ROOT / name).is_dir() if name.endswith("/") else (ROOT / name).is_file(), name)
        self.assertEqual(paths("See a/b.py, (c.md) and https://x.org/d.txt."), {"a/b.py", "c.md"})

    def test_every_licence_of_others_is_named(self):
        named = paths(read("NOTICE"))
        for folder in ("arm", "bodies", "cxreal", "hardware"):
            for f in (ROOT / folder).rglob("*"):
                if f.is_file() and re.search("LICEN[SC]E|NOTICE", f.name):
                    self.assertIn(f.relative_to(ROOT).as_posix(), named)

    def test_the_two_notices_agree(self):
        top, hand = read("NOTICE"), read("hardware/hand/NOTICE")
        for text in BOTH:
            self.assertIn(text, top)
            self.assertIn(text, hand)
        self.assertIn("hardware/", paths(top))
        self.assertNotIn("not stated here", hand)

    def test_readme_points_to_them(self):
        part = read("README.md").split("## License\n")[1]
        for name in ("LICENSE", HARDWARE, "NOTICE"):
            self.assertIn(f"]({name})", part)


if __name__ == "__main__":
    unittest.main()
