"""CPU-only geometry, plant and observer checks for cxcloth09."""
import importlib.metadata
import unittest

import numpy as np

from cxcloth.coupled_setup import (
    CELLS, Sites, build, margin_mm, observer, omitted_vertices, split_sites, term_count,
)
from robot.textile import rectangle


def available():
    try:
        return importlib.metadata.version("mujoco-core") == "4.1.0"
    except importlib.metadata.PackageNotFoundError:
        return False


class Geometry(unittest.TestCase):
    def test_focus_plane_and_ambiguity(self):
        g = rectangle([21, 5], [.080, .016])
        ids = omitted_vertices(g)
        self.assertAlmostEqual(g.vertices[ids, 0].min(), .056)
        p = np.zeros((2, 6, 3))
        p[:, 1:4] = np.eye(3)
        p[1, 0, 0] = -.05
        self.assertAlmostEqual(margin_mm(g.vertices[ids], p), 46.)
        p[0, 0, 0] = .05
        self.assertLess(margin_mm(g.vertices[ids], p), 0.)
        p[0, 0, 2] = .050
        self.assertAlmostEqual(margin_mm(g.vertices[ids], p), 19.)

    def test_no_cross_article_sites(self):
        sites = Sites(np.array([[0, 1, 2], [3, 4, 5]]), np.ones((2, 3))/3, np.ones(2))
        np.testing.assert_array_equal(split_sites(sites, 3).ids, [[0, 1, 2]])
        with self.assertRaises(ValueError):
            split_sites(sites, 4)
        with self.assertRaises(ValueError):
            term_count(rectangle([3, 3], [.1, .1]), {"ee": 128}, 2**23, 2)

    def test_registered_factors(self):
        self.assertEqual(len(CELLS), 10)
        for r in (2, 8):
            cells = [v for v in CELLS.values() if v.rule == "stagger12" and v.end == r]
            self.assertEqual({(c.aim_mm, c.deeper_mm) for c in cells},
                             {(a, z) for a in (1., 3.5+r) for z in (0., .25)})

    @unittest.skipUnless(available(), "historical 4.1.0 native plant required")
    def test_unchanged_machine_and_material(self):
        a, b = build("nodes2"), build("stagger2")
        self.assertEqual(a.record["xyzt_sha256"], b.record["xyzt_sha256"])
        self.assertEqual(a.record["assets_sha256"], b.record["assets_sha256"])
        self.assertNotEqual(a.record["sites_sha256"], b.record["sites_sha256"])
        self.assertEqual([len(observer(s).ids) for s in (a, b)], [4429, 10699])
        first = len(a.g.vertices)-len(a.sheets[-1].vertices)
        for x, y in zip(a.sites, b.sites, strict=True):
            np.testing.assert_array_equal(x[a.sites.ids[:, 0] < first], y[b.sites.ids[:, 0] < first])

    @unittest.skipUnless(available(), "historical 4.1.0 native plant required")
    def test_changed_path_only(self):
        a, b = build("stagger8"), build("both8")
        self.assertEqual(a.record["assets_sha256"], b.record["assets_sha256"])
        self.assertEqual(a.record["sites_sha256"], b.record["sites_sha256"])
        self.assertNotEqual(a.record["xyzt_sha256"], b.record["xyzt_sha256"])
        self.assertEqual(a.p.names, b.p.names)
        self.assertEqual(a.p.grips, b.p.grips)
        np.testing.assert_array_equal(np.array(a.p.rows)[:, 5:], np.array(b.p.rows)[:, 5:])
