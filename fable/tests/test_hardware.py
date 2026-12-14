"""Hardware variants: the compiled model must carry the geometry the variant claims."""
import unittest

import numpy as np

from robot import home_domain as domain, home_room

from fable import g7, hardware, world


def compiled(variant=None, task="cup"):
    case = dict(next(c for c in g7.requests({task}, {"same"}, [0])), mode="M")
    if variant:
        case["variant"] = variant
    c = world.settings(case, domain.conditions(case))
    return c, hardware.build(c, world.stub_plan())


def half(m, name):
    return m.geom_size[m.geom(name).id]


class Reference(unittest.TestCase):
    def test_reference_is_the_inherited_build(self):
        c, (_, m, v, xml, _) = compiled()
        _, m0, v0, xml0, _ = home_room.build(c, world.stub_plan())
        self.assertEqual(xml, xml0)
        np.testing.assert_array_equal(v.qpos, v0.qpos)
        np.testing.assert_allclose(half(m, "acarrier"), (.0171, .082, .026), atol=1e-9)
        np.testing.assert_allclose(half(m, "alpad"), (.022, .008, .052), atol=1e-9)
        np.testing.assert_allclose(half(m, "apalm"), (.024, .080, .024), atol=1e-9)


class Variants(unittest.TestCase):
    def test_slim_hand_reaches_the_compiled_model(self):
        _, (_, m, _, _, _) = compiled("slimhand")
        for tag in "ab":
            for side in "lr":
                self.assertAlmostEqual(half(m, tag + side + "pad")[2], .024, places=9)
            self.assertAlmostEqual(half(m, tag + "palm")[1], .066, places=9)
        # The inherited builder rewrites the carrier from a CAD bound after the XML is made.
        self.assertAlmostEqual(half(m, "acarrier")[1], .068, places=9)
        self.assertAlmostEqual(half(m, "bguide")[1], .068, places=9)
        # Stroke 104 mm plus two 16 mm pads fits the carrier exactly.
        self.assertGreaterEqual(half(m, "acarrier")[1] + 1e-9, .052 + 2 * half(m, "alpad")[1])

    def test_mixed_hands_change_arm_a_only(self):
        _, (_, m, _, _, _) = compiled("flatmixed")
        self.assertAlmostEqual(half(m, "acarrier")[1], .068, places=9)
        self.assertAlmostEqual(half(m, "bguide")[1], .082, places=9)
        self.assertAlmostEqual(half(m, "alpad")[2], .024, places=9)
        self.assertAlmostEqual(half(m, "blpad")[2], .052, places=9)

    def test_flat_forearm_is_a_low_box(self):
        c, (_, m, v, _, _) = compiled("flatfore")
        _, (_, m0, v0, _, _) = compiled()
        for tag in "ab":
            g = m.geom(tag + "fore")
            self.assertEqual(int(m.geom_type[g.id]), 6)                    # box
            top = m.geom_pos[g.id][2] + m.geom_size[g.id][2]
            self.assertAlmostEqual(top, .106, places=6)
            # Nothing of the forearm body stands higher than the old belt case did, and the
            # highest point is lower than on the reference.
            body = m.body(tag + "fore").id
            def crest(model):
                ids = np.flatnonzero(model.geom_bodyid == body)
                return max(model.geom_pos[i][2] + model.geom_size[i].max() for i in ids)
            self.assertLess(crest(m), crest(m0))
        # Same joints, same masses, same start state.
        self.assertEqual(m.nq, m0.nq)
        np.testing.assert_allclose(m.body_mass, m0.body_mass, atol=1e-12)
        np.testing.assert_array_equal(v.qpos, v0.qpos)

    def test_variant_served_through_the_control_wrapper_is_the_same_model(self):
        from fable import control
        c, (_, m, _, xml, _) = compiled("flatslim")
        control.install_variant("flatslim")
        try:
            _, m1, _, xml1, _ = home_room.build({k: v for k, v in c.items() if k != "variant"}, world.stub_plan())
        finally:
            control.install_variant(None)
        self.assertEqual(xml, xml1)


if __name__ == "__main__":
    unittest.main()
