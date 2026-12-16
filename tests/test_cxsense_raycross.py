"""Host-only archive and broad-phase contracts for cxray02."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

import numpy as np

from cxsense import raycross as cross


class CrossoverTests(unittest.TestCase):
    def test_pruning_bounds_are_restored_on_exceptions(self):
        model = SimpleNamespace(geom_aabb=np.zeros((1, 6)), body_bvhadr=np.array([0, -1]),
                                bvh_aabb=np.array([[2., 3., 5., .1, .2, .3]]))
        state = SimpleNamespace(ximat=np.array([[0., -1., 0., 1., 0., 0., 0., 0., 1.], np.eye(3).ravel()]))
        original = deepcopy(vars(model))
        for mode in cross.MODES:
            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                with cross.prune(model, state, mode):
                    self.assertEqual((model.body_bvhadr == -1).all(), mode == "open")
                    self.assertEqual((model.geom_aabb[:, 3:] == 48.).all(), mode in ("A", "AB"))
                    self.assertEqual(model.bvh_aabb[0, 0], -3. if mode in ("B", "AB") else 2.)
                    raise RuntimeError("interrupted")
            for key in original:
                np.testing.assert_array_equal(original[key], getattr(model, key))
        with self.assertRaises(ValueError):
            with cross.prune(model, state, "bad"):
                pass

    def test_new_near_occlusion_and_article_disagreement(self):
        m = SimpleNamespace(body_rootid=np.array([0, 1]), geom_bodyid=np.array([0, 1]),
                            geom=lambda i: SimpleNamespace(name=("background", "handle")[i]),
                            body=lambda _: SimpleNamespace(id=1))
        old = cross.geometry.Cast(np.array([1., 1., -1., 1., .08]), np.array([0, 1, -1, 0, 0], np.int32))
        new = cross.geometry.Cast(np.array([.05, 1., 1., .9, .01]), np.array([0, 0, 1, 0, 0], np.int32))
        diff, changed = cross.difference(SimpleNamespace(cos=np.ones(5)), m, old, new)
        self.assertFalse(cross.matches(diff))
        self.assertEqual((diff["lost"], diff["gained"], diff["different_article"], diff["outside"]), (1, 1, 1, 1))
        self.assertEqual(diff["second_parts"], {"0:background": 2, "1:handle": 1})
        self.assertEqual(changed.tolist(), [0, 2, 3])

    def test_decision_equivalence_excludes_changed_counts(self):
        d = dict(result="unknown", reason="few_pairs", before=2, pairs=2, most_lost=0)
        rec = dict(cpu=d, gpu=dict(d, pairs=1), same=False)
        old = dict(cup=(None, dict(checks={"repeat": rec})))
        self.assertEqual(cross.historical(old), dict(n=1, outcome=1, reason_and_outcome=1, complete=0, coverage=0))

    def test_diagnostic_gate_cannot_pass_a_different_mask_or_missing_link(self):
        old, new = {}, {}
        residuals = {mode: {"changed": 100 if mode == "legacy" else 0} for mode in cross.MODES[:-1]}
        residuals["legacy"].update(gained=40, lost=10, outside=50, first_parts={}, second_parts={})
        exact = dict(different_mask=0, outside=0, different_article=0)
        for case in cross.PANEL:
            before = old[case] = dict(casts={})
            after = new[case] = dict(casts={}, scene={"position": 0.}, historical={}, current={})
            for name in cross.SETS:
                before["casts"][name] = dict(residuals=residuals, scalar=dict(n=64, max_m=0.))
                after["casts"][name] = dict(calibration={"vectors": 0.},
                                            comparisons=dict(modern=exact.copy(), cuda=exact.copy()), images={})
                for image in cross.raybench.CASTS[name]:
                    after["casts"][name]["images"][image] = dict(old=True, new=True, pixels=100)
                    if image != "initial":
                        after["historical"][image] = after["current"][image] = dict(host=True, source=True)
        self.assertTrue(cross.evidence(old, new)["supported"])
        damaged = deepcopy(new)
        damaged[cross.PANEL[1]]["casts"]["drift"]["comparisons"]["cuda"]["different_mask"] = 1
        self.assertFalse(cross.evidence(old, damaged)["supported"])
        new[cross.PANEL[0]]["historical"]["repeat"]["source"] = False
        self.assertFalse(cross.evidence(old, new)["supported"])
        del new[cross.PANEL[0]]["current"]["repeat"]
        with self.assertRaisesRegex(ValueError, "Missing direct"):
            cross.evidence(old, new)


if __name__ == "__main__":
    unittest.main()
