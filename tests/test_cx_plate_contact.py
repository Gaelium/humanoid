import unittest
import numpy as np

from cx.plate_contact import difference, release_history, screen, trace, wrench


class ContactReview(unittest.TestCase):
    def test_force_and_moment_are_in_the_same_frame(self):
        contact = dict(frame=[[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]],sign=-1,
                       point=[1.,0.,0.],force=[2.,0.,0.,0.,0.,.25])
        np.testing.assert_allclose(wrench(contact,np.zeros(3)),[0.,-2.,0.,0.,0.,-2.25])
        np.testing.assert_allclose(wrench(contact,np.ones(3)*[1.,0.,0.]),[0.,-2.,0.,0.,0.,-.25])

    def test_intermediate_contact_loss_is_retained(self):
        counts = np.ones((20,1,3),np.int32)
        counts[:,:,2] = 0
        v = np.zeros((20,1,6))
        x = np.zeros((20,1,1,27))
        x[:,:,:,0:2] = [14,16]
        x[:,:,:,7:10] = [1,0,0]
        x[:,:,:,10] = 10.
        x[:,:,:,22] = x[:,:,:,26] = 1.
        a = trace(release_history(counts,x,v,0))
        x[:,:,:,0:2] = [16,14]
        x[:,:,:,7:10] = [-1,0,0]
        x[:,:,:,22] = -1.
        b = trace(release_history(counts,x,v,0))
        self.assertIsNone(difference(a,b)["first_pair_change"])
        self.assertEqual(difference(a,b)["peak_force_N"],0.)
        counts[7] = 0
        v[9,0,-1] = .11
        fields = difference(a,trace(release_history(counts,x,v,0)))
        self.assertEqual(fields["first_pair_change"],8)
        self.assertEqual(fields["first_angular_over_limit"],10)
        self.assertEqual(fields["peak_force_N"],10.)
        self.assertEqual(fields["final_angular"],0.)

    def test_both_references_and_repeat_disagreements_count(self):
        checks = dict(native=[dict(n=64,failures=[5,12])]*2,
                      host=[dict(n=64,failures=[12,21])]*2)
        flags = [dict(flagged=[5,12,21,40]),dict(flagged=[12,21])]
        audit = screen(checks,flags)
        self.assertFalse(audit["consistent"])
        self.assertFalse(audit["all_lane_agreement"])
        self.assertFalse(audit["caught_all"])
        self.assertEqual(audit["runs"][0]["extra"],[40])
        self.assertEqual(audit["runs"][1]["missed"],[5])
        self.assertEqual(audit["runs"][1]["retained"],62)
        caught = screen(checks,flags[:1]*2)
        self.assertTrue(caught["caught_all"])
        self.assertFalse(caught["all_lane_agreement"])

    def test_reject_missing_repeats_and_invalid_world(self):
        controls = dict(native=[dict(n=64,failures=[])],host=[dict(n=64,failures=[])])
        with self.assertRaises(ValueError):
            screen(controls,[])
        with self.assertRaises(RuntimeError):
            screen(controls,[dict(flagged=[64])])
