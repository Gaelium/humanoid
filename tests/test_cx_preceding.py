from unittest import TestCase

from cx.preceding import preceding,rest_before


class Causality(TestCase):
    def test_no_future_or_crossing_counter_credit(self):
        samples = [dict(t0=t,t2=t+.2,t3=t+.201,ticks=[("code",3,n)],
                        used=[("code",3,4,"leader",8,0,5e6)],lanes={"8":[1,0,0,0]})
                   for t,n in ((.2,5),(.4,91))]
        self.assertIsNone(preceding(samples,.399,{"8":16}))
        prior = preceding(samples,.51,{"8":16})
        self.assertEqual(prior["ticks"],{"code":5})
        self.assertEqual(prior["editor"][0]["core"],16)
        self.assertIsNone(preceding(samples,1.,{"8":16}))

    def test_rest_counts_prior_states_only(self):
        rows = [(1,45,"run"),(2,80,"rest"),(4,85,"rest"),(5,60,"run")]
        self.assertEqual(rest_before(rows,2),2.)
        self.assertEqual(rest_before(rows,1),0.)
