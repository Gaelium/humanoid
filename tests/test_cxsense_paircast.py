"""The matched optical crossover rejects false agreement and incomparable rays."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import paircast as p


class ModernRays(unittest.TestCase):
    @staticmethod
    def sample(values=(.4,.5), labels=(0,1)):
        meter = p.Meter(None)
        meter.distance.append(np.array(values,dtype=float))
        meter.labels.append(np.array(labels,dtype=np.int32))
        return meter

    def paired(self,b):
        return dict(p.compare(self.sample(),b,np.ones(2),np.array([1,0,0],bool)),
                    different=0,cpu="digest",cuda="digest")

    def test_boundaries_and_part_attribution(self):
        self.assertTrue(p.valid(self.paired(self.sample())))
        self.assertFalse(p.valid(self.paired(self.sample((.4,.5+2.e-8)))))
        self.assertFalse(p.valid(self.paired(self.sample((.28,.5)))))
        same_part = self.paired(self.sample(labels=(0,2)))
        self.assertTrue(p.valid(same_part))
        self.assertEqual(same_part["label"],1)
        self.assertFalse(p.valid(self.paired(self.sample(labels=(1,0)))))
        self.assertFalse(p.valid(dict(same_part,cuda="changed")))
        self.assertFalse(p.valid(dict(same_part,secondary=[1,2])))
        altered = self.sample()
        altered.bind.update(b"different")
        with self.assertRaises(ValueError):
            self.paired(altered)

    def test_glass_uses_only_equivalent_secondary_masks(self):
        model = SimpleNamespace(ngeom=2,body_rootid=np.arange(2),geom_bodyid=np.arange(2),
                                geom_group=np.array([0,1]),body=lambda name:SimpleNamespace(id=1))
        sensor = p.Meter(object())
        args = model,None,np.zeros(3),np.ones(6)
        flags = 1,-1,np.zeros(2,np.int32),np.zeros(2),None,2,3.2
        with patch.object(p,"NATIVE") as cpu:
            sensor(*args,np.array([1,0,1,1,1,1]),*flags)
            self.assertEqual(sensor.secondary,2)
            self.assertEqual(sensor.ns,0)
            with self.assertRaises(ValueError):
                sensor(*args,np.array([0,1,1,1,1,1]),*flags)
            model.geom_group[:] = 0
            with self.assertRaises(ValueError):
                sensor(*args,np.array([1,0,1,1,1,1]),*flags)
            cpu.assert_called_once()

    def test_missing_scan_band(self):
        with self.assertRaises(ValueError):
            self.paired(self.sample((.4,),(0,)))
