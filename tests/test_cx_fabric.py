from unittest import TestCase

import numpy as np

from cx.fabric_film import check,inputs
from cx.fabric_view import compose,SIZE


class PairedReplay(TestCase):
    def test_keys_bound(self):
        for value in ("previewgripshort","renderfulllong","decodegriplong"):
            self.assertEqual("".join(check(value)),value)
        for value in ("renderfull","rendergripshort!","videogripshort","decodegrip../"):
            with self.assertRaises(RuntimeError):
                check(value)

    def example(self):
        return [([np.full((544,864,3),q,np.uint8),np.full((224,368,3),180,np.uint8)],"Grip",
                 np.array([[.1,0.],[2.,.01]]),2.4,q==120) for q in (120,210)]

    def test_no_distortion_or_missing_angles(self):
        image = compose("short","grip",289,296,self.example())
        self.assertEqual(image.size,SIZE)
        self.assertEqual(image.getpixel((24,142)),(120,120,120))
        self.assertEqual(image.getpixel((904,142)),(210,210,210))
        self.assertEqual(image.getpixel((34,703)),(180,180,180))
        self.assertEqual(image.getpixel((914,703)),(180,180,180))

    def test_no_mislabelled_end_or_blank_channel(self):
        for i,n in ((296,296),(292,449),(-1,296)):
            with self.assertRaises(RuntimeError):
                compose("short","grip",i,n,self.example())
        with self.assertRaises(RuntimeError):
            compose("short","full",448,449,self.example()[:1])
