from pathlib import Path
from unittest import TestCase
from unittest.mock import patch
import json
import numpy as np
from PIL import Image
from cx import mug_film,mug_frames


class Movie(TestCase):
    def test_continuous_frame(self):
        d = dict(phase=["Settling"]*348,t=np.arange(348)*.05,item=np.zeros((348,3)))
        left = Image.new("RGB",(756,560),(170,200,240))
        right = Image.new("RGB",(756,560),(100,150,200))
        for j in (0,146,347):
            pic = mug_frames.frame(d,left,right,j)
            self.assertEqual(pic.size,mug_film.SIZE)
            self.assertEqual(pic.getpixel((500,250)),left.getpixel((1,1)))
            self.assertEqual(pic.getpixel((1100,250)),right.getpixel((1,1)))

    def test_no_changed_pair(self):
        path = mug_film.ROOT/"cx/results/cxjoin01_table.json"
        data = json.loads(path.read_bytes())
        data["rows"][1]["values"]["image"] = "bad"
        raw = json.dumps(data).encode()
        with patch.object(mug_film,"MANIFEST",mug_film.sha(raw)),patch.object(mug_film,"read",return_value=raw):
            with self.assertRaises(RuntimeError):
                mug_film.identity()
