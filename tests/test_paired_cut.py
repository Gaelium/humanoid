import unittest
from scripts.paired_cut import edl,frames,verify


class ComparisonClocks(unittest.TestCase):
    def test_original_duration(self):
        record=edl()
        self.assertEqual(record["frames"],1236)
        self.assertEqual(record["seconds"],61.8)
        p=0
        for chapter in record["items"]:
            start,end=map(frames,chapter["cut_s"])
            self.assertEqual(p+frames(record["card_s"]),start)
            for view in chapter["views"]:
                u,v=map(frames,view["source_s"])
                self.assertEqual(end-start,v-u)
            p=end
        self.assertEqual(p+frames(record["card_s"]),record["frames"])
        record["sha256"]="0"*64
        verify(record)
        record["items"][-1]["views"][1]["source_s"][0]+=.05
        with self.assertRaises(AssertionError):
            verify(record)
        with self.assertRaises(ValueError):
            frames(69.42)
