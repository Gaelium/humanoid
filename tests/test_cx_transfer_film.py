"""Check delivery of a scored trace with a substitute file writer and no EGL."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from cx import transfer_film as film
from cxcloth import coupled_view, transfer_table, transfer_view


class FilmReceipt(unittest.TestCase):
    def exercise(self, *, frames=449, matches=True, source="a", corrupt=False):
        with TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            entry = dict(full=dict(sha256="a"),outcome="fail")
            panel = dict(rows={"short0":entry})
            public = root/"cxcloth/results/cxcloth15_full_panel.json"
            public.parent.mkdir(parents=True)
            public.write_text(json.dumps(panel))

            def replay():
                path = root/("short0-full-"+"0"*32)
                path.mkdir()
                (path/"pile.mp4").write_bytes(b"fixture")
                (path/"pile.csv").write_bytes(b"trace")
                checked = dict(frames=frames,matching_scores=matches,report_sha256=source)
                receipt = dict(checked=checked,video_sha256=film.sha(b"fixture"),
                               trace_sha256=film.sha(b"other" if corrupt else b"trace"))
                (path/"verified.json").write_text(json.dumps(receipt))

            with patch.object(film,"ROOT",root), patch.object(coupled_view,"OUT",root), \
                    patch.object(transfer_table,"panel",return_value=panel), \
                    patch.object(transfer_view,"main",side_effect=replay):
                return film.run("short0",root)

    def test_no_new_task_credit(self):
        result = self.exercise()
        self.assertEqual(result["additional_task_rows"],0)
        self.assertEqual((result["outcome"],result["steps"]),("fail",449))

    def test_rejects_bad_trace_or_score(self):
        for change in (dict(frames=448),dict(matches=False),dict(source="b"),dict(corrupt=True)):
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                self.exercise(**change)
