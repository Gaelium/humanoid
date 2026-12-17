from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from cx.heat_follow import prefix


class ImmutableInterval(TestCase):
    def test_unclosed_native_trace(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)/"guard.csv"
            p.write_text("utc,s,sample_C,state\n"+"".join(
                f"2026-12-16T21:00:{s:02d}+00:00,{s},55,rest\n" for s in range(10)))
            start = datetime.fromisoformat("2026-12-16T21:00:00+00:00").timestamp()
            def read():
                return prefix(p,"native",start,start+6.5)
            a = read()
            self.assertEqual(len(a.rows),8)
            self.assertIsNone(a.window(start+3)["peak_C"])
            with p.open("a") as f:
                f.write("unrelated unfinished line")
            self.assertEqual(a.identity,read().identity)

    def test_device_below_76_remains_exact(self):
        with TemporaryDirectory() as tmp:
            p = Path(tmp)/"guard.csv"
            p.write_text("utc,s,cpu,state\n"+"".join(
                f"2026-12-16T21:00:{s:02d}+00:00,{s},52,rest\n" for s in range(8)))
            start = datetime.fromisoformat("2026-12-16T21:00:00+00:00").timestamp()
            self.assertEqual(prefix(p,"device",start,start+6.).window(start+3)["peak_C"],52.)
            self.assertIsNone(prefix(p,"device",start-10.,start))
