import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from cx import garment_load as load


class Authentication(TestCase):
    def test_all_registered_jobs(self):
        self.assertEqual(load.ORDER[:4],tuple(("grip",k) for k in ("short0","short1","long1","long0")))
        for stage,cell in load.ORDER:
            for mode,resume in (("run",True),("audit",False),("run",False)):
                if mode=="run" and not resume and stage=="full":
                    with self.assertRaises(RuntimeError):
                        load.key(mode,stage,cell,resume)
                    continue
                trial = mode,stage,cell,resume
                self.assertEqual(load.decode(load.key(*trial)),trial)
        for name in ("ashort0gripr","glong2grip","glong0full","gx0grip","garbage","../gshort1grip"):
            with self.assertRaises(RuntimeError):
                load.decode(name)

    def test_clock_is_an_observer(self):
        with TemporaryDirectory() as root:
            d = Path(root)
            w,s = object(),object()
            received = []
            def step(watch,tick,shell):
                received.append((watch,tick,shell))
                return tick%2
            f = load.stamps(d,"grip",step)
            for tick in range(47001,47201):
                self.assertEqual(f(w,tick,s),tick%2)
            self.assertEqual(received,[(w,i,s) for i in range(47001,47201)])
            self.assertEqual(json.loads((d/"fresh.json").read_bytes())["tick"],47001)
            self.assertEqual(json.loads((d/"tick-47200.json").read_bytes())["tick"],47200)
            with self.assertRaises(RuntimeError):
                f(w,47201,s)

    def test_clock_detects_invalid_restoration_or_gaps(self):
        with TemporaryDirectory() as root:
            d = Path(root)
            f = load.stamps(d,"full",lambda *_:True)
            with self.assertRaises(RuntimeError):
                f(None,47204,None)
            g = load.stamps(d,"full",lambda *_:True)
            g(None,47201,None)
            with self.assertRaises(RuntimeError):
                g(None,47203,None)
