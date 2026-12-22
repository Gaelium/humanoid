"""A live, bound garment launch cannot hide a missing or unfinished neighbor."""
from contextlib import ExitStack
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import MagicMock,patch

from cx import garment_stop as stop, garment_epoch as garment, isolated_device as device


class Entry(unittest.TestCase):
    def test_supervisor_identity_survives_child_creation(self):
        # Exercise the real closure immediately after the simulated Popen. No lease or CUDA calls.
        class Checked(Exception):
            pass
        with TemporaryDirectory() as tmp, ExitStack() as mocks:
            def mock(obj,key,**kw):
                return mocks.enter_context(patch.object(obj,key,**kw))
            work = Path(tmp).resolve()
            (work/"device").mkdir()
            mocks.enter_context(patch.multiple(device,BASE=work,JOBS=work,LOGS=work,LOCKS=()))
            mock(device,"os",sched_getaffinity=lambda _: {24,26},
                 getpriority=lambda *_:0,environ={"CUDA_VISIBLE_DEVICES":"0"})
            device.os.getpid.return_value = os.getpid()
            mock(device,"sys",prefix=str(device.ROOT/".local/gpu"),executable="/dummy/python")
            mock(device,"signal")
            mock(device.epoch_native,"preflight")
            mock(device.epoch_probe,"verified",return_value={"counters":{}})
            mock(device,"allow",return_value={})
            mock(device,"ready",return_value={})
            mock(device.thermal_epoch,"counters",return_value=(MagicMock(),{}))
            mock(device.thermal,"sensors")
            mock(device.epoch_lease,"bind",return_value={})
            mock(device.quiet,"anchor_for")
            mock(device,"Feeder")
            mock(device,"Meter")
            supervised = mock(device,"device")
            cmd = mock(device.epoch_lease,"check")
            clock = mock(device.isolated_join,"Clock")
            clock.return_value.seal.return_value = {}
            clock.return_value.admission.return_value = []
            popen = mock(device,"subprocess").Popen
            popen.return_value.poll.return_value = 1
            probe = "probe-"+"f"*32
            expected = device.command(probe,"grip","reachlong")
            def observe(*args,**kwargs):
                self.assertNotEqual(popen.call_args.args[0],expected)
                clock.call_args.args[2]()
                self.assertGreaterEqual(cmd.call_count,3)
                self.assertTrue(all(call.args[1]==expected for call in cmd.call_args_list))
                raise Checked()
            supervised.supervise.side_effect = observe
            with self.assertRaises(Checked):
                device.launch(probe,"grip","reachlong")

    def test_live_registration(self):
        with TemporaryDirectory() as tmp, patch.object(device,"BASE",Path(tmp)), \
                patch.object(garment,"reach_admit",return_value="ok") as gate, \
                patch.object(device.epoch_lease,"check") as checked:
            live = Path(tmp)/("physics-"+"a"*32)
            live.mkdir()
            cmd = device.command("probe-"+"b"*32,"grip","reachlong")
            meta = dict(stage="grip",cell="reachlong",ratio=7.,proof=dict(probe=cmd[5]),command=cmd,
                        files=dict.fromkeys(device.sources(None,"reachlong"),""),binding={"pid":os.getppid()})
            (live/"start.json").write_text(json.dumps(meta))
            with self.assertRaises(RuntimeError):
                device.allow("grip","reachlong")
            with self.assertRaises(RuntimeError):
                device.allow("grip","reachlong",live=(live,dict(meta,command=cmd+["bad"])))
            self.assertEqual("ok",device.allow("grip","reachlong",live=(live,meta)))
            checked.assert_called_with(meta["binding"],cmd,24,0,device.LOCKS,live/"clock.csv",parent=os.getppid())
            gate.assert_called_once_with("reachlong","grip",[])
            other = Path(tmp)/("physics-"+"f"*32)
            other.mkdir()
            (other/"start.json").write_text(json.dumps(meta))
            with self.assertRaises(RuntimeError):
                device.allow("grip","reachlong",live=(live,meta))
            (other/"end.json").write_text("{}")
            checked.side_effect = RuntimeError("Other parent")
            with self.assertRaisesRegex(RuntimeError,"Other parent"):
                device.allow("grip","reachlong",live=(live,meta))
            checked.side_effect = None
            for name in ("stopped.json","fresh.json","result.json","end.json"):
                (live/name).write_text("{}")
                with self.assertRaises(RuntimeError):
                    device.allow("grip","reachlong",live=(live,meta))
                (live/name).unlink()
            with self.assertRaises(RuntimeError):
                device.allow("grip","reachlong",live=(other,meta))

    def test_empty_launch_is_a_single_hashed_event(self):
        with self.assertRaises(RuntimeError):
            stop.no_journal(device.BASE/("physics-"+"c"*32))
        folder = device.BASE/stop.EMPTY
        if folder.exists():
            event = stop.no_journal(folder)
            self.assertEqual(event["steps"],0)
            self.assertFalse(event["qualification"])
            with patch.object(stop,"read",return_value=b"{}"), self.assertRaises(RuntimeError):
                stop.no_journal(folder)

    @unittest.skipUnless((device.BASE/stop.EMPTY).exists(),"Requires private verified deployment records")
    def test_reviewed_prefix_before_resumption(self):
        folder = garment.directory("reachlong")
        if len(list(folder.glob("*.start.json")))!=1:
            self.skipTest("Journal has already advanced")
        prior = stop.no_journal(device.BASE/stop.EMPTY)
        dc = device.allow("grip","reachlong")
        self.assertEqual(dc,garment.load(device.BASE/stop.EMPTY/"start.json")["checkpoint"])
        self.assertEqual(dc["prefix"],prior["prefix"])
        self.assertEqual(garment.verify_chain(cell="reachlong"),dc["prefix"])
        rows = garment.jobs("reachlong","grip")
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]["schedule"]["saved"],prior["prefix"]["exchanges"])
