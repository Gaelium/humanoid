"""The single additional room qualification cannot dispatch a queue or repeat a result."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch
import json

from cx import epoch_pilot as pilot, room_epoch


def requests():
    return ([f"{c}-7932551167190239-room" for c in "DJABC"]
            + [f"{c}-6790927212561015-item" for c in "JABCD"]
            + [f"{c}-5896296568471473-both" for c in "ABCDJ"])


def at_pilot():
    return dict(completed={str(i):"x" for i in range(205)}, pending=requests()+["unavailable"]*80)


class ReturnRoom(TestCase):
    def test_frozen_window(self):
        start = at_pilot()
        pilot.window(start)
        for index in range(15):
            changed = start["pending"][:]
            changed[index] = "different"
            with self.assertRaises(RuntimeError):
                pilot.window(dict(start,pending=changed))
        for modified in [dict(completed={}),dict(pending=start["pending"][1:])]:
            with self.assertRaises(RuntimeError):
                pilot.window(dict(start,**modified))

    def test_reservation_is_exclusive_and_limited(self):
        initial = at_pilot()
        after = dict(completed=dict(initial["completed"],extra="x"),pending=initial["pending"][1:])
        gpu = dict(grip=dict(audit="audit-"+"9"*32))
        room = "room-"+"1"*32
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            target = root/"pilot205"
            target.mkdir()
            idle = dict(trace="abc")
            meta = dict(idle=idle,room=room,gpu=gpu)
            for key,row in [("before",initial),("end",dict(proof=dict(work={"count":1}))),("start",meta)]:
                (target/(key+".json")).write_text(json.dumps(row))
            with patch.object(pilot,"BASE",root), patch.object(pilot,"RETURN",target), \
                 patch.object(pilot,"qualified_grip",return_value=gpu) as grip, \
                 patch.object(room_epoch,"verify",return_value={"count":1}) as verify:
                self.assertEqual(pilot.continuation(after,14,idle),room)
                verify.assert_called_once_with(initial,after,1)
                for limit in (0,1,13,15,94):
                    with self.assertRaises(RuntimeError):
                        pilot.continuation(after,limit,idle)
                for state in (initial,dict(after,pending=[])):
                    with self.assertRaises(RuntimeError):
                        pilot.continuation(state,14,idle)
                with self.assertRaises(RuntimeError):
                    pilot.continuation(after,14,dict(trace="other"))
                grip.return_value = dict(gpu,stop=1.)
                with self.assertRaises(RuntimeError):
                    pilot.continuation(after,14,idle)
                grip.return_value = gpu
                (root/room).mkdir()
                with self.assertRaises(RuntimeError):
                    pilot.continuation(after,14,idle)

    def test_gpu_precedes_cpu_and_belongs_to_this_boot(self):
        from cx import epoch_probe, device_pacing, cloth_review
        audit = "audit-"+"a"*32
        key = "physics-"+"1"*32
        src = dict(cell="combinedlong",stage="grip",key=key)
        view = dict(verified=dict(frames=296),source=src,end_sha256="digest")
        receipt = dict(device=key,end="digest")
        proof = dict(boot_sha256="boot",counters={"1":0},trace="trace",probe="probe-"+"2"*32)
        idle = dict(boot_sha256="boot",last_counters=proof["counters"],trace="trace")
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            for n in (audit,key):
                (base/n).mkdir()
            def write(n,data):
                (base/n).write_text(json.dumps(data))
            write(key+"/start.json",dict(proof=proof,ratio=7.,cell=src["cell"],stage="grip"))
            write(key+"/end.json",dict(stop=1.,files={"start.json":pilot.sha((base/key/"start.json").read_bytes())}))
            write(audit+"/start.json",dict(trace="trace",counters=proof["counters"],start=2.))
            write(audit+"/end.json",dict(stop=3.))
            with patch.object(pilot,"BASE",base),patch.object(epoch_probe,"verified",return_value=proof), \
                 patch.object(device_pacing,"_receipt",return_value=receipt) as eligible, \
                 patch.object(cloth_review,"verify",return_value=view):
                self.assertEqual(pilot.qualified_grip(audit,idle),dict(proof=proof,grip=receipt,stop=3.))
                eligible.assert_called_once_with(audit,proof,"grip")
                for change in (dict(boot_sha256="other"),dict(trace="expired"),dict(last_counters={"1":1})):
                    with self.assertRaises(RuntimeError):
                        pilot.qualified_grip(audit,dict(idle,**change))
                for field,bad in (("cell","friclong"),("stage","full")):
                    with patch.dict(src,{field:bad}),self.assertRaises(RuntimeError):
                        pilot.qualified_grip(audit,idle)
                with patch.dict(view["verified"],frames=295),self.assertRaises(RuntimeError):
                    pilot.qualified_grip(audit,idle)
                write(audit+"/start.json",dict(trace="trace",counters=proof["counters"],start=.5))
                with self.assertRaises(RuntimeError):
                    pilot.qualified_grip(audit,idle)
