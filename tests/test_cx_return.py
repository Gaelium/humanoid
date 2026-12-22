"""Synthetic post-travel rejection tests. No hardware or simulation needed."""
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch
import json

from cx import cuff_combined as combo, cuff_face, epoch_probe, garment_epoch, garment_stop as stop
from cx import isolated_device
from cx.reference import sha


class HistoricRecords(TestCase):
    def test_travel_attempt_must_be_first_and_continue_on_exact_exchange(self):
        from tests.test_cx_garment_epoch import fixture
        headers, rows = fixture()
        event = dict(worker_run="first",exchanges=10482,stop_sha256="f"*64)
        for i, row in enumerate(rows):
            row.update(stage="full",cell="friclong",restored=10482 if i else 9682)
            row["schedule"].update(registration="cxthermal22",mode="isolated",
                                   native=None,wall={},qualified=False)
        s = rows[0]["schedule"]
        s.update(guard="cloth-garment-friclong-full-resume-"+stop.TRAVEL[8:]+".csv",
                 stopped_sha256=event["stop_sha256"],stop="owner travel pause",saved=10482)
        with patch.object(stop,"travel_record",return_value=event):
            def merge(r):
                return garment_epoch.merge(r,headers,"friclong","full")
            self.assertEqual(merge(rows[::-1]),rows)
            for n in (10282,10682):
                with self.assertRaises(RuntimeError):
                    merge([rows[0],dict(rows[1],restored=n)])
            for changed in [dict(qualified=True),dict(saved=10282),dict(stopped_sha256="a"*64),
                            dict(guard=s["guard"].replace(stop.TRAVEL[8:],"0"*32))]:
                with self.assertRaises(RuntimeError):
                    merge([dict(rows[0],schedule=dict(s,**changed)),rows[1]])

    def test_probe_history_does_not_authorize_a_worker(self):
        key = "probe-" + "a"*32
        start = dict(trace="t", boot_sha256="new", idle_sha256="idle", counters={"0":1})
        idle = dict(boot_sha256="new", sha256="idle", last_counters={"0":1})
        with patch.object(epoch_probe, "_recorded", return_value=(start, {"counters":{"0":1}})), \
             patch.object(epoch_probe.thermal_epoch, "admit_idle", return_value=idle) as screen, \
             patch.object(epoch_probe, "read", return_value=b"end") as read:
            self.assertEqual(epoch_probe.verified(key)["receipt"], sha(b"end"))
            read.assert_called_once_with(epoch_probe.BASE/key/"end.json")
            for change in [dict(boot_sha256="old"), dict(sha256="other"), dict(last_counters={"0":2})]:
                screen.return_value = dict(idle, **change)
                with self.assertRaises(RuntimeError):
                    epoch_probe.verified(key)

    def test_only_exact_archived_owner_marker(self):
        with TemporaryDirectory() as tmp, patch.object(stop,"TRAVEL_DIR",Path(tmp)):
            marker = Path(tmp)/"owner.pause"
            marker.touch()
            st = marker.stat()
            entry = dict(path=str((stop.JOBS/"pause").relative_to(stop.ROOT)),
                         inode=st.st_ino,mtime_ns=st.st_mtime_ns,bytes=0)
            data = dict(marker=entry,guard=stop.TRAVEL,qualified=False,sampler_complete=False,sampler_exit=143)
            inventory = Path(tmp)/"stop-inventory.json"
            inventory.write_text(json.dumps(data))
            with patch.object(stop,"TRAVEL_INVENTORY",sha(inventory.read_bytes())):
                self.assertEqual(stop.travel_record(),data)
                inventory.write_bytes(inventory.read_bytes()+b" ")
                with self.assertRaises(RuntimeError):
                    stop.travel_record()
                inventory.write_text(json.dumps(data))
                marker.rename(Path(tmp)/"retired")
                marker.touch()
                with self.assertRaises(RuntimeError):
                    stop.travel_record()

    def test_no_relabelling_a_gap_or_an_unsafe_observation(self):
        raw = ("utc,s,cpu,state,temp,free,worker,util,bandwidth,power,foreign,locked,"
               "core_guard,core_worker,throttle_guard,throttle_worker,hold\n")
        for at,t,state in (("02.800",.01,"run"),("03.300",.51,"rest"),("03.800",1.01,"abort")):
            raw += (f"2026-12-17T00:00:{at}+00:00,{t},55,{state},46,7000,160,35,5,11,"
                    "0,0,41,52,0,0,0\n")
        metrics = dict(paced=True, light=True, samples=3, rest_s=.5, peak_cpu_C=55.,
                       peak_gpu_C=46, peak_activity_pct=35, peak_worker_MiB=160,
                       min_free_MiB=7000, peak_W=11, max_interval_ms=500,
                       observed_worker_samples=3, elapsed_s=1.1, exit=-9)
        t = datetime.fromisoformat("2026-12-17T00:00:03.700+00:00").timestamp()
        key = stop.TRAVEL
        record = dict(marker=dict(mtime_ns=int(t*1.e9)),guard_rows=3)
        guard = stop.JOBS/"device"/("cloth-garment-friclong-full-resume-"+key[8:]+".csv")
        manifest = {guard:sha(raw.encode())}
        with patch.object(stop,"travel_record",return_value=record), \
             patch.object(stop,"travel_files",return_value=manifest):
            self.assertEqual(stop.abort_rows(raw.encode(),metrics,key=key)[-1]["state"],"abort")
            with self.assertRaises(RuntimeError):
                stop.abort_rows(raw.encode(),metrics,key="physics-"+"0"*32)
            with self.assertRaises(RuntimeError):
                stop.abort_rows(raw.replace(",41,52",",42,52").encode(),metrics,key=key)
            for delta in (-.6,.2):
                record["marker"]["mtime_ns"] = int((t+delta)*1.e9)
                with self.assertRaises(RuntimeError):
                    stop.abort_rows(raw.encode(),metrics,key=key)
            record["marker"]["mtime_ns"] = int(t*1.e9)
            for new in (raw.replace(",41,52",",76,52"),raw.replace(",41,52",",41,76"),
                        raw.replace("03.800","05.800"),raw.replace(",52,0,0,0",",52,0,1,0")):
                manifest[guard] = sha(new.encode())
                with self.assertRaises(RuntimeError):
                    stop.abort_rows(new.encode(),metrics,key=key)


class CombinedLong(TestCase):
    def test_no_repeats_or_full(self):
        name = combo.CELL
        self.assertEqual(garment_epoch.REGISTERED,garment_epoch.PAIR_ORDER+(("grip",name),))
        self.assertIs(garment_epoch.pair_for(name),combo)
        for stage, prior in (("full",[]),("grip",[{}])):
            with self.assertRaises(RuntimeError):
                garment_epoch.reach_admit(name,stage,prior)
        guard = "cloth-garment-combinedlong-grip-resume-"+"a"*32+".csv"
        self.assertEqual(stop.folder(guard).name,"physics-"+"a"*32)
        with self.assertRaises(RuntimeError):
            stop.folder(guard.replace("grip","full"))
        with self.assertRaises(RuntimeError):
            isolated_device.command("probe-"+"a"*32,"full",name)
        self.assertIn("device_pacing.py",isolated_device.sources(None,name))

    def test_single_law_and_restore(self):
        prior = cuff_face.law("friclong")
        params = dict(face_mu=.78,stiffness=5.e7,layer_mu=.35,damping=.35,friction=.4)
        a = SimpleNamespace(name=combo.CELL,c=dict(params),config=dict(params),
                            record=dict(cell=combo.CELL,control="long1",textile_hand=combo.law(combo.CELL)))
        with combo.material():
            b = cuff_face.contact(a)
            self.assertEqual(b.c,dict(params,face_mu=.975,stiffness=4.e7))
            self.assertEqual(a.c,params)
            a.record["control"] = "short1"
            with self.assertRaises(RuntimeError):
                cuff_face.contact(a)
        self.assertEqual(prior,cuff_face.law("friclong"))
        self.assertNotIn(combo.CELL,cuff_face.PARENTS)
        with self.assertRaises(RuntimeError):
            combo.law("friclong")
