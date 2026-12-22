"""CPU readback contract. Fixtures never start a device or modify a study."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from cx import cloth_review as review
from cx.reference import ROOT, sha


class FrameReview(TestCase):
    def test_match_original_reader_and_keep_cost_of_stops(self):
        root = ROOT/"cxcloth/results"
        label = "cxcloth15_short1_grip"
        proof = json.loads((root/"cxcloth15_setup.json").read_bytes())
        raw = (root/(label+".json")).read_bytes()
        jobs = json.loads((root/(label+"_jobs.json")).read_bytes())
        audit = json.loads((root/(label+"_audit.json")).read_bytes())
        source = dict(report=sha(raw),stage="grip",cell="short1",telemetry=jobs[-1]["guard_sha256"])
        with self.assertRaises(RuntimeError):
            review.agree(source, jobs, audit, raw, proof)
        # Exercise the new scheduling branch with a copy of measured numerical inputs.
        jobs[-1]["schedule"] = dict(registration="cxthermal22",mode="isolated",native=None)
        result = review.agree(source, jobs, audit, raw, proof)
        self.assertEqual(296,result["frames"])
        self.assertGreater(result["work"]["launches"],1)
        self.assertGreater(result["work"]["elapsed_s"],jobs[-1]["device"]["elapsed_s"])
        for change in (dict(frames=295),dict(events={"new":1}),dict(report_sha256="bad"),
                       dict(acquisition=-1),dict(chain_sha256="lost"),dict(matching_scores=False)):
            with self.assertRaises(ValueError):
                review.agree(source,jobs,dict(audit,**change),raw,proof)
        for change in (dict(telemetry="other"),dict(report="other")):
            with self.assertRaises(RuntimeError):
                review.agree(dict(source,**change),jobs,audit,raw,proof)

    def test_a_short_grip_can_be_audited_without_a_rate_claim(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            key = "physics-"+"f"*32
            folder = root/key
            folder.mkdir()
            (root/"long0").mkdir()
            raw = json.dumps(dict(cell=dict(cell="long0"),phase="grip")).encode()
            end = json.dumps(dict(guard_sha256="telemetry")).encode()
            receipt = dict(qualified=False, mode="device", batch="cxthermal22", guard=key,
                           end_sha256=sha(end), result=sha(raw), stage="grip",cell="long0",native=None)
            (root/"long0/grip.json").write_bytes(raw)
            (folder/"end.json").write_bytes(end)
            (folder/"review.json").write_text(json.dumps(receipt))
            with patch.object(review,"BASE",root), patch.object(review,"FOLDER",root):
                self.assertEqual("telemetry",review.selection(key)["telemetry"])
                for other in ("../"+key, "probe-"+"f"*32):
                    with self.assertRaises(RuntimeError):
                        review.selection(other)
                (folder/"stopped.json").write_text("{}")
                with self.assertRaises(RuntimeError):
                    review.selection(key)

    def test_independent_clock_and_five_whole_minutes(self):
        def line(t,paused=1):
            return f"{t},{1000+t},55,47,46,{paused},0.5\n".encode()
        prior = b"".join(line(i) for i in range(301))
        work = line(301,0)+line(302)
        minutes = review.epoch_lease.recent(review.isolated_read.decode(prior),300)
        start = dict(prefix={"samples":301},start=1300.5,minutes=minutes)
        self.assertEqual(2,review.confirm_clock(prior+work,start,1302.2)["samples"])
        for raw,stop in ((prior+line(301)+line(302),1302.2), (prior+work,1304.),
                         (prior.replace(line(41),line(41,0))+work,1302.2),
                         (prior+line(301,0)+line(303),1303.)):
            with self.assertRaises(RuntimeError):
                review.confirm_clock(raw,start,stop)
