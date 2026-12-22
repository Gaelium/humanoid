"""Apply the registered garment wall-rest ladder only after an audited isolated qualification."""
from collections import defaultdict
from pathlib import Path
import re
import time

from . import epoch_read, garment_epoch, garment_rule, isolated_device, thermal_epoch
from .co_report import read
from .co_run import require
from .feed import save
from .reference import ROOT, sha

BASE = thermal_epoch.BASE
FILES = ("device_pacing.py","garment_rule.py","device_evidence.py","cloth_review.py")


def caps():
    """Observe the owner's cap. This code has no hardware write path."""
    root = Path("/sys/devices/system/cpu")
    limits = [int((root/f"cpu{i}"/"cpufreq/scaling_max_freq").read_text()) for i in range(32)]
    require(limits == [4500000]*16+[4100000]*16, "Review a changed frequency policy before increasing work")


def admission(audit,proof):
    """Acceleration always requires a completed, qualified full motion."""
    return _receipt(audit,proof,"full")


def _receipt(audit,proof,stage):
    """Bind to one completed frame audit, device clock and worker-specific thermal receipt."""
    from . import cloth_review
    require(re.fullmatch("audit-[0-9a-f]{32}",audit))
    folder = BASE/audit
    require(folder.resolve() == folder and not (folder/"stopped.json").exists())
    end = garment_epoch.load(folder/"end.json")
    for name in ("start.json","audit.json","result.json","jobs.json"):
        epoch_read.checked(folder,name,end["files"][name])
    source = garment_epoch.load(folder/"start.json")["source"]
    require(source == cloth_review.selection(source["key"]) and end["status"] == 0
            and garment_epoch.load(folder/"audit.json")["matching_scores"])
    device = BASE/source["key"]
    record = garment_epoch.load(device/"review.json")
    terminal = garment_epoch.load(device/"end.json")
    require(record["qualified"] and record["complete_minutes"] >= 30 and record["seconds"] >= 1800.
            and record["stage"] == source["stage"] == stage and record["native"] is None and not record["failed_minutes"]
            and record["observed_cpu_pct"] <= 12.5 and record["process"]["peak_sm_pct"] > 0
            and not record["process"]["missing_minutes"] and not record["process"]["missing_last_five"]
            and record["boot_sha256"] == proof["boot_sha256"] == end["boot_sha256"]
            and terminal["counters"] == proof["counters"] == end["counters"]
            and terminal["stop"] < end["stop"] and record["max_gap_s"] <= 1.
            and len(record["minutes"]) == record["complete_minutes"] and len(record["final_five"]) == 5
            and all(thermal_epoch.quiet_minute(w) for w in
                    [record["full"],*record["minutes"],*record["final_five"]]))
    require(sha(read(device/"clock.csv")) == terminal["clock"]["sha256"] and
            sha(read(ROOT/".local/review"/(source["key"]+"-worker.jsonl"))) == record["worker_sha256"])
    return dict(audit=audit,device=source["key"],receipt=source["review"],end=sha(read(folder/"end.json")))


def authorize(token,proof,*,replay=False):
    """Bind a fixed full run to both independently reviewed isolated qualifications."""
    fixed = re.fullmatch(isolated_device.FIXED,token)
    if not fixed:
        return admission(token,proof)
    audit, room = fixed.groups()
    grip = _receipt(audit,proof,"grip")
    source = BASE/grip["device"]
    device = garment_epoch.load(source/"end.json")
    origin = garment_epoch.load(source/"start.json")
    review = garment_epoch.load(BASE/audit/"start.json")
    checked = garment_epoch.load(BASE/audit/"end.json")
    require(sha(read(source/"start.json")) == device["files"]["start.json"] and
            origin["proof"] == proof and origin["stage"] == "grip" and
            origin["cell"] == review["source"]["cell"] and origin["ratio"] == 7. and
            "pacing" not in origin and review["trace"] == proof["trace"] and
            review["counters"] == proof["counters"] and
            garment_epoch.load(BASE/audit/"audit.json")["frames"] == 296)
    path, start, end = epoch_read.headers(room)
    cpu = garment_epoch.load(path/"review.json")
    require(cpu["guard"] == room and cpu["end_sha256"] == sha(read(path/"end.json")) and
            cpu["boot_sha256"] == start["lease"]["boot_sha256"] == proof["boot_sha256"] and
            cpu["work"] == end["work"] and start["trace"] == proof["trace"] and
            cpu["qualified"] and end["summary"]["qualified"] and
            end["summary"]["complete_minutes"] >= 30 and not end["summary"]["failed_minutes"] and
            end["counters"] == proof["counters"] and checked["stop"] < start["start"])
    digest = sha(read(path/"review.json"))
    if not replay:
        require(epoch_read.admit(room) == dict(room=room,boot_sha256=proof["boot_sha256"],
                counters=proof["counters"],proof=digest,trace=proof["trace"]) and end["stop"] < time.time())
    return dict(fixed7=token,grip=grip,room=room,receipt=digest,stop=end["stop"])


class Ramp:
    """Pace only the GPU feeder wall clock. The independent measured CPU budget stays at 1:7."""
    def __init__(self,*,fixed=False):
        self.rule = garment_rule.Recovery()
        self.rule.ratio = self.rule.opening = 7.
        self.fixed = fixed
        self.rows = []

    def sample(self,t,package,lane,paused,off,gpu,free,allocation,fresh):
        self.rows.append(dict(t=t,package=package,worker=lane,paused=paused,off=off))
        line = self.rule.sample(t,package,lane,paused,gpu,free)
        if self.fixed:
            require(self.rule.ratio == 7., "Fixed qualification cannot promote")
        if line is None:
            return
        times = [r["t"] for r in self.rows]
        window = thermal_epoch.weighted_window(self.rows,times,times[0],times[-1])
        # An idle or contended minute cannot contribute to a faster setting.
        eligible = (not self.fixed and fresh is not None and fresh <= times[0] and allocation > 0 and
                    thermal_epoch.quiet_minute(window) and window["run_s"] >= 3.)
        if not eligible:
            self.rule.cool = 0
            self.rule.ratio = self.rule.opening = max(line["before"],line["after"])
        line.update(cool=self.rule.cool,after=self.rule.ratio,eligible=eligible,
                    other=window["other"],weighted_p95=window["p95_C"])
        self.rows.clear()
        return line


def first_exchange(folder,meta):
    binding = meta["binding"]
    return garment_epoch.load(folder/"fresh.json")["utc"]-binding["utc"]+binding["monotonic"]


class Meter(isolated_device.Meter):
    def __init__(self,nv,dev,clock,folder,*,fixed=False):
        super().__init__(nv,dev,clock)
        self.folder = folder
        self.ramp = Ramp(fixed=fixed)
        self.fresh = None

    def observe(self,now,temp,worker,paused,load,gpu):
        super().observe(now,temp,worker,paused,load,gpu)
        row = self.clock.recent[-1]
        if self.ramp.rule.first is not None and now-self.ramp.rule.first >= 60.:
            caps()
            if self.fresh is None and (self.folder/"fresh.json").exists():
                self.fresh = first_exchange(self.folder,garment_epoch.load(self.folder/"start.json"))
        line = self.ramp.sample(now,temp,row["worker"],paused,row["off"],gpu["temp"],gpu["free"],
                                gpu["worker"],self.fresh)
        self.ratio = self.ramp.rule.ratio
        if line is not None:
            save(self.folder/f"window-{line['minute']:04d}.json",line)


def measured(step,marks):
    """Measure completed 200-exchange spans without changing signs, feedback or physics."""
    def wrapped(watch,tick,shell):
        if not marks:
            marks.append([tick-1,time.monotonic()])
        result = step(watch,tick,shell)
        if result and (tick%200 == 0 or tick == 71719):
            marks.append([tick,time.monotonic()])
        return result
    return wrapped


def rates(marks,changes):
    """Never charge a span straddling a wall change to a single level."""
    totals = defaultdict(lambda:dict(seconds=0.,exchanges=0))
    index,ratio = 0,7.
    for (i,begin),(j,stop) in zip(marks,marks[1:]):
        require(0 < j-i <= 200 and begin < stop)
        while index < len(changes) and changes[index][0] <= begin:
            ratio = changes[index][1]
            index += 1
        label = "mixed" if index < len(changes) and changes[index][0] < stop else str(int(ratio))
        totals[label]["seconds"] += stop-begin
        totals[label]["exchanges"] += j-i
    for values in totals.values():
        values["shell_steps_s"] = 60.*values["exchanges"]/values["seconds"]
    return dict(totals)


def verify(folder,clock,device,meta,result):
    """Reconstruct every promotion or fallback from the two existing clocks."""
    proof = meta["pacing"]
    fixed = "fixed7" in proof
    token = isolated_device.registration(meta)
    require(proof == authorize(token,meta["proof"],replay=True))
    stop = proof["stop"] if fixed else garment_epoch.load(BASE/proof["audit"]/"end.json")["stop"]
    require(stop < meta["binding"]["utc"] and meta["stage"] == "full")
    fresh = garment_epoch.load(folder/"fresh.json")
    first = first_exchange(folder,meta)
    replay = Ramp(fixed=fixed)
    changes = []
    requested = 7.
    for r,d in zip(clock,device,strict=True):
        # device.supervise consumes the last observation just before taking a new one.
        if replay.rule.ratio != requested:
            requested = replay.rule.ratio
            changes.append([r["t"],requested])
        line = replay.sample(r["t"],r["package"],r["worker"],r["paused"],r["off"],
                             d["temp"],d["free"],d["worker"],first)
        if line is not None:
            require(line == garment_epoch.load(folder/f"window-{line['minute']:04d}.json"))
    require(len(list(folder.glob("window-*.json"))) == replay.rule.count)
    require(not fixed or (not changes and requested == 7.))
    if result is None:
        require((folder/"stopped.json").is_file() and not (folder/"end.json").exists())
        return
    marks = result["marks"]
    require([i for i,_ in marks] == [fresh["tick"]-1,*range(fresh["tick"]+199,71719,200),71719]
            and clock[0]["t"] <= marks[0][1] < marks[-1][1] <= clock[-1]["t"]
            and abs(marks[0][1]-first) <= 1.)
    return dict(minutes=replay.rule.count,changes=changes,rates=rates(marks,changes),cpu_rest_ratio=7.)
