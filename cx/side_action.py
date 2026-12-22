"""Strict dual identity check for the two public G9 traction conditions. Observer copies only."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch
import xml.etree.ElementTree as ET

from . import combine, interactions, join, join_recovery, twin
from .co_report import read
from .co_run import require
from .reference import ROOT, sha

DATA = ROOT/"cx/results/cxjoin02_side_conditions.json"
DIGEST = "c3dd9ef5886d00437ada20c5000ec0fd0404380c9f1a77c6d4a1b7204f48eda3"
CAPTURE = "5b651600081f4b92bed5d7d97b4d356fa8abf6b7bedd7b950d7748ec0e785194"
STOP = "joinwatch9s-b044230c3bb24f4786711157832572d1"
TRACK = {"lefttire":"left","righttire":"right"}
MU = {9:0.7308981,11:0.5789617}
raw_robot = combine.robot


def reference():
    content = read(DATA)
    require(sha(content) == DIGEST and sha(read(ROOT/"cx/side_condition.py")) == CAPTURE)
    data = json.loads(content)
    require(data["dynamics_steps"] == 0 and len(data["rows"]) == 4)
    return data


def spec(name):
    if name.startswith("cross"):
        panel,idx,code = interactions.job(name)
        require(panel == "watch")
        code = {"x":"m","y":"f"}[code]
    else:
        idx,code = join_recovery.job(name)
        require(code != "k")
    require(idx in (9,10,11,12))
    index = 9 if idx in (9,10) else 11
    if code not in ("m","f"):
        code = "s"
    row, = [r for r in reference()["rows"] if (r["index"],r["code"]) == (index,code)]
    require(row["environment"] == MU[index] and row["estimate"] == .68
            and row["differences"] == [["geom",k,"friction",triplet(MU[index]),triplet(.68)] for k in TRACK])
    return row


def triplet(friction):
    return f"{friction} .002 .0001"


def conditioned(xml, before, after):
    """Build a detached witness. No element of the planning or dynamics model is mutable here."""
    tree = ET.fromstring(xml)
    base, = tree.findall("./worldbody/body[@name='base']")
    for tire,side in TRACK.items():
        wheel, = base.findall(f"./body[@name='{side}']/geom[@name='{tire}']")
        require(wheel.get("friction") == triplet(before))
        wheel.set("friction", triplet(after))
    return ET.tostring(tree,encoding="unicode")


def prove(xml, row):
    raw = raw_robot(xml)
    require(raw == row["plan"])
    copy = conditioned(xml,row["estimate"],row["environment"])
    physical = raw_robot(copy)
    require(physical == row["actual"]["machine"] and physical != raw)
    back = conditioned(copy,row["environment"],row["estimate"])
    require(raw_robot(back) == raw)
    return dict(planning_machine=raw, machine_at_room_traction=physical,
                assumed=row["estimate"], room=row["environment"], checked_both_directions=True)


@contextmanager
def installed(row):
    """Retain the unmodified planning digest and independently verify the conditional comparison."""
    original = combine.plans
    captured = []

    def observe(xml):
        proof = prove(xml,row)
        captured.append(proof)
        return proof["planning_machine"]

    @contextmanager
    def plans(machine, *, fast):
        require(not captured and machine == row["actual"]["machine"])
        # The original recorder checks the raw camera-planning model exactly.
        # Its return value and command label use that raw digest.
        output = []
        with original(row["plan"],fast=fast) as logs, patch.object(combine,"robot",observe):
            yield output
        for entry,proof in zip(logs,captured,strict=True):
            require(entry["machine"] == proof["planning_machine"]
                    and machine == proof["machine_at_room_traction"])
            output.append(dict(entry, machine=proof["machine_at_room_traction"], condition=proof))

    with patch.object(combine,"plans",plans):
        yield


def verify(name, data):
    row = spec(name)
    require(data["binding"] == dict(row["actual"],source_room=row["actual"]["scene"])
            and data["values"]["image"] == row["frame"] and data["source"]["subset"] == reference()["subset"]
            and data["traction_reference"] == DIGEST)
    for p in data["plans"]:
        require(p["machine"] == row["actual"]["machine"] and p["condition"] == dict(
            planning_machine=row["plan"], machine_at_room_traction=p["machine"], assumed=.68,
            room=row["environment"], checked_both_directions=True))


def trial(folder,name):
    from . import isolated_join, isolated_read
    header = json.loads(read(folder/"start.json"))
    require(header["condition"] == isolated_join.condition(name) and header["condition"])
    isolated_read.reviewed_stop(twin.BASE/STOP)
    module = interactions if name.startswith("cross") else join_recovery
    with installed(spec(name)):
        data = module.trial(folder,name)
    data["traction_reference"] = DIGEST
    verify(name,data)
    return data


def controls():
    """Recreate all four robot pairs and test the comparison before admitting another session."""
    from . import frozen, forward, side_condition
    data = reference()
    require(frozen.activate() == data["subset"])
    with forward.installed():
        for row in data["rows"]:
            calls = []
            def spy(xml):
                digest = raw_robot(xml)
                if digest == row["plan"]:
                    before = sha(xml.encode())
                    calls.append(prove(xml,row))
                    require(sha(xml.encode()) == before)
                return digest
            with patch.object(combine,"robot",spy):
                require(side_condition.first_look(row["index"],row["code"]) == row)
            require(len(calls) == 1)


def review():
    from . import epoch_read, isolated_read, join_watch_read, thermal_epoch
    from .feed import save
    controls()
    f = twin.BASE/STOP
    require({p.name for p in f.iterdir()} == {"stopped.json","start.json","thermal.csv","stderr.log","stdout.log"})
    failure = read(f/"stopped.json")
    require(sha(failure) == "c1775b283fef2de1f9e431f87335e6e114f46392a4939b9ce7ba10656bd60dca")
    meta = json.loads(failure)
    require(meta["error"] == "Failed integrated worker, inspect preserved start")
    files = {n:epoch_read.checked(f,n,h) for n,h in meta["files"].items()}
    require(not files["stdout.log"] and files["stderr.log"].rstrip().endswith(
        b"RuntimeError: Planning and physical robot declarations disagree"))
    start = json.loads(files["start.json"])
    session = thermal_epoch.BASE/start["session"]
    halted = read(session/"stopped.json")
    require(sha(halted) == "b4e0b801c431f0483090d499f15780c645c8751c89edd302e53059401d137611"
            and json.loads(halted)["clock"] == meta["clock"])
    prior, = json.loads(halted)["completed"]
    checkpoint = join_watch_read.verified(twin.BASE/prior)
    row = spec("joinwatch9s")
    require(checkpoint["name"] == "joinwatch9k" and checkpoint["values"]["image"] == row["frame"]
            and checkpoint["binding"] == dict(row["actual"], source_room=row["actual"]["scene"]))
    samples = isolated_read.observation(f,start,meta)
    duty = epoch_read.transitions(f)
    t = [r["t"] for r in samples]
    clock = thermal_epoch.weighted_window(samples,t,t[0],t[-1])
    require(0 < meta["stop"]-start["start"] < 33. and duty["peak_C"] == 63.
            and duty["unsuspended_pct"] <= 12.5 and abs(duty["logged_s"]-meta["stop"]+start["start"]) < 1.
            and abs(clock["run_s"]-duty["logged_s"]+duty["suspended_s"]) < 1.)
    end = json.loads(read(twin.BASE/prior/"end.json"))
    record = dict(folder=STOP, stopped_sha256=sha(failure), session=start["session"],
                  session_stop_sha256=sha(halted), sealed=prior, checkpoint_result=end["files"]["result.json"],
                  condition_sha256=DIGEST, source_sha256=CAPTURE, duty=duty, samples=len(t),
                  peak_package_C=clock["peak_C"], peak_lane_C=max(r["worker"] for r in samples),
                  elapsed_s=meta["stop"]-start["start"], after_checkpoint_s=json.loads(halted)["stop"]-end["stop"],
                  credited=False,resume=True,reason="Pre-motion observer stopped on two wheel friction fields. "
                  "Both raw models and the conditioned hardware match the independently verified side fixture. "
                  "Use the exact dual comparison on a fresh s attempt. Preserve the completed k and all stop costs.")
    save(f/"review-stop.json",record)
    require(isolated_read.reviewed_stop(f) == meta)
    print(json.dumps(record,sort_keys=True))


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    if args[-1] == "review":
        require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
                and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
        if args == ["review"]:
            cool.MODULES += ("cx.side_action",)
            sys.argv[1:] = ["--light","cx.side_action","checked","review"]
            cool.main()
        else:
            require(args == ["checked","review"])
            review()
    else:
        key, = args
        require("-" in key)
        module = interactions if key.startswith("cross") else join_recovery
        join.execute(key,module.BATCH,module.job,trial,"cx.side_action")
