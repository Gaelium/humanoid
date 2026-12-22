"""G8 transfer on two changed mugs. A live controller receives only camera-derived data."""
import json
import math
import os
from pathlib import Path
import re
import sys
import time
from unittest.mock import patch

from . import combine, frozen, join, place, side_action
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

BATCH = "cxplace03"
OUT = JOBS/BATCH
CELLS = ("both","item")
FILES = ("MUG_RETURN.md","mug_return.py","stem_warp.py","side_action.py",*place.FILES)
ORIGINAL = "4dd27fa4f77f3d97471d0f558112462fb0e643629a04bd0082dd86e6491ded54"


def resolve(name):
    require(name in ("mugboth","mugitem"))
    return name[3:]


def original(cell):
    from cxsense.audit import score
    from . import replay
    require(cell in CELLS)
    base = ROOT/".local/cxsense/cxview02"
    summary = read(ROOT/"cxsense/cxview02.json")
    records = read(base/"rows.jsonl")
    require(sha(summary)==ORIGINAL and sha(records)==json.loads(summary)["rows_sha256"])
    row, = (r["methods"]["S"] for r in map(json.loads,records.splitlines())
            if r["task"]=="mug" and r["cell"]==cell)
    require(row["task"]=="mug" and row["cell"]==cell and row["mode"]=="S"
            and row["seed"]==610420 and score(row)==row["credited"]==int(cell=="item")
            and row["events"]==(["slip"] if cell=="both" else [])
            and row["metrics"]["initial_sha256"]==row["initial_sha256"]
            and not row["metrics"]["interference"] and row["frame_assets_sha256"]==row["assets_sha256"])
    replay.unpack(base,row)
    return row


def assert_estimate(control,estimate):
    require(control.keys()==estimate.keys() and "yaw" in control and control["item"]=="mug"
            and all(estimate[k]==control[k] for k in control if k!="yaw"),"Changed more than yaw")
    require(control["tire"]==.68 and control["mu"]==.50 and control["yaw"]!=estimate["yaw"]
            and all(type(v) in (int,float) and -math.pi<=v<=math.pi
                    for v in (control["yaw"],estimate["yaw"])),"Invalid directed yaw")


def observer(xml,mu):
    """Project only the two wheel coefficients on a copy. No true room field reaches the planner."""
    physical = combine.robot(xml)
    assumed_xml = side_action.conditioned(xml,mu,.68)
    expected = combine.robot(assumed_xml)
    require(combine.robot(side_action.conditioned(assumed_xml,.68,mu))==physical)
    return dict(machine=physical,planning=expected,tire=mu,assumed=.68)


def scene(cell):
    import mujoco as mj
    from robot import home_view
    require(mj.__version__=="3.3.7" and cell in CELLS and OUT.resolve()==OUT)
    registered = join.sources(join.FILES)
    registered.update(subset=frozen.activate(),trial={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                      controls=ORIGINAL)
    from fable import g7, sight, hardware, world
    row = original(cell)
    spec, = sight.requests(["mug"],[cell])
    case = sight.inherited(spec,"S")
    room = home_view.environment(case)
    ident = combine.inspect(case,room)[0]
    xml = hardware.build(world.settings(case,room),world.stub_plan())[3]
    machine = observer(xml,room["tire"])
    require(ident["machine"]==machine["machine"] and row["seed"]==ident["seed"]==case["seed"]
            and sha(xml.encode())==ident["assets"]==row["assets_sha256"] and case["sense_sides"]
            and case["camera_mount"]=="right" and ident["initial"]==row["initial_sha256"]
            and row["room"]==ident["scene"] and spec["index"]==row["index"])
    return spec,case,room,row,g7.plain(dict(source=registered,binding=ident,machine=machine))


def control(cell):
    import numpy as np
    from robot import depth_pose,home_view
    from robot.ledger import canonical
    start = time.time()
    spec,case,room,old,identity = scene(cell)
    from fable import g7,sight
    frame = sight.observe(case,room)
    image,cam = frame["image"],frame["camera"]
    require(cam==home_view.calibration("right") and frame["assets_sha256"]==old["frame_assets_sha256"]
            and frame["initial_sha256"]==old["initial_sha256"] and
            frame["image_sha256"]==old["image_sha256"]==sha(image.astype("<u2").tobytes()))
    baseline,_ = sight.estimate("mug",cam,image,sides=True)
    require(g7.plain(baseline)==old["estimate"])
    brief = sight.brief(case)
    log = dict(batch=BATCH,case=cell,**identity,brief=brief,image=frame["image_sha256"],
               cloud=sha(cam.cloud(image).tobytes()),start=start,refused=True,baseline=dict(
               success=bool(old["credited"]),drift_mm=old["metrics"]["drift_mm"],tape=old["tape"]["sha256"],
               angle_deg=old["handle_error_deg"],yaw=old["estimate"]["yaw"]))
    try:
        estimate,note = combine.direct("mug",cam,image)
    except depth_pose.Unseen as exc:
        return dict(log,reason=str(exc),stop=time.time()),None
    estimate = g7.plain(estimate)
    try:
        assert_estimate(old["estimate"],estimate)
    except RuntimeError:
        changed = sorted(k for k in old["estimate"].keys()|estimate.keys()
                         if k not in old["estimate"] or k not in estimate or old["estimate"][k]!=estimate[k])
        return dict(log,reason="intervention_not_yaw_alone",changed=changed,stop=time.time()),None
    require(note["direction"]=="direct_stem" and not note["second"])
    with combine.plans(identity["machine"]["planning"],fast=True) as plans,place.proposed() as chosen:
        skill,program,info = sight.plan(brief,estimate,{})
    plan, = plans
    require(plan["calls"]==info["checks"] and plan["input_sha256"]==sha(canonical(estimate).encode()))
    tire = identity["machine"]["tire"]
    require(combine.robot(side_action.conditioned(skill.w.xml,.68,tire))==identity["machine"]["machine"])
    log.update(reference=plan,estimate=estimate,votes=note["votes"],proposed=chosen)
    if program is None or not 0.<program.effort<=9.:
        return dict(log,reason="path" if program is None else "force",stop=time.time()),None
    require(program.check["feasible"] and len(chosen)==1 and program.effort==plan["force_N"])
    data = place.samples(skill.w,program)
    log.update(frames=len(data["pose"])//2,pairs=len(data["first"]),
               nearest_mm=float(1000.*data["reference"].min()),refused=False,stop=time.time())
    return g7.plain(log),dict(data,image=np.asarray(image))


def prepare(cell):
    import numpy as np
    require(cell in CELLS and not (OUT/cell).exists())
    if cell=="item":
        require((OUT/"both/control.json").is_file())
    record,arrays = control(cell)
    from fable import g7
    folder = OUT/cell
    folder.mkdir(mode=0o700,parents=True)
    if arrays is not None:
        path = folder/"estimated.npz"
        with path.open("xb") as f:
            np.savez(f,**arrays)
        record["data"] = sha(read(path))
    save(folder/"control.json",g7.plain(record))
    print(cell,record.get("reason","planned"),record.get("nearest_mm"),record.get("votes"),
          record.get("reference",{}).get("force_N"),sha(read(folder/"control.json")))


def checked_gpu(key,*,live):
    from . import thermal_epoch as epoch
    from .gpu_usage import measure
    require(re.fullmatch("warp-[0-9a-f]{32}",key))
    folder = epoch.BASE/key
    meta = json.loads(read(folder/"start.json"))
    entry = json.loads(read(folder/"result.json"))
    work = entry["work"]
    require(meta["task"]==entry["task"]=="stem"+work["cell"] and work["cell"] in CELLS and
            work["batch"]==BATCH and measure(key)["steps"]==work["steps"]==1)
    if live:
        require(meta["proof"]["counters"]==epoch.counters()[1] and meta["proof"]["boot_sha256"]==epoch.boot())
    return match_control(work,meta)


def match_control(a,meta):
    cell = a["cell"]
    require(cell in CELLS)
    raw = read(OUT/cell/"control.json")
    ctl = json.loads(raw)
    require(ctl["batch"]==BATCH and ctl["case"]==cell and sha(raw)==a["control"] and not ctl["refused"]
            and all(meta["files"][k]==ctl["source"]["trial"][k]==sha(read(ROOT/"cx"/k)) for k in FILES))
    require(ctl["data"]==sha(read(OUT/cell/"estimated.npz")) and a["estimate"]==ctl["estimate"]
            and a["command"]==ctl["reference"]["command"] and a["image"]==ctl["image"]
            and a["cloud"]==ctl["cloud"] and a["stem"]["votes"]==ctl["votes"]
            and a["stem"]["repeat"] and a["stem"]["exact"] and 0.<ctl["reference"]["force_N"]<=9.
            and a["stem"]["angle"]==ctl["estimate"]["yaw"] and a["heading"]=="direct_stem"
            and a["stem"]["votes"]>=max(12,3*a["stem"]["rival"]) and a["stem"]["z_span_m"]>=.020
            and a["boxes"]==2*ctl["frames"]*ctl["pairs"])
    expected = bool(a["stable"] and a["ik_ok"] and a["box_check"]["passed"] and
                    a["minimum_check"]["passed"] and not a["omitted"] and a["clear_8mm"]
                    and a["selected_valid"])
    require(expected==a["approved"])
    return ctl,a


def decision(cell,*,live):
    require(cell in CELLS)
    d = json.loads(read(OUT/cell/"decision.json"))
    ctl,a = checked_gpu(d["key"],live=live)
    require(d["eligible"] and a["approved"] and cell==a["cell"])
    return d["key"],ctl,a


def dispatch(cell,folder,name):
    from cxsense.transfer_checks import command
    from robot.ledger import canonical
    from robot import home_view
    from . import replay
    key,ctl,work = decision(cell,live=True)
    spec,_,_,old,identity = scene(cell)
    from fable import sight,g7
    require(all(ctl[k]==v for k,v in identity.items()) and resolve(name)==cell)
    expected = ctl["machine"]["planning"]
    seen = []
    def estimate(task,camera,image):
        require(task=="mug" and camera==home_view.calibration("right") and not seen
                and sha(image.astype("<u2").tobytes())==work["image"])
        seen.append(work["image"])
        return work["estimate"],dict(direction="direct_stem",votes=work["stem"]["votes"],device=key)
    plan = sight.plan
    def checked(brief,room,options):
        require(brief==ctl["brief"] and not options and
                sha(canonical(g7.plain(room)).encode())==ctl["reference"]["input_sha256"])
        skill,program,info = plan(brief,room,options)
        require(program is not None and program.check["feasible"] and chosen==ctl["proposed"] and
                program.effort==ctl["reference"]["force_N"] and
                sha(command(program,dict(brief=brief,machine=expected)).encode())==work["command"])
        return skill,program,info
    with place.proposed() as chosen,patch.object(combine,"direct",estimate),patch.object(sight,"plan",checked):
        # Only the planner model identity crosses this check. Score against the original plant below.
        row,plans,tape = join.donor(spec,"i",dict(machine=expected),folder,name)
    values = join.summarize(row,identity["binding"],plans,tape)
    require(seen==[values["image"]] and plans[0]["command"]==work["command"] and
            row["estimate"]==work["estimate"] and tape and row["cell"]==cell)
    assert_estimate(old["estimate"],row["estimate"])
    replay.unpack(folder,dict(tape=tape,duration=values["seconds"]))
    save(folder/"observation.json",g7.plain(dict(raw=row,tape=tape,plans=plans)))
    return g7.plain(dict(cell=cell,**identity,decision=key,observation=sha(read(folder/"observation.json")),
                         tape=tape,plans=plans,values=values))


def trial(folder,name):
    return dispatch(resolve(name),folder,name)


def verify(cell):
    from . import replay,twin,twin_read
    name = "mug"+cell
    path, = twin.BASE.glob(name+"-*/end.json")
    folder = path.parent
    guard,d = twin_read.measured(folder)
    key,ctl,work = decision(cell,live=False)
    *_,old,identity = scene(cell)
    data = read(folder/"observation.json")
    obs = json.loads(data)
    row = obs["raw"]
    require(guard["name"]==name and guard["schedule"]=="isolated-1:7" and d["batch"]==BATCH
            and d["cell"]==cell and d["human_interventions"]==0 and sha(data)==d["observation"]
            and d["decision"]==key and all(ctl[k]==d[k]==v for k,v in identity.items())
            and all(obs[k]==d[k] for k in ("tape","plans")) and row["estimate"]==work["estimate"]
            and row["image_sha256"]==old["image_sha256"] and d["plans"][0]["command"]==work["command"])
    assert_estimate(old["estimate"],row["estimate"])
    require(join.summarize(row,d["binding"],d["plans"],d["tape"])==d["values"])
    replay.unpack(folder,dict(tape=d["tape"],duration=d["values"]["seconds"]))
    return dict(**d,guard=guard,baseline=ctl["baseline"],control=work["control"])


if __name__=="__main__":
    from . import cool
    args = sys.argv[1:]
    if len(args)==1 and re.fullmatch(r"mug(both|item)-[a-f0-9]{32}",args[0]):
        join.execute(args[0],BATCH,resolve,trial,"cx.mug_return")
    else:
        require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
                and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv")
        inner = args[:1]==["checked"]
        op,token = args[1:] if inner else args
        require((op in ("prepare","report") and token in CELLS) or
                (op=="approve" and re.fullmatch("warp-[0-9a-f]{32}",token)))
        if not inner:
            cool.MODULES += ("cx.mug_return",)
            sys.argv[1:] = ["--light","cx.mug_return","checked",op,token]
            cool.main()
        elif op=="prepare":
            prepare(token)
        elif op=="report":
            print(json.dumps(verify(token),indent=2,allow_nan=False))
        else:
            ctl,a = checked_gpu(token,live=True)
            save(OUT/a["cell"]/"decision.json",dict(key=token,eligible=a["approved"]))
            print(a["cell"],"eligible",a["approved"])
