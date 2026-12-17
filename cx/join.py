"""cxjoin01. Single-camera, delayed and instrumented complete mug transfers."""
from contextlib import ExitStack
import re
import resource
import sys
import time
from unittest.mock import patch

from . import combine,twin
from .co_run import require
from .feed import save
from .reference import CHECKPOINT,FABLE,ROOT,git,sha

BATCH = "cxjoin01"
CASES = [(layout,offset) for layout in ("table","counter","bench","bar") for offset in (-90,-45)]
MACHINES = {"m":"flatmixed","f":"cxforward"}
FILES = ("cx/join.py","cx/join.sh","cx/JOIN.md","cx/combine.py","cx/motion.py","cx/forward.py",
         "cx/frozen.py","cx/reference.py","cxsense/angles.py","cxsense/optics.py","cxsense/mug.py",
         "cxsense/rim.py","cxsense/tape.py","cxsense/transfer_checks.py","cxsense/audit.py","cx/replay.py")


def job(name):
    m = re.fullmatch("join([0-7])([ksiumf])",name)
    require(m and (int(m[1])<4 or m[2] in "ksi"),"Not a registered request")
    return int(m[1]),m[2]


def sources(files):
    require(not git("diff","--name-only",CHECKPOINT,"--","robot","scripts","scenes"))
    rev = git("rev-parse","HEAD").decode().strip()
    hashes = {}
    for file in files:
        p = ROOT/file
        require(p.resolve()==p and p.read_bytes()==git("show",rev+":"+file),"Commit registered inputs first")
        hashes[file] = sha(p.read_bytes())
    return dict(files=hashes,revision=rev,fable=FABLE,checkpoint=CHECKPOINT)


def checkpoint(case,folder,name):
    from robot import home_percept,home
    from cxsense.tape import Tape
    capture,models,plans = Tape(),[],[]
    caller = home_percept.policy
    def plan(c,d):
        record = {}
        answer = combine.record_time(record,caller,c,d)
        plans.append(record)
        return answer
    def film(tape,task,t,values,phase):
        if not models:
            models.append((task.m,task.plan.duration))
        tape.record(task,t,values,phase)
    row = {}
    with patch.object(home_percept,"policy",plan),patch.object(home,"film",film):
        home_percept.solve(case,row,capture=capture)
    d = row["metrics"]
    ran = bool(d["executed"])
    require(len(models)==int(ran) and len(plans)==int(d.get("estimate") is not None))
    outcome = dict(task=case["task"],executed=int(ran),passed=int(row["outcome"]=="pass"),
        image_sha256=d["image_sha256"],frame_assets_sha256=row["assets_sha256"],
        initial_sha256=d["initial_sha256"],room=d["room_sha256"],events=row["events"],
        estimate=d.get("estimate"),path_sha256=d.get("path_sha256"),screen_mm=None)
    film_info = None
    if ran:
        (model,duration), = models
        film_info = capture.save(model,folder/"tapes",name)
        chosen = d["stops"][d["selected"]]
        outcome.update(screen_mm=chosen["screen"]["mm"],duration=duration,metrics=d,assets_sha256=row["assets_sha256"])
    return outcome,plans,film_info


def validate_observation(row):
    """Fable uses error for both a pose-score mapping and a traceback string."""
    if "error" in row:
        score = row["error"]
        if not isinstance(score,dict):
            raise RuntimeError(str(score))
        require(isinstance(score.get("meets"),bool) and row.get("estimate") is not None and
                {"dx_mm","dy_mm","dz_mm","xy_mm","angle_deg","width_error_mm","size_error_mm"}<=score.keys(),
                "Invalid pose-score data")
    require("error" not in row.get("events",()) and "error" not in row.get("true_room",{}),
            "Scoring or execution failed")


def donor(case,code,ident,folder,name):
    from fable import execute,sight
    from cxsense.tape import record
    from robot import home_view
    def observe(c,d):
        # The donor's default view uses checkpoint geometry even for a hardware variant.
        # Supply the actual registered machine here, only on m and f.
        check,model,state = combine.inspect(c,d)
        require(ident==check and c["variant"]==MACHINES[code])
        camera,_,image = home_view.camera_frame(c,model,state)
        return dict(camera=camera,image=image,assets_sha256=check["assets"],initial_sha256=check["initial"],
                    image_sha256=sha(image.astype("<u2").tobytes()))
    def estimator(task,camera,image,sides):
        require(sides)
        return combine.direct(task,camera,image)
    options = {}
    with ExitStack() as cx:
        if code in MACHINES:
            options["variant"] = MACHINES[code]
            cx.enter_context(patch.object(sight,"observe",observe))
        if code!="s":
            cx.enter_context(patch.object(sight,"estimate",estimator))
        logs = cx.enter_context(combine.plans(ident["machine"],fast=code in "imf"))
        films = cx.enter_context(record(execute,folder/"tapes",name))
        row, = sight.attempt((case,["S"],options,BATCH))
    validate_observation(row)
    require(len(logs)==int(row.get("estimate") is not None) and len(films)==row["executed"])
    if logs:
        require(logs[0]["calls"]==row["checks"] and logs[0]["candidates"]==row["candidates"])
    return row,logs,films[0] if films else None


def summarize(row,ident,plans,tape):
    from cxsense import audit
    from cxsense.transfer_checks import channel
    require(row["frame_assets_sha256"]==ident["assets"] and row["initial_sha256"]==ident["initial"]
            and row["room"]==ident["scene"] and bool(tape)==bool(row["executed"]))
    validate_observation(row)
    credit = audit.score(row)
    require(credit==row.get("credited",credit))
    d = row.get("metrics",{})
    if tape:
        sent = channel(ident["seed"],row["duration"])
        require(d["initial_sha256"]==ident["initial"] and row["assets_sha256"]==ident["assets"]
                and d["final_sha256"] and all(sent[k]==d[k] for k in ("delay_ms","frames_lost")),
                "Mismatched scene or delayed control")
        require(len(plans)==1 and "interference" in d and row["path_sha256"])
    return dict(ran=bool(tape),credit=bool(credit),strict=bool(credit and not d["interference"]),
        contact=bool(d.get("interference")),events=row["events"],image=row["image_sha256"],
        seconds=row.get("duration",0.),path=row.get("path_sha256"),screen_mm=row.get("screen_mm"),
        plan_cpu_s=sum(r["cpu_s"] for r in plans),plan_wall_s=sum(r["wall_s"] for r in plans),
        metrics={key:d[key] for key in ("delay_ms","frames_lost","drift_mm","acquired_ms","tip_mm","end_mm",
                   "tilt_deg","final_sha256","speed_m_s","free","supported_s","rise_mm","wrist_Nm") if key in d})


def trial(folder,name):
    import mujoco as mj
    from cxsense import angles
    from . import frozen,forward,replay
    require(mj.__version__=="3.3.7")
    index,code = job(name)
    fix = sources(FILES)
    fix["subset"] = frozen.activate()
    from fable import sight,g7
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"]=="nominal"]
    override,world = angles.scene(*CASES[index])
    spec = dict(nominal,room_spec=world,seed=override["seed"])
    case = sight.inherited(spec,"S")
    require(all(case[k]==v for k,v in override.items()) and case["sense_sides"])
    if code in MACHINES:
        case["variant"] = MACHINES[code]
    with forward.installed():
        ident,_,_ = combine.inspect(case,world)
        elapsed = {}
        if code=="k":
            raw,plans,tape = combine.record_time(elapsed,checkpoint,case,folder,name)
        else:
            raw,plans,tape = combine.record_time(elapsed,donor,spec,code,ident,folder,name)
    save(folder/"observation.json",g7.plain(dict(raw=raw,plans=plans,tape=tape)))
    values = summarize(raw,ident,plans,tape)
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=raw["duration"]))
    return g7.plain(dict(source=fix,index=index,code=code,case=CASES[index],binding=ident,plans=plans,
        tape=tape,values=values,elapsed=elapsed,observation=sha((folder/"observation.json").read_bytes())))


def launch(name,module,timeout=1800.):
    # Each session is independent. Never replace a completed result.
    require(not any((p/"end.json").exists() for p in twin.BASE.glob(name+"-*")),"Already completed")
    with patch.dict(twin.TASKS,{name:(module,timeout)}):
        twin.launch(name)


def execute(key,batch,resolve,fn,module):
    name = key.split("-")[0]
    resolve(name)
    if key==name:
        return launch(key,module)
    require(re.fullmatch(name+"-[0-9a-f]{32}",key))
    folder = twin.BASE/key
    twin.prepare(folder,name)
    start,wall,cpu = time.time(),time.perf_counter(),time.process_time()
    data = fn(folder,name)
    save(folder/"result.json",dict(**data,name=name,batch=batch,started=start,
        wall_s=time.perf_counter()-wall,cpu_s=time.process_time()-cpu,
        peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,human_interventions=0))


if __name__=="__main__":
    key, = sys.argv[1:]
    execute(key,BATCH,job,trial,"cx.join")
