"""A single independent bar placement using exact GPU-derived ordering and dual planner checks."""
from contextlib import contextmanager
import json
from math import isfinite
import os
from pathlib import Path
import re
import sys
import tempfile
from unittest.mock import patch

from . import combine,forward,frozen,grasp_scan as clearance,grasp_defer as defer,grasp_order as order,join
from .co_report import read
from .co_run import JOBS,require
from .feed import save
from .reference import ROOT,sha

NAME = "barplace"
BATCH = "cxplace02"
FILES = ("bar_transfer.py","BAR_TRANSFER.md","contact_span.py","CONTACT_SPAN.md",*clearance.FILES)
DIGEST = "6d2628131166ecf8f72f6a07855ca3d941017a55e25e5c5bf04b74b662563fae"
ORDER_HASH = "a3c7935700fd011889eab1e72b10675d3cc74be79e235aeca64f7cb823c4eb4a"
APPROVAL = JOBS/BATCH/"approval.json"


def ranking(work):
    """Ignore only measured times. Retain every label, score and numeric witness."""
    require(len(work["rows"])==9 and work["agreement"] is True and work["additional_task_rows"]==0)
    def strip(data,times):
        require(all(isfinite(data[k]) and data[k]>0 for k in times) and data["stop"]>data["start"])
        return {k:v for k,v in data.items() if k not in times}
    result = strip(work,("start","stop","gpu_work_s"))
    result["rows"] = [strip(r,("start","stop","selection_s","setup_s","event_s"))
                      for r in work["rows"]]
    return json.dumps(result,sort_keys=True,allow_nan=False,separators=(",",":")).encode()


def current(panel,key):
    from . import gpu_usage,thermal_epoch
    past = panel["device"]
    require(re.fullmatch("warp-[0-9a-f]{32}",key) and key!=past)
    raw = read(ROOT/"cx/results/cxorder01.json")
    require(sha(raw)==ORDER_HASH and raw==read(thermal_epoch.BASE/past/"result.json"))
    old = json.loads(raw)
    require(old["task"]=="order" and gpu_usage.measure(past)["steps"]==old["work"]["steps"])
    inputs,screen = order.gate(key)
    result = read(thermal_epoch.BASE/key/"result.json")
    live = json.loads(result)
    proof = ranking(screen)
    require(live["policy"]==old["policy"] and live["task"]==old["task"] and live["work"]==screen
            and proof==ranking(old["work"]),"The fresh ranking differs from the frozen ordering")
    return inputs,screen,dict(key=key,result=sha(result),original=past,old_result=ORDER_HASH,
                              comparison=DIGEST,ranking=sha(proof))


def exact(record,comparison):
    """Validate the operation including planner counts, effort, duration and cache."""
    def measured(d):
        require(all(isfinite(d[k]) and 0. < d[k] for k in ("cpu_s","wall_s")))
        return {k:v for k,v in d.items() if k not in ("cpu_s","wall_s")}
    require(comparison["feasible"] is True and record.get("feasible",True) is True and
            bool(record.get("command")) and measured(dict(record,feasible=True)) == measured(comparison))


def approved(refresh=None):
    raw = read(clearance.OUT/"comparison.json")
    require(sha(raw) == DIGEST and raw == read(ROOT/"cx/results/cxorder04_comparison.json"))
    panel = json.loads(raw)
    prior = clearance.previous()
    require(panel["batch"] == clearance.OUT.name and panel["source"] == clearance.sources()
            and panel["device"] == prior["device"] and panel["eligible_for_review"]
            and all(panel[k] == v for k,v in defer.permitted(panel["rows"]).items()))
    if refresh is None:
        certificate = json.loads(read(APPROVAL))
        inputs,screen,record = current(panel,certificate["key"])
        require(certificate==record)
    else:
        inputs,screen,record = current(panel,refresh)
    for i,(ref,case) in enumerate(zip(prior["rows"],panel["rows"],strict=True)):
        require(ref["name"] == case["name"] and ref["original"] == case["original"])
        if i < 6:
            require(case == ref)
            continue
        saved = json.loads(read(clearance.OUT/("checked-"+case["name"]+".json")))
        require(saved == dict(case,device=panel["device"],source=panel["source"]) and
                case["verified_triples"] == ref["verified_triples"] > 0 and case["clearance"] == ref["clearance"] and
                case["clearance"]["calls"] > 0 and 0 < case["scan"]["near"] <= case["scan"]["pairs"] and
                defer.matches(ref["original"],case["plan"]))
    item,batch,c = inputs[-1],screen["rows"][-1],panel["rows"][-1]
    require(item["name"] == batch["name"] == c["name"] == "novel")
    if refresh is not None:
        require(APPROVAL.resolve()==APPROVAL)
        APPROVAL.parent.mkdir(mode=0o700,exist_ok=False)
        save(APPROVAL,record)
    return item,batch,c,record["key"]


def scene():
    from cxsense import angles
    from fable import sight
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"] == "nominal"]
    override,world = angles.scene(*order.NOVEL)
    spec = dict(nominal,room_spec=world,seed=override["seed"])
    c = sight.inherited(spec,"S")
    require(all(c[k] == v for k,v in override.items()) and c["sense_sides"])
    return spec,combine.inspect(c,world)[0]


def evidence():
    return dict(subset=frozen.digest(frozen.sources()),inputs=join.sources(join.FILES),
                files={k:sha(read(ROOT/"cx"/k)) for k in FILES},comparison=DIGEST)


def trial(folder,name):
    from cxsense.transfer_checks import command
    from robot import home_view
    from robot.ledger import canonical
    import mujoco as mj
    require(mj.__version__ == "3.3.7" and name == NAME)
    source = evidence()
    require(frozen.activate() == source["subset"])
    from fable import g7,sight
    from . import replay
    item,batch,reference,key = approved()
    params = item["parameters"]
    spec,ident = scene()
    require(params["machine"] == ident["machine"] and reference["dispatch"]["applied"])
    direct,plan,make = combine.direct,sight.plan,g7.skill_for
    seen = []
    comparison = []
    captured = []
    recorder = combine.plans
    @contextmanager
    def monitor(machine,*,fast):
        require(not captured and fast and machine == ident["machine"])
        with recorder(machine,fast=fast) as logs:
            captured.append(logs)
            yield logs
    def estimate(task,camera,image):
        require(task == "mug" and camera == home_view.calibration("right") and
                sha(image.astype("<u2").tobytes()) == params["image"] and not seen)
        room,details = direct(task,camera,image)
        require(g7.plain(room) == params["room"])
        seen.append(params["image"])
        return room,details
    def approved_plan(brief,room,options):
        require(not options and seen == [params["image"]] and not comparison and
                brief == params["brief"] and g7.plain(room) == params["room"]
                and sha(canonical(g7.plain(room)).encode()) == reference["plan"]["input_sha256"])
        with clearance.installed(item,batch,compare=True) as (trace,cache):
            skill,program,info = plan(brief,room,options)
        logs, = captured
        proposed, = logs
        exact(proposed,reference["plan"])
        measurement, = cache
        require(clearance.counts(measurement) == reference["scan"])
        require(trace == reference["dispatch"] and measurement.record() == reference["clearance"]
                and measurement.triples == reference["verified_triples"]
                and program is not None and program.check["feasible"] and g7.plain(room) == params["room"])
        with patch.object(g7,"skill_for",make),recorder(ident["machine"],fast=True) as native:
            _,control,native_info = plan(brief,room,options)
        original, = native
        require(control is not None and control.check["feasible"] and original["calls"] == native_info["checks"])
        exact(original,reference["original"])
        label = dict(brief=brief,machine=ident["machine"])
        actual = command(program,label)
        require(actual == command(control,label) and sha(actual.encode()) == reference["plan"]["command"]
                and info["checks"] == reference["plan"]["calls"])
        comparison.append(dict(control=original,dispatch=trace,checks=measurement.record(),
                               triples=measurement.triples,scan=clearance.counts(measurement),
                               command=sha(actual.encode())))
        return skill,program,info
    with forward.installed(),patch.object(combine,"direct",estimate), \
            patch.object(combine,"plans",monitor),patch.object(sight,"plan",approved_plan):
        raw,plans,tape = join.donor(spec,"i",ident,folder,name)
    candidate, = plans
    check, = comparison
    exact(candidate,reference["plan"])
    values = join.summarize(raw,ident,plans,tape)
    require(seen == [values["image"]])
    obs = g7.plain(dict(raw=raw,plans=plans,tape=tape,decision=check))
    save(folder/"observation.json",obs)
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=values["seconds"]))
    return g7.plain(dict(source=source,binding=ident,case=order.NOVEL,plans=plans,values=values,
                         tape=tape,device=key,decision=check,observation=sha(read(folder/"observation.json"))))


def verify(folder):
    import mujoco as mj
    from . import contact_span,replay,twin_read
    require(mj.__version__ == "3.3.7")
    guard,d = twin_read.measured(folder)
    item,_,ref,key = approved()
    raw = read(folder/"observation.json")
    obs = json.loads(raw)
    require(guard["name"] == d["name"] == NAME and d["batch"] == BATCH and d["device"] == key
            and guard["schedule"] == "isolated-1:7" and d["case"] == list(order.NOVEL)
            and d["human_interventions"] == 0 and d["source"] == evidence() and sha(raw) == d["observation"]
            and all(obs[k] == d[k] for k in ("plans","decision","tape"))
            and obs["raw"]["estimate"] == item["parameters"]["room"])
    require(frozen.activate() == d["source"]["subset"] and scene()[1] == d["binding"])
    proposal, = d["plans"]
    check = d["decision"]
    exact(proposal,ref["plan"])
    exact(check["control"],ref["original"])
    require(check["dispatch"] == ref["dispatch"] and check["checks"] == ref["clearance"]
            and check["triples"] == ref["verified_triples"] and check["scan"] == ref["scan"]
            and check["command"] == ref["plan"]["command"] == proposal["command"])
    v = join.summarize(obs["raw"],d["binding"],d["plans"],d["tape"])
    require(v == d["values"] and v["image"] == item["parameters"]["image"])
    contact = None
    if d["tape"]:
        tape = replay.unpack(folder,dict(tape=d["tape"],duration=v["seconds"]))
        with tempfile.NamedTemporaryFile(suffix=".mjb",dir=ROOT/".local/cxcloth") as model:
            model.write(tape["model"].tobytes())
            model.flush()
            physical = mj.MjModel.from_binary_path(model.name)
        points,stats = contact_span.observe(physical,tape["qpos"])
        contact = dict(summary=contact_span.summary(points),checks=stats,
                       frames=len(tape["qpos"]),count=len(points),
                       digest=sha(json.dumps(points,sort_keys=True,allow_nan=False).encode()))
    return dict(**d,guard=guard,contact=contact)


if __name__ == "__main__":
    from . import cool,twin
    args = sys.argv[1:]
    if len(args) == 1 and re.fullmatch(NAME+"-[0-9a-f]{32}",args[0]):
        def resolve(name):
            require(name == NAME)
        join.execute(args[0],BATCH,resolve,trial,"cx.bar_transfer")
    else:
        require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
                os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
        if args in (["check"],["report"]) or (len(args)==2 and args[0]=="refresh"
                                             and re.fullmatch("warp-[0-9a-f]{32}",args[1])):
            cool.MODULES += ("cx.bar_transfer",)
            sys.argv[1:] = ["--light","cx.bar_transfer","checked",*args]
            cool.main()
        elif len(args)==3 and args[:2]==["checked","refresh"]:
            print("Verified identical fresh ranking",approved(refresh=args[2])[-1])
        elif args == ["checked","check"]:
            print("Verified ordered comparison",approved()[-1])
        else:
            require(args == ["checked","report"])
            path, = twin.BASE.glob(NAME+"-*")
            print(json.dumps(verify(path),allow_nan=False,indent=2))
