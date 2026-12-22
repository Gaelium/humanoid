"""A separate, measured table transfer with a GPU proposal and collision veto."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import sys
import time
from unittest.mock import patch

from . import combine, join
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

BATCH = "cxplace01"
OUT = JOBS/BATCH
NAME = "gpuplace"
CASE = ("table",-78.75)
FILES = ("place.py","place_warp.py","PLACE.md","routes_warp.py","trajectory_warp.py",
         "route_control.py","trajectory_boxes.py","mug_routes.py","ik_warp.py","ik_panel.py",
         "box_warp.py","box_data.py","box_native.py","box_device.py","ik_bench.py")


def setup():
    import mujoco as mj
    from cxsense import angles
    from . import frozen
    require(mj.__version__ == "3.3.7" and OUT.resolve() == OUT and CASE not in join.CASES)
    source = join.sources(join.FILES)
    source.update(subset=frozen.activate(),trial={k:sha(read(ROOT/"cx"/k)) for k in FILES})
    from fable import sight
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"] == "nominal"]
    override,scene = angles.scene(*CASE)
    spec = dict(nominal,room_spec=scene,seed=override["seed"])
    case = sight.inherited(spec,"S")
    require(all(case[k] == v for k,v in override.items()) and case["sense_sides"])
    return spec,case,scene,source,combine.inspect(case,scene)[0]


@contextmanager
def proposed():
    """Retain the exact three paths chosen by the native program, never scoring geometry."""
    from fable import g7,skills
    previous = skills.PickPlace.program
    choices = []
    def record(self,best):
        _,z = best
        choices.append(g7.plain(dict(arm=z["tag"],branch=z["branch"],shift=z["shift"],
            pieces=[[z["pre"],z["grip"]],[z["grip"],*z["legs"],z["put"]],[z["put"],z["away"]]])))
        return previous(self,best)
    with patch.object(skills.PickPlace,"program",record):
        yield choices


def memberships(proposals,drive,chosen):
    """Require the selected paths in one proposal on one arm and branch, including all waypoints."""
    import numpy as np
    from .ik_panel import GROUPS
    index = GROUPS.index((chosen["arm"],chosen["branch"]))
    matches = []
    start = 0
    for base,groups in proposals:
        ids = []
        require(len(groups) == len(chosen["pieces"]) == 3)
        for group,needed in zip(groups,chosen["pieces"],strict=True):
            paths = [start+k for k,path in enumerate(group) if np.array_equal(path,needed)]
            start += len(group)
            ids.append(paths)
        if base == drive+chosen["shift"] and all(ids):
            matches.append(ids)
    return index,matches


def accepted(index,groups,paths):
    return any(len(group) == 3 and all(any(bool(paths[index,k]) for k in part) for part in group)
               for group in groups)


def samples(w,program):
    """Check only measured-room pairs. Never use the scoring scene."""
    import numpy as np
    from .box_native import BAND
    from . import box_data
    which = ((w.robot[w.box_a] & w.static[w.box_b]) | (w.robot[w.box_b] & w.static[w.box_a]))
    require(w.margin == BAND and which.any() and program.primary in "ab")
    cols = {tuple(pair):i for i,pair in enumerate(zip(w.box_a[which],w.box_b[which],strict=True))}
    n = round(200*program.duration)
    require(0 < n <= 28000 and len(cols) == int(which.sum()))
    ref = np.full((2*n,len(cols)),BAND)
    poses = np.empty((2*n,len(w.boxes),4,3))
    for i in range(n):
        _,goals,base,_,_ = program.at(round(i/200.,7))
        for j,gap in enumerate((program.gap,0.)):
            k = 2*i+j
            gaps = [gap if t == program.primary else .092 for t in "ab"]
            w.set(*goals,(base,0.,0.),gaps)
            for a,b,d in w.contacts():
                u = cols.get((a,b))
                if u is not None:
                    require(ref[k,u] == BAND and d < BAND and np.isfinite(d))
                    ref[k,u] = d
            require(not w.v.warning.number.any())
            poses[k,:,0] = w.v.geom_xpos[w.boxes]
            poses[k,:,1:] = w.v.geom_xmat[w.boxes].reshape(-1,3,3).transpose(0,2,1)
    arrays = dict(pose=poses,size=w.box_size,radius=np.linalg.norm(w.box_size,axis=1),
                  first=w.box_i[which].astype(np.int32),second=w.box_j[which].astype(np.int32),
                  near=(ref < BAND).astype(np.uint8))
    box_data.validate(arrays)
    return dict(**arrays,reference=ref)


def prepare():
    import numpy as np
    from robot import home_view
    from . import forward
    start = time.time()
    spec,case,scene,source,ident = setup()
    from fable import g7,sight
    frame = sight.observe(case,scene)
    require(frame["camera"] == home_view.calibration("right") and frame["assets_sha256"] == ident["assets"]
            and frame["initial_sha256"] == ident["initial"])
    room,_ = combine.direct("mug",frame["camera"],frame["image"])
    brief = sight.brief(case)
    with forward.installed(),combine.plans(ident["machine"],fast=True) as plans,proposed() as choices:
        skill,program,info = sight.plan(brief,room,{})
    require(len(plans) == 1 and plans[0]["calls"] == info["checks"])
    result = dict(batch=BATCH,case=CASE,source=source,binding=ident,brief=brief,image=frame["image_sha256"],
                  cloud=sha(frame["camera"].cloud(frame["image"]).tobytes()),reference=plans[0],
                  proposed=choices,refused=program is None)
    if program is not None:
        require(len(choices) == 1 and program.check["feasible"])
        boxes = samples(skill.w,program)
        result.update(frames=len(boxes["pose"])//2,pairs=len(boxes["first"]),
                      nearest_mm=float(1000.*boxes["reference"].min()))
        OUT.mkdir(mode=0o700,exist_ok=True)
        with (OUT/"estimated.npz").open("xb") as stream:
            np.savez(stream,image=frame["image"],**boxes)
        result["data"] = sha(read(OUT/"estimated.npz"))
    else:
        OUT.mkdir(mode=0o700,exist_ok=True)
    result.update(start=start,stop=time.time())
    save(OUT/"control.json",g7.plain(result))
    print(json.dumps({k:v for k,v in result.items() if k not in ("source","proposed","binding","brief")}))


def gate(key):
    """Only a completed, counter-checked Warp action can supply a proposal."""
    from . import thermal_epoch as epoch
    from .gpu_usage import measure
    require(re.fullmatch("warp-[a-f0-9]{32}",key))
    folder = epoch.BASE/key
    data = json.loads(read(folder/"result.json"))
    work = data["work"]
    require(data["task"] == "place" and work["batch"] == BATCH and work["approved"] and
            work["control"] == sha(read(OUT/"control.json")) and measure(key)["steps"] == work["steps"])
    meta = json.loads(read(folder/"start.json"))
    ctl = json.loads(read(OUT/"control.json"))
    require(meta["proof"]["counters"] == epoch.counters()[1] and meta["proof"]["boot_sha256"] == epoch.boot()
            and ctl["data"] == sha(read(OUT/"estimated.npz")) and not ctl["refused"]
            and ctl["reference"]["command"] == work["command"] and ctl["image"] == work["image"]
            and all(meta["files"][k] == ctl["source"]["trial"][k] for k in FILES))
    return ctl,work


def trial(folder,name):
    from . import forward,replay
    from cxsense.transfer_checks import command
    require(name == NAME)
    key = json.loads(read(OUT/"decision.json"))["key"]
    control,work = gate(key)
    spec,_,_,source,ident = setup()
    require(source == control["source"] and ident == control["binding"])
    from fable import sight,g7
    from robot.ledger import canonical
    from robot import home_view
    image_seen = []
    plan = sight.plan
    def estimate(task,camera,image):
        require(task == "mug" and camera == home_view.calibration("right") and not image_seen and
                sha(image.astype("<u2").tobytes()) == work["image"])
        image_seen.append(work["image"])
        return work["estimate"],dict(direction="direct_stem",approved=key)
    def checked(brief,room,options):
        require(brief == control["brief"] and sha(canonical(g7.plain(room)).encode()) ==
                control["reference"]["input_sha256"] and not options)
        obj,prog,info = plan(brief,room,options)
        require(prog is not None and prog.check["feasible"] and selected == control["proposed"]
                and sha(command(prog,dict(brief=brief,machine=ident["machine"])).encode()) == work["command"],
                "Plan differs from the approved motion")
        return obj,prog,info
    with forward.installed(),proposed() as selected,patch.object(combine,"direct",estimate), \
            patch.object(sight,"plan",checked):
        row,plans,tape = join.donor(spec,"i",ident,folder,name)
    values = join.summarize(row,ident,plans,tape)
    require(image_seen == [values["image"]] and plans[0]["command"] == work["command"])
    obs = g7.plain(dict(raw=row,plans=plans,tape=tape))
    save(folder/"observation.json",obs)
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=values["seconds"]))
    return g7.plain(dict(source=source,case=CASE,code="gpu",binding=ident,plans=plans,tape=tape,values=values,
                         decision=key,observation=sha(read(folder/"observation.json"))))


def verify(folder):
    from . import replay,twin_read
    g,d = twin_read.measured(folder)
    control,work = gate(d["decision"])
    raw = read(folder/"observation.json")
    obs = json.loads(raw)
    require(g["name"] == d["name"] == NAME and g["schedule"] == "isolated-1:7" and d["batch"] == BATCH and
            d["case"] == control["case"] == list(CASE) and d["binding"] == control["binding"]
            and d["human_interventions"] == 0 and d["source"] == control["source"] and
            sha(raw) == d["observation"] and obs["tape"] == d["tape"] and obs["plans"] == d["plans"]
            and d["plans"][0]["command"] == work["command"] and obs["raw"]["estimate"] == work["estimate"])
    v = join.summarize(obs["raw"],d["binding"],d["plans"],d["tape"])
    require(v == d["values"] and v["image"] == work["image"])
    if d["tape"]:
        replay.unpack(folder,dict(tape=d["tape"],duration=v["seconds"]))
    return dict(**d,guard=g)


if __name__ == "__main__":
    from . import cool,twin
    args = sys.argv[1:]
    if len(args) == 1 and re.fullmatch(NAME+"-[0-9a-f]{32}",args[0]):
        def resolve(name):
            require(name == NAME)
        join.execute(args[0],BATCH,resolve,trial,"cx.place")
    else:
        require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
                os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
        if args[0] != "checked":
            cool.MODULES += ("cx.place",)
            sys.argv[1:] = ["--light","cx.place","checked",*args]
            cool.main()
        elif args[1:] == ["prepare"]:
            prepare()
        elif args[1] == "approve" and len(args) == 3:
            gate(args[2])
            save(OUT/"decision.json",dict(key=args[2]))
        else:
            require(args[1:] == ["report"])
            path, = twin.BASE.glob(NAME+"-*")
            print(json.dumps(verify(path),allow_nan=False,indent=2))
