"""Integrated transfer with the same wrist and a narrower, mass-corrected A heel."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import sys
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from hardware.cx_cost import hand_fit
from . import combine, frozen, join, join_evidence, join_read, replay, twin, twin_read
from .co_report import read
from .co_run import require
from .feed import save
from .reference import ROOT,sha

BATCH = "cxheel01"
VARIANT = "cx6464"
ORDER = (0,6,7)
FILES = ("heel.py","HEEL.md","contact_patch.py","contact_patch_warp.py","CONTACT_PATCH.md",
         "contact_span.py","CONTACT_SPAN.md","join_evidence.py","join_read.py")
PARTS = ("hardware/cx_cost/hand_fit.py","robot/cad_load.py","robot/surface_data.py","robot/short_end.py")
NATIVE = "28ecb743719c53a92d821d2d777493e9661304484d801012736aad0eabe032de"
DEVICE = "0c4ec1a5a625083dc7745659fe5e61fa04e5ebf7f51b20b60cd3544f1dbbd5fd"
GUARD = "warp-4051174ad08e4584a85aa9c149dd7202"


def resolve(name):
    require(re.fullmatch("heel[067]",name) and int(name[-1]) in ORDER)
    return int(name[-1])


def selected():
    from . import gpu_usage,thermal_epoch
    from .contact_patch import reference
    data,native,digest = reference()
    raw = read(thermal_epoch.BASE/GUARD/"result.json")
    require(digest==NATIVE and sha(raw)==DEVICE and raw==read(ROOT/"cx/results/cxspan02.json")
            and sha(read(ROOT/"cx/results/cxspan02_native.json"))==NATIVE)
    work = json.loads(raw)["work"]
    measure = gpu_usage.measure(GUARD)
    require(measure==json.loads(read(ROOT/"cx/results/cxspan02_usage.json")) and
            work["reference"]==NATIVE and work["agreement"] and work["repeat"] and
            work["valid"]==native["valid"]==len(data["keys"])==5100 and
            measure["steps"]==work["steps"]==10200 and
            work["geometric_eligibility"]=={"104/64":True,"64/64":True,"48/48":False,"64/48":False})
    require(all(row["profiles"]["64/64"]["lost"]==0 for row in native["rows"]))
    return dict(control=NATIVE,device=DEVICE,guard=GUARD)


def original(i):
    name = "join"+str(i)+"i"
    path, = twin.BASE.glob(name+"-*/end.json")
    prior = join_read.verified(path.parent)
    doc = json.loads(read(ROOT/"cx/results/cxjoin01_integrated.json"))
    row, = (r for r in doc["rows"] if r["name"]==name)
    require(doc["complete"] and row["outcome"]["strict"] and
            json.loads(json.dumps(join_evidence.action(prior,"view")))==row)
    return prior


def edit(doc):
    """Use the existing post-build dimensions and centroid/inertia correction."""
    new = ET.fromstring(hand_fit.trim_a(ET.tostring(doc,encoding="unicode"),64,64,inertia=True))
    require(new.tag==doc.tag and new.attrib==doc.attrib)
    doc[:] = list(new)


@contextmanager
def installed():
    from fable import hardware
    require(VARIANT not in hardware.VARIANTS and "i" not in join.MACHINES)
    with patch.dict(hardware.VARIANTS,{VARIANT:(edit,)}),patch.dict(join.MACHINES,{"i":VARIANT}):
        yield


def describe(a,b):
    """Validate the compiled difference independently of the task or motion."""
    require((a.nq,a.nv,a.nu,a.nbody,a.ngeom)==(b.nq,b.nv,b.nu,b.nbody,b.ngeom))
    expected = a.geom_size.copy()
    mass = a.body_mass.copy()
    com = a.body_ipos.copy()
    keep = np.ones(a.nbody,bool)
    checks = []
    for k,side in enumerate("lr"):
        g = a.geom("a"+side+"pad").id
        body = a.body("a"+side+"finger").id
        require(a.geom_bodyid[g]==body and b.geom("a"+side+"pad").id==g and
                b.body("a"+side+"finger").id==body and abs(expected[g,2]-.052)<1.e-12)
        expected[g,2] = .032
        grams,position,tensor = hand_fit.slide(k,64,64)
        mass[body],com[body] = grams*.001,position*.001
        keep[body] = False
        axes = np.empty(9)
        mj.mju_quat2Mat(axes,b.body_iquat[body])
        axes = axes.reshape(3,3)
        reconstructed = axes @ np.diag(b.body_inertia[body]) @ axes.T
        error = float(np.max(np.abs(reconstructed-tensor*1.e-9)))
        require(error<=1.e-9 and np.all(b.body_inertia[body]>0.))
        checks.append(dict(side=side,old_g=float(a.body_mass[body]*1000.),
                           new_g=float(b.body_mass[body]*1000.),tensor_error_kg_m2=error))
    require(np.allclose(expected,b.geom_size,rtol=0.,atol=1.e-13) and
            np.allclose(mass,b.body_mass,rtol=0.,atol=1.e-13) and
            np.allclose(com,b.body_ipos,rtol=0.,atol=1.e-13) and
            np.array_equal(a.body_inertia[keep],b.body_inertia[keep]) and
            np.array_equal(a.body_iquat[keep],b.body_iquat[keep]))
    for key in ("geom_type","geom_bodyid","geom_pos","geom_quat","geom_contype","geom_conaffinity",
                "geom_friction","geom_solimp","geom_solref","geom_margin","geom_condim","cam_pos",
                "cam_quat","body_pos","body_quat","jnt_range","actuator_gainprm","actuator_biasprm",
                "actuator_ctrlrange","actuator_forcerange","actuator_gear"):
        require(np.array_equal(getattr(a,key),getattr(b,key)),key)
    saving = float((a.body_mass.sum()-b.body_mass.sum())*1000.)
    require(42.<saving<42.2)
    return dict(delta_g=-saving,hand=checks)


def scene(index,prior):
    from cxsense import angles
    from fable import sight
    require(index in ORDER and prior["case"]==list(join.CASES[index]))
    nominal, = [r for r in sight.requests(["mug"]) if r["cell"]=="nominal"]
    override,world = angles.scene(*join.CASES[index])
    spec = dict(nominal,room_spec=world,seed=override["seed"])
    c = sight.inherited(spec,"S")
    require(all(c[k]==v for k,v in override.items()) and c["sense_sides"])
    before,base,_ = combine.inspect(c,world)
    require(before==prior["binding"])
    after,new,_ = combine.inspect(dict(c,variant=VARIANT),world)
    require(after["machine"]!=before["machine"] and after["assets"]!=before["assets"] and
            all(after[k]==before[k] for k in ("scene","seed")))
    return spec,after,describe(base,new)


def evidence():
    return dict(subset=frozen.digest(frozen.sources()),registered=join.sources(join.FILES),
                files={k:sha(read(ROOT/"cx"/k)) for k in FILES},
                hardware={k:sha(read(ROOT/k)) for k in PARTS},selection=selected())


def comparison(prior,control,values,row):
    notes = row.get("notes") or {}
    arm = notes.get("arm")
    changed = values["image"]!=prior["values"]["image"]
    same = (len(prior["plans"])==len(control)==1 and
            bool(control[0].get("command")) and
            control[0].get("command")==prior["plans"][0].get("command"))
    return dict(original=prior["guard"]["hashes"]["result.json"],arm=arm,
                grasp=notes.get("grasp"),image_changed=changed,
                path_changed=values["path"]!=prior["values"]["path"],same_command_hash=same,
                success_on_A=bool(arm=="a" and values["ran"] and values["strict"] and
                                  not values["contact"] and not values["events"]))


def trial(folder,name):
    require(mj.__version__=="3.3.7")
    index = resolve(name)
    source = evidence()
    require(frozen.activate()==source["subset"])
    from fable import g7
    prior = original(index)
    with installed():
        spec,ident,change = scene(index,prior)
        raw,plans,tape = join.donor(spec,"i",ident,folder,name)
    values = join.summarize(raw,ident,plans,tape)
    contrast = comparison(prior,plans,values,raw)
    save(folder/"observation.json",g7.plain(dict(raw=raw,plans=plans,tape=tape)))
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=values["seconds"]))
    require(all(r["machine"]==ident["machine"] and r["brief"]["variant"]==VARIANT for r in plans))
    return g7.plain(dict(index=index,source=source,case=join.CASES[index],binding=ident,
        observation=sha(read(folder/"observation.json")),change=change,contrast=contrast,
        plans=plans,values=values,tape=tape))


def verify(folder):
    require(mj.__version__=="3.3.7")
    guard,d = twin_read.measured(folder)
    i = resolve(d["name"])
    src = evidence()
    require(frozen.activate()==src["subset"])
    prior = original(i)
    with installed():
        _,ident,change = scene(i,prior)
    raw = read(folder/"observation.json")
    obs = json.loads(raw)
    require(guard["name"]==d["name"] and d["batch"]==BATCH and d["index"]==i and
            d["case"]==list(join.CASES[i]) and d["binding"]==ident and d["change"]==change and
            guard["schedule"]=="isolated-1:7" and d["human_interventions"]==0 and d["source"]==src and
            d["observation"]==sha(raw) and d["tape"]==obs["tape"] and d["plans"]==obs["plans"])
    plans,tape = d["plans"],d["tape"]
    require(all(r["machine"]==ident["machine"] and r["brief"]["variant"]==VARIANT for r in plans))
    v = join.summarize(obs["raw"],ident,plans,tape)
    require(v==d["values"] and comparison(prior,plans,v,obs["raw"])==d["contrast"])
    if tape:
        replay.unpack(folder,dict(tape=tape,duration=v["seconds"]))
    return dict(**d,guard=guard)


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    if len(args)==1 and re.fullmatch("heel[067]-[0-9a-f]{32}",args[0]):
        join.execute(args[0],BATCH,resolve,trial,"cx.heel")
    else:
        require(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15 and
                os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".venv")
        if args==["check"] or len(args)==2 and args[0]=="report" and resolve(args[1]) in ORDER:
            cool.MODULES += ("cx.heel",)
            sys.argv[1:] = ["--light","cx.heel","checked",*args]
            cool.main()
        elif args==["checked","check"]:
            require(frozen.activate()==evidence()["subset"])
            for j in ORDER:
                ref = original(j)
                with installed():
                    print(j,scene(j,ref)[2])
        else:
            require(len(args)==3 and args[:2]==["checked","report"] and resolve(args[2]) in ORDER)
            path, = twin.BASE.glob(args[2]+"-*")
            print(json.dumps(verify(path),sort_keys=True,allow_nan=False))
