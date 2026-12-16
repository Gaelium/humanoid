"""cxdual02. Same frozen cxcloth15 and CPU readback, under independent overlap guards."""
import json
import os
import re
import sys
import time
from pathlib import Path
from unittest.mock import patch

from . import co_run,twin
from .co_run import JOBS,ROOT,require,sha
from .feed import save
from .garment_rule import Window
from cxcloth import transfer_table as table

PAIR = "fb4a2973e9cc16e0168978e1a0c92a5d27bd2e819d99bf5f788b16d94befc65f"
FOLDER = ROOT/".local/cxcloth"/table.BATCH
ORDER = tuple((stage,k) for stage in ("grip","full") for k in table.ORDER)


def key(action,stage,cell,resume=False):
    require((stage,cell) in ORDER and action in ("run","audit") and
            (not resume if action=="audit" else stage=="grip" or resume))
    return ("g" if action=="run" else "a")+cell+stage+("r" if resume else "")


def decode(code):
    match = re.fullmatch("(g|a)(short[01]|long[01])(grip|full)(r?)",code)
    require(match)
    mode,cell,stage,tail = match.groups()
    result = ("run" if mode=="g" else "audit",stage,cell,bool(tail))
    require(key(*result)==code)
    return result


def fetch(path):
    require(path.resolve()==path)
    return path.read_bytes()


def verified(stage,cell):
    """Do not enter a new cell before the preceding numerical and CPU receipts agree."""
    label = f"cxcloth15_{cell}_{stage}"
    folder = ROOT/"cxcloth/results"
    raw = fetch(folder/(label+".json"))
    audit,jobs = (json.loads(fetch(folder/(label+tail+".json"))) for tail in ("_audit","_jobs"))
    proof = json.loads(fetch(folder/"cxcloth15_setup.json"))
    require(raw==fetch(FOLDER/cell/(stage+".json")))
    table.check(proof,cell,stage,raw,audit,jobs)
    require(all(j["schedule"]["registration"]=="cxdual02" for j in jobs))


def allow(code):
    mode,stage,cell,resume = decode(code)
    reference = fetch(ROOT/"cx/results/cxdual01_weave.json")
    require(sha(reference)==PAIR and json.loads(reference)["advance"])
    path = FOLDER/cell
    require(path.resolve()==path and not (path/"failed.json").exists())
    index = ORDER.index((stage,cell))
    for step in ORDER[:index]:
        verified(*step)
    require(not any((FOLDER/c/(s+".json")).exists() for s,c in ORDER[index+1:]))
    if stage=="full":
        require(table.panel("grip")==json.loads(fetch(ROOT/"cxcloth/results/cxcloth15_grip_panel.json")))
    if mode=="run":
        require(not (path/(stage+".json")).exists() and resume==(path/"registration.json").is_file())
    else:
        from .twin_read import drawer
        test = json.loads(fetch(ROOT/"cx/results/cxtwin01_drawer.json"))
        require(test["eligible"] and test==drawer(test["folder"]))
        require((path/(stage+".json")).is_file())


def launch(code):
    allow(code)
    mode,stage,cell,resume = decode(code)
    if mode=="audit":
        with patch.dict(twin.TASKS,{code:("cx.garment_load",1200.)}):
            twin.launch(code)
    else:
        limit = 6000. if stage=="grip" else 12000.
        with patch.dict(co_run.TASKS,{code:("cx.garment_load",limit,1.)}),patch.object(co_run,"Limit",Window):
            co_run.launch(code)


def stamps(folder,stage,step):
    boundary = 37519+table.END[stage]
    first = prev = None
    def measured(watch,tick,shell):
        nonlocal first,prev
        if first is None:
            first = tick
            require(37519<=first<boundary and (first==37519 or first%200==1))
            save(folder/"fresh.json",dict(tick=tick,utc=time.time(),cpu=time.process_time()))
        require((prev is None or tick==prev+1) and tick<boundary)
        success = step(watch,tick,shell)
        prev = tick
        if tick+1==boundary or tick%2000==0:
            save(folder/f"tick-{tick}.json",dict(tick=tick,utc=time.time(),cpu=time.process_time()))
        return success
    return measured


def worker(name):
    require(re.fullmatch("[a-z0-9]+-[a-f0-9]{32}",name) and Path(sys.prefix)==ROOT/".local/gpu")
    code = name.split("-")[0]
    mode,stage,cell,resume = decode(code)
    folder = (twin.BASE if mode=="audit" else JOBS/"cxdual01")/name
    if mode=="audit":
        twin.prepare(folder,code)
    else:
        co_run.inherited(folder)
        require(json.loads(fetch(folder/"start.json"))["task"]==code)
    from cxcloth import transfer
    clock = time.process_time()
    begin = time.time()
    files = {f:sha(fetch(ROOT/"cx"/f)) for f in ("GARMENT_LOAD.md","garment_load.sh","garment_rule.py")}
    if mode=="audit":
        with transfer.configured():
            report = transfer.audit(cell,stage)
        save(folder/"audit.json",report)
    else:
        args = ["cxcloth.transfer",stage,cell]+(["--resume"] if resume else [])
        watch = transfer.worker.Watch
        with patch.object(sys,"argv",args),patch.object(watch,"step",stamps(folder,stage,watch.step)):
            transfer.main()
    raw = fetch(FOLDER/cell/(stage+".json"))
    data = json.loads(raw)
    require(data["cell"]["cell"]==cell and data["phase"]==stage and data["clock"]==table.END[stage]*60)
    save(folder/"result.json",dict(batch="cxdual02",task=code,name=code,mode=mode,
         stage=stage,cell=cell,run=data["run"],report_sha256=sha(raw),
         audit_sha256=sha(fetch(folder/"audit.json")) if mode=="audit" else None,
         cpu_s=time.process_time()-clock,begin=begin,end=time.time(),files=files))


if __name__=="__main__":
    if len(sys.argv)==2:
        worker(sys.argv[1])
    else:
        mode,stage,cell,*tail = sys.argv[1:]
        require(tail in ([],["resume"]))
        launch(key(mode,stage,cell,bool(tail)))
