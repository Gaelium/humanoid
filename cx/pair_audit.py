"""Shadow the original ordered box gaps and rigid stations during an actual plate transfer."""
import json
import sys
import time
from unittest.mock import patch

from . import twin
from .co_run import JOBS,ROOT,require,sha
from .feed import save
from .reference import FABLE

PILOT = "6a5b190709ab468c1a2f9145483cc351c2084164de9ef5b92583b43dc15d454f"
TASKS = {"auditb":"07b25c7a3e670f024cc37b73cb6ba394b0b84d4ed94cd0a72cee328752ea1a97",
         "auditd":"f6835b9ecc91816cabc298e40aec5d60075512bba3f1b66c40cd30adea2b4a89"}


def original(name):
    require(name in TASKS)
    key = name[-1].upper()+"-5844933649569252-item"
    path = JOBS/"cxrooms02/completed"/(key+".json")
    require(path.resolve()==path and sha(path.read_bytes())==TASKS[name])
    expected, = json.loads(path.read_bytes())["rows"]
    require(expected["executed"] and expected["credited"] and expected["checks"]==283)
    return key,expected


def numerical(row):
    from .worker import compact
    return sha(compact({k:v for k,v in row.items() if k not in {"batch","run","plan_s","sim_s"}}).encode())


def run(folder,name):
    twin.prepare(folder,name)
    from . import box_planes,pair_motion,rooms,frozen
    from cxsense import tape
    import mujoco as mj
    require(mj.__version__=="3.3.7")
    active = frozen.activate()
    from fable import g7,execute
    key,expected = original(name)
    job, = [j for j in rooms.schedule()[0] if j.key==key]
    require(job.case["task"]=="plate")
    fn,build = box_planes.build(folder)
    baseline = g7.skill_for
    records = []
    def factory(*args):
        require(not records)
        skill = baseline(*args)
        records.append(pair_motion.install(skill,fn,shadow=True))
        return skill
    begin,cpu = time.time(),time.process_time()
    with patch.object(g7,"skill_for",factory),tape.record(execute,folder/"tapes",name) as films:
        row, = rooms.trial(job,"cxrooms02")
    cost,end = time.process_time()-cpu,time.time()
    stats, = records
    film, = films
    require(film and numerical(row)==numerical(expected) and stats["calls"]>0 and stats["rigid"]>0
            and 0<stats["near"]<=stats["kept"]<stats["pairs"])
    files = {f:sha((ROOT/"cx"/f).read_bytes()) for f in ("PAIR_MOTION.md","pair_audit.sh",
                  "pair_motion.py","box_planes.py","box_native.py","rooms.py","dynamics.py")}
    save(folder/"result.json",dict(batch="cxpair01",name=name,job=key,fable=FABLE,subset=active,
         build=build,tape=film,checks=row["checks"],counts=dict(stats),sources=files,control=TASKS[name],
         cpu_s=cost,begin=begin,end=end,plan_s=row["plan_s"],sim_s=row["sim_s"],trial=PILOT,
         outcome=numerical(row),path=row["path_sha256"],credit=row["credited"],additional_task_rows=0))


def permit(name):
    from .box_read import control
    raw = (ROOT/"cx/results/cxbox01_control.json").read_bytes()
    ref = json.loads(raw)
    require(sha(raw)==PILOT and ref["eligible"] and ref==control(ref["folder"])
            and ref["results"]["planes"]["cpu_ratio"]>=1.1)
    original(name)
    if name=="auditd":
        from .pair_read import report
        prior = json.loads((ROOT/"cx/results/cxpair01_b.json").read_bytes())
        require(prior["eligible"] and prior==report(prior["folder"]))


if __name__=="__main__":
    key, = sys.argv[1:]
    if key in TASKS:
        permit(key)
        with patch.dict(twin.TASKS,{key:("cx.pair_audit",600.)}):
            twin.launch(key)
    else:
        run(twin.BASE/key,key.split("-")[0])
