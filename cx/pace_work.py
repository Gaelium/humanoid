"""One isolated, deterministic load for the matched pacing experiment."""
import json
import os
import shutil
import sys
import time

from .pace_trial import BASE, loads, save
from .reference import ROOT, sha

CONTROLS = {
    "drawer":("B-7008324105592526-room","6bac0f7f6a16e39ea2d52752216df11e5132c593186b682e04419380308cd5af"),
    "cup":("B-4625651835572012-same","1e5fc88d7ebceffa17f1ce1e71c391a4088c7738380dd8f2000943a7f392702a"),
    "deep8":("deep8","4249267b3a5119b9382d9a8ed61326f2e22f6456f521930fc2624de187c67b48"),
    "both8":("both8","44947f5e4e36747dbb63f440c3bd4309ec7ba39241508044aa64f93dace3c789"),
}


def anchored(path,digest):
    raw = path.read_bytes()
    if path.resolve()!=path or sha(raw)!=digest:
        raise ValueError("Unverified workload control")
    return json.loads(raw)


def native(case,path):
    import mujoco as mj
    from . import frozen,rooms
    from .worker import compact
    from cxsense import tape
    if os.environ.get("CUDA_VISIBLE_DEVICES")!="" or mj.__version__!="3.3.7":
        raise RuntimeError("Use the native environment")
    frozen.activate()
    from fable import execute
    name,digest = CONTROLS[case]
    source = BASE.parent/"cxrooms02"/"completed"/(name+".json")
    expected, = anchored(source,digest)["rows"]
    job, = [j for j in rooms.schedule()[0] if j.key==name]
    if job.case["task"]!=case or job.variant!="B" or not expected["executed"]:
        raise ValueError("Unexpected motion selection")
    def result(record):
        return compact({k:v for k,v in record.items() if k not in {"batch","run","plan_s","sim_s"}})
    def run():
        with tape.record(execute,path/"tapes",case) as records:
            row, = rooms.trial(job,"cxrooms02")
        film, = records
        if not film or result(row)!=result(expected):
            raise ValueError("Numerical result or tape changed")
        return dict(result_sha256=sha(result(row).encode()),control_sha256=digest,
                    frames=film["frames"],duration=row["duration"],plan_s=row["plan_s"],
                    tape_sha256=film["sha256"],credit=int(row["credited"]))
    return run


def cloth(case,path):
    from .cuda_wait import configure
    configure("block")
    from cxcloth import coupled_study as study
    from robot.weave import device
    study.require_guard()
    name,digest = CONTROLS[case]
    target = ROOT/"cxcloth"/"results"/f"cxcloth09_{name}_grip.json"
    expected = anchored(target,digest)
    control = study.BASE/name
    saved = json.loads((control/"registration.json").read_bytes())["registration"]
    root_sha = study.fingerprint(saved)
    a = study.build(name)
    if (saved["source"]!=study.stack_identity() or saved["cell"]!=study.serial(a.record)
            or root_sha!=expected["root_sha256"]):
        raise ValueError("Different assets or solver")
    study.prerequisite(a,saved["source"])
    _,raw,hashes = study.journal(ROOT/".local/progress",a.row)
    if study.serial(hashes)!=saved["journal"]:
        raise ValueError("Different historical archive")
    folder = path/"replay"
    folder.mkdir()
    for i in range(48):
        p = control/f"block-{i:04d}.npz"
        if p.resolve()!=p:
            raise ValueError("Redirected checkpoint")
        shutil.copyfile(p,folder/p.name)
    progress = study.Progress(folder,root_sha,study.observer(a),len(a.x),a.m.ngeom)
    opts = study.options(["--cell",case,"--resume","--through","grip"])
    def run():
        with device(a.c,1070+len(a.x)//4+64) as meter:
            result = study.serial(study.advance(a,progress,meter,opts,path.name,raw["journal"]))
        if (result["phase"]!="grip" or result["progress"]["fresh"]!=200
                or result["performance"]["new_steps"]!=12000 or
                any(result[k]!=expected[k] for k in ("clock","terminal_rigid_sha256","monitor_events",
                    "probe","grip","archive","outcome","lower_lift_mm","lower_drag_mm","interference_tick")) or
                any(value!=expected["progress"][k] for k,value in result["progress"].items()
                    if k not in {"restored","fresh"})):
            raise ValueError("Unmatched coupled checkpoint")
        return dict(result_sha256=result["progress"]["chain_sha256"],control_sha256=digest,
                    exchanges=200,shell_steps=12000,restored=result["progress"]["restored"])
    return run


def main():
    mode, = sys.argv[1:]
    index = int(os.environ["CX_PACE_INDEX"])
    path = BASE/mode/f"{index:02d}"
    if (mode not in ("cpu","cloth") or path.resolve()!=path or not 0<=index<16
            or os.sched_getaffinity(0)!={28} or (path/"result.json").exists()):
        raise RuntimeError("Use one supervised worker in a new timing directory")
    trial = loads(path/"start.json")
    if mode!=trial["mode"] or index!=trial["index"]:
        raise RuntimeError("Mismatched registration")
    run = (native if mode=="cpu" else cloth)(trial["case"],path)
    idle,entry = time.monotonic(),time.process_time()
    time.sleep(15.)
    start,cpu = time.monotonic(),time.process_time()
    if cpu-entry>.05:
        raise RuntimeError("Nonidle control")
    values = run()
    end = time.monotonic()
    save(path/"result.json",dict(**values,idle=idle,start=start,end=end,wall_s=end-start,
                                 idle_cpu_s=cpu-entry,cpu_s=time.process_time()-cpu))


if __name__=="__main__":
    main()
