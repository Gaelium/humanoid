"""Release contact history on the two independent CPU controls of cxrigid01."""
import json
import os
from pathlib import Path
import sys
import time

from . import cool
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha

OUT = JOBS/"cxrigid02"
VERSIONS = {"native":"3.3.7", "host":"4.1.0"}
RELEASE = range(48,56)


def original(mode):
    import numpy as np
    from . import rigid
    record = json.loads(read(ROOT/"cx/results/cxdevice01.json"))["rigid"]
    base = json.loads(read(rigid.OUT/(mode+".json")))
    path = rigid.OUT/base["data"]
    require(path.parent == rigid.OUT and path.name.startswith(mode+"-") and
            base["identity"] == record["inputs"] and sha(read(path)) == base["sha256"]
            == record["results"][mode]["array_sha256"])
    with np.load(path,allow_pickle=False) as z:
        return {k:z[k].copy() for k in ("pos","vel","features")}, base


def inputs():
    import mujoco as mj
    from . import rigid
    identity, data = rigid.states()
    xml = read(rigid.OUT/"fixture.xml")
    saved = json.loads(read(ROOT/"cx/results/cxdevice01.json"))["rigid"]["inputs"]
    require(all(saved[k] == v for k,v in identity.items()) and sha(xml) == identity["xml"]
            and rigid.STEPS == 20 and rigid.N == 64 and rigid.PHASES[6] == "Release")
    m = mj.MjModel.from_xml_string(xml.decode())
    require(m.opt.timestep == .00025 and not m.na)
    return m,data


def contacts(m,d):
    import mujoco as mj
    import numpy as np
    result = []
    force = np.zeros(6)
    obj = m.body("article").id
    for i in range(d.ncon):
        c = d.contact[i]
        if obj not in m.geom_bodyid[c.geom]:
            continue
        force.fill(0.)
        mj.mj_contactForce(m,d,i,force)
        require(np.isfinite(force).all())
        result.append(dict(geom=c.geom.tolist(), dist=float(c.dist), point=c.pos.tolist(),
                           frame=c.frame.reshape(3,3).tolist(),force=force.tolist(), dim=int(c.dim),
                           constrained=bool(c.efc_address >= 0),
                           sign=-1 if m.geom_bodyid[c.geom[0]] == obj else 1))
    return result


def predict(mode):
    import mujoco as mj
    import numpy as np
    from . import rigid
    require(mj.__version__ == VERSIONS[mode] and OUT.resolve() == OUT)
    OUT.mkdir(exist_ok=True,mode=0o700)
    dest = OUT/(mode+".json")
    require(not dest.exists(), "Release reference already saved")
    saved, original_report = original(mode)
    m,streams = inputs()
    d = mj.MjData(m)
    rows = []
    start = time.perf_counter()
    for lane in RELEASE:
        for rounding in (False,True):
            mj.mj_resetData(m,d)
            for field,x in streams.items():
                getattr(d,field)[:] = x[lane].astype(np.float32) if rounding else x[lane]
            steps = []
            for _ in range(rigid.STEPS):
                mj.mj_step(m,d)
                require(not d.warning.number.any())
                steps.append(dict(velocity=d.joint("object").qvel.tolist(), contacts=contacts(m,d),
                                  center=d.body("article").xipos.tolist(),
                                  nefc=int(d.nefc), iterations=int(d.solver_niter.max())))
            require(abs(d.time-.005) < 1.e-8)
            if not rounding:
                require(np.array_equal(d.qpos,saved["pos"][0,lane]) and
                        np.array_equal(d.qvel,saved["vel"][0,lane]), "Original CPU endpoint changed")
            rows.append(dict(lane=lane, rounded=rounding, history=steps))
    options = {k:float(getattr(m.opt,k)) for k in ("impratio","timestep","iterations","tolerance",
               "enableflags","disableflags","ccd_iterations","ccd_tolerance","integrator","cone","solver")
               if hasattr(m.opt,k)}
    model = {k:sha(getattr(m,k).tobytes()) for k in ("geom_size","geom_pos","geom_quat","geom_friction",
             "geom_solref","geom_solimp","geom_condim","geom_priority","body_mass","body_inertia")}
    elapsed = time.perf_counter()-start
    save(dest,dict(version=mj.__version__,reference=original_report["sha256"],options=options,
                   model=model,geoms=rigid.inventory(m)["geom"],rows=rows,measured_s=elapsed))
    print(mj.__version__,len(rows)*rigid.STEPS,"steps. Eight frozen endpoints matched. Seconds",elapsed)


def wrench(contact,center):
    """Sum in a common world frame about the article COM, including contact torque."""
    import numpy as np
    require(contact["sign"] in (-1,1))
    frame = np.asarray(contact["frame"],dtype=np.float64)
    local = np.asarray(contact["force"],dtype=np.float64).reshape(2,3)
    force,torque = contact["sign"]*(local @ frame)
    return np.r_[force,torque+np.cross(np.asarray(contact["point"])-center,force)]


def trace(history):
    """Order-independent active pair multiset and net wrench on the article for each step."""
    import numpy as np
    pairs,net,velocity = [],[],[]
    for row in history:
        contacts = [c for c in row["contacts"] if c["constrained"]]
        pairs.append(sorted(tuple(sorted(c["geom"])) for c in contacts))
        net.append(sum((wrench(c,np.asarray(row["center"])) for c in contacts),np.zeros(6)))
        velocity.append(row["velocity"])
    require(len(history) == 20 and np.isfinite(net).all() and np.isfinite(velocity).all())
    return pairs,np.asarray(net),np.asarray(velocity,dtype=np.float64)


def difference(a,b):
    import numpy as np
    pa,na,va = a
    pb,nb,vb = b
    def first(seq):
        return next((i for i,d in enumerate(seq,1) if d),None)
    angular = np.linalg.norm(va[:,3:]-vb[:,3:],axis=1)
    linear = np.linalg.norm(va[:,:3]-vb[:,:3],axis=1)
    moment = np.linalg.norm(na[:,3:]-nb[:,3:],axis=1)
    return dict(first_pair_change=first(u != v for u,v in zip(pa,pb,strict=True)),
                peak_force_N=float(np.linalg.norm(na[:,:3]-nb[:,:3],axis=1).max()),
                peak_moment_Nm=float(moment.max()),moment_step=int(moment.argmax()+1),
                first_angular_over_limit=first(angular > .10),peak_angular=float(angular.max()),
                final_angular=float(angular[-1]),final_linear=float(linear[-1]))


def release_history(counts,contact,velocity,lane):
    import numpy as np
    history = []
    for k,amount in enumerate(counts[:,lane]):
        count = int(amount[0])
        require(0 <= count <= contact.shape[2])
        # No wrench is measured when no contact exists. The center is immaterial there.
        center = np.zeros(3) if not count else contact[k,lane,0,23:26]
        contacts = []
        for x in contact[k,lane,:count]:
            require(x[26] in (0.,1.) and np.array_equal(x[23:26],center))
            contacts.append(dict(geom=x[:2].astype(int).tolist(),point=x[4:7],
                                 frame=np.stack([x[7:10],x[16:19],x[19:22]]),force=x[10:16],
                                 sign=int(x[22]),constrained=bool(x[26])))
        require(sum(c["constrained"] for c in contacts) == int(amount[1]+amount[2]))
        history.append(dict(contacts=contacts,velocity=velocity[k,lane],center=center))
    return history


def compare_release(counts,contact,velocity):
    """Run only after all predictions and their flags are fixed."""
    source,refs = {},{}
    for key,version in VERSIONS.items():
        raw = read(OUT/(key+".json"))
        record = json.loads(raw)
        require(record["version"] == version and record["reference"] == original(key)[1]["sha256"])
        source[key] = sha(raw)
        for row in record["rows"]:
            refs[key,row["lane"],row["rounded"]] = trace(row["history"])
    require(len(refs) == 4*len(RELEASE))
    lanes = []
    for lane in RELEASE:
        gpu = trace(release_history(counts,contact,velocity,lane))
        native,host = refs["native",lane,False],refs["host",lane,False]
        lanes.append(dict(lane=lane,cpu_versions=difference(native,host),gpu_native=difference(gpu,native),
                          gpu_host=difference(gpu,host),gpu_host_rounded=difference(gpu,refs["host",lane,True]),
                          host_rounding=difference(host,refs["host",lane,True]),
                          native_rounding=difference(native,refs["native",lane,True])))
    return dict(sha256=source,lanes=lanes)


def screen(checks,clocks):
    """Count a missed tolerance violation against either independent control."""
    runs = []
    for host, native, measured in zip(checks["host"],checks["native"],clocks,strict=True):
        bad = set(host["failures"]) | set(native["failures"])
        veto = set(measured["flagged"])
        require(host["n"] == native["n"] and (bad | veto) <= set(range(host["n"])))
        runs.append(dict(sent_to_control=len(veto),retained=host["n"]-len(veto),violations=sorted(bad),
                         missed=sorted(bad-veto),extra=sorted(veto-bad)))
    require(runs)
    return dict(runs=runs,consistent=all(r == runs[0] for r in runs),
                all_lane_agreement=all(not r["violations"] for r in runs),
                caught_all=all(not r["missed"] for r in runs))


if __name__ == "__main__":
    args = sys.argv[1:]
    mode = args[-1]
    require(mode in VERSIONS and os.sched_getaffinity(0) == {28} and
            os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if mode == "native" else ".local/gpu"))
    if len(args) == 1:
        cool.MODULES += ("cx.plate_contact",)
        sys.argv[1:] = ["--light","cx.plate_contact","release",mode]
        cool.main()
    else:
        require(args == ["release",mode])
        predict(mode)
