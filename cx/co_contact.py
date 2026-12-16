"""Queue the same fixed-pose contact sweeps without changing any material or wrench kernel."""
import json
from types import SimpleNamespace
import sys
import time

from .co_run import JOBS,inherited,require
from .feed import DURATION,RATIOS,permit,save
from .reference import ROOT,sha


def queued(wp,inputs,bench):
    """Preload the independent poses. Preserve all vertex, friction and diagnostic outputs."""
    import numpy as np
    from cxcloth.coupled_setup import device_hand
    states = []
    forces = wp.zeros((24,10644),dtype=wp.vec3l)
    response = wp.zeros((24,2,3),dtype=wp.vec3d)
    flags = wp.zeros((24,14),dtype=float)
    for a,x,packets in inputs:
        g = a.g
        material = np.vstack([np.tile([r,rho,2-j],(n,1)) for j,(n,r,rho) in enumerate(a.stack.strata)])
        n = len(g.vertices)
        require(n==10644 and packets.shape==(6,2,6,3))
        s = SimpleNamespace(dt=a.config["dt"],fixed=True,sheet=g,x=wp.array(x,dtype=wp.vec3d),
                            v=wp.zeros(n,dtype=wp.vec3),faces=wp.array(g.triangles,dtype=wp.vec3i),
                            force=wp.zeros(n,dtype=wp.vec3l),high=wp.zeros(10,dtype=float),
                            material=wp.array(material,dtype=wp.vec3))
        h = device_hand(a,s)
        pose = wp.array(packets,dtype=wp.vec3d)
        memory = wp.empty((6,*h.memory.shape),dtype=wp.vec3)
        h.pose.assign(packets[0])
        h.before(s,0)
        states.append((s,h,pose,memory))
    wp.synchronize_device()
    with wp.ScopedCapture() as captured:
        for j,(s,h,pose,memory) in enumerate(states):
            count = h.memory.shape[0]*h.memory.shape[1]
            for k in range(6):
                row = j*6+k
                wp.copy(h.pose,pose,src_offset=k*12,count=12)
                h.memory.zero_()
                h.high.zero_()
                s.high.zero_()
                for tick in range(bench.SUBSTEPS):
                    s.force.zero_()
                    h.before(s,tick)
                wp.copy(response,h.output,dest_offset=row*6,count=6)
                wp.copy(flags,s.high,dest_offset=row*14,count=10)
                wp.copy(flags,h.high,dest_offset=row*14+10,count=4)
                wp.copy(forces,s.force,dest_offset=row*10644,count=10644)
                wp.copy(memory,h.memory,dest_offset=k*count,count=count)
    start,end = wp.Event(enable_timing=True),wp.Event(enable_timing=True)
    def one():
        wp.record_event(start)
        wp.capture_launch(captured.graph)
        wp.record_event(end)
        out = response.numpy()/bench.SUBSTEPS
        data = flags.numpy()
        require(np.isfinite(data).all() and not data[:,:11].any() and not data[:,13].any(),
                "Unexpected contact flags")
        return out,wp.get_event_elapsed_time(start,end)*.001
    def inspect(replies):
        return dict(replies=replies,force=forces.numpy(),**{
            "memory"+str(j):m.numpy() for j,(_,_,_,m) in enumerate(states)})
    return one,inspect


def agreement(bench,data,raw,expected):
    cpu = bench.cross(data,raw)
    prior = bench.cross(data,expected)
    return dict(cpu=cpu,cuda=prior,exact=bool(cpu["valid"] and prior["valid"] and
                prior["vertex_N"]==prior["memory_m"]==0 and prior["replies"]["exact"]))


def phase(idx,baseline,sync,run,guard):
    import numpy as np
    synchronous = idx in (0,len(RATIOS)-1)
    replies = []
    device_s = 0.
    begin = time.time()
    start,cpu = time.monotonic(),time.process_time()
    while time.monotonic()-start<DURATION:
        if synchronous:
            reply = sync()
        else:
            guard.check()
            reply,measured = run()
            device_s += measured
        replies.append(reply)
    wall,cost = time.monotonic()-start,time.process_time()-cpu
    end = time.time()
    stack = np.stack(replies)
    require(abs(end-begin-wall)<.05 and stack.shape[1:]==baseline.shape)
    return dict(index=idx,ratio=RATIOS[idx],mode="sync" if synchronous else "queued",
                n=len(replies),exact=bool(np.all(stack==baseline)),wall_s=wall,cpu_s=cost,
                event_s=None if synchronous else device_s,begin=begin,end=end,
                replies_sha256=sha(stack.tobytes()))


def run(folder):
    inherited(folder)
    from .cuda_wait import configure
    policy = configure("block")
    import numpy as np
    import warp as wp
    from cxcloth import coupled_speed as bench
    from robot.weave import device
    require(bench.COUNT==24 and bench.SUBSTEPS==60)
    inputs,identity = bench.fixtures()
    cpu,raw = bench.original(identity)
    require(cpu["valid"] and cpu==json.loads((ROOT/"cxcloth/results/cxcloth10_cpu.json").read_bytes()))
    phases = []
    with device(dict(device="cuda:0"),1024) as guard:
        wp.config.quiet = True
        plans = [bench.make_exchange(wp,*args,True) for args in inputs]
        control,_ = bench.measure(plans,guard,capture=True)
        test,inspect = queued(wp,inputs,bench)
        first,_ = test()
        begin = agreement(bench,inspect(first),raw,control)
        ok = bench.validate(inspect(first),identity["cells"])
        save(folder/"proof.json",dict(**begin,static=ok))
        require(begin["exact"] and ok["valid"],"Changed CPU, CUDA or static contact evidence")
        def sync():
            result,_ = bench.measure(plans,guard)
            return result["replies"]
        for i in range(len(RATIOS)):
            if not permit(folder,i):
                print("No promotion to stage",i,flush=True)
                break
            r = phase(i,control["replies"],sync,test,guard)
            save(folder/f"phase-{i}.json",r)
            phases.append(r)
            print("Contact",i,r["mode"],r["ratio"],r["n"],round(24*r["n"]/r["wall_s"],1),
                  "exchanges/s, CPU",round(100*r["cpu_s"]/r["wall_s"],2),flush=True)
            if not r["exact"]:
                break
        last,_ = test()
        data = inspect(last)
        finish = agreement(bench,data,raw,control)
        guard.check()
    disk = folder/"states.npz"
    with disk.open("xb") as f:
        np.savez_compressed(f,**data)
    files = {p:sha((ROOT/"cx"/p).read_bytes()) for p in ("feed.sh","feed.py","CO_CONTACT.md")}
    save(folder/"result.json",dict(batch="cxdual01",task="contact",additional_task_rows=0,policy=policy,
         records=phases,source=files,states_sha256=sha(disk.read_bytes()),proof=begin,finish=finish,
         cpu_sha256=cpu["data_sha256"],control=sha(control["replies"].tobytes())))


if __name__=="__main__":
    name, = sys.argv[1:]
    run(JOBS/"cxdual01"/name)
