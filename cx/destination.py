"""Sufficient rigid-overlap tests on actual frozen goal regions. Analysis only."""
from math import cos,hypot,pi,radians,sin
import json
import sys
import time
from unittest.mock import patch

from . import twin
from .co_run import require,sha,JOBS,ROOT
from .feed import save
from .reference import FABLE,CHECKPOINT

PANEL = (("mug","room"),("mug","same"),("bowl","room"),("bowl","item"),
         ("plate","both"),("plate","item"))
C,S = cos(radians(12)),sin(radians(12))
TOL,MIN_OVERLAP = .025,.001
KEY = "destination"


def bounds(d,*,foot,z,neighbor,top,bottom,count,radial,width,height):
    """Cover a superset of admissible rigid placements with material witnesses."""
    require(min(d,foot,z,neighbor,top,bottom,radial,width,height)>=0 and count>=3)
    near,far = max(0.,d-TOL),d+TOL
    r = min(foot-.00025,(bottom-TOL+z*C-.0005)/S)
    require(r>0 and z*C-TOL-S*r>=-bottom+.00049 and z+TOL+S*r<top)
    limit = r*C-z*S+neighbor-MIN_OVERLAP
    base = dict(nominal_mm=1000*d,near_mm=1000*near,far_mm=1000*far,foot_mm=1000*foot,
                inner_disk_mm=1000*r,foot_limit_mm=1000*limit)
    if far<=limit:
        return dict(**base,blocked=True,witness="foot")
    low = max(near,limit)
    gamma = pi/count
    dr = max(abs(radial-low*cos(gamma)),abs(radial-far))
    dt = max(0.,far*sin(gamma)-width)
    max_xy = hypot(radial,width)
    tilt = (1.-C)*max_xy+height*S
    separation = hypot(dr,dt)+tilt
    vertical = (height*C-TOL-max_xy*S,height+TOL+max_xy*S)
    need = neighbor-MIN_OVERLAP
    cover = vertical[0]>-bottom+.00049 and vertical[1]<top-.00049 and separation<=need
    return dict(**base,blocked=cover,witness="foot and walls" if cover else None,
                wall_range_mm=[1000*low,1000*far],wall_distance_bound_mm=1000*separation,
                wall_limit_mm=1000*need,vertical_mm=[q*1000 for q in vertical])


def geometry(m,v,world):
    """Verify the assumed material points in local coordinates on every facet."""
    import mujoco as mj
    import numpy as np
    from robot.home_motion import destination
    box,cylinder = mj.mjtGeom.mjGEOM_BOX,mj.mjtGeom.mjGEOM_CYLINDER
    def close(actual,expected):
        require(np.allclose(actual,expected,rtol=0.,atol=2.e-8),"Unsupported primitive orientation")
    body = m.body("article").id
    foot,surface = m.geom("foot"),m.geom("surface")
    require(foot.type[0]==cylinder and surface.type[0]==box and foot.bodyid[0]==body
            and surface.bodyid[0]==0 and world["item"] in ("bowl","plate","mug"))
    close(foot.quat,[1.,0.,0.,0.])
    close(foot.pos,[0.,0.,.002])
    close(surface.quat,[1.,0.,0.,0.])
    close(surface.pos[2]+surface.size[2],world["z"])
    count = world.get("facets",16)
    first = m.geom("wall0")
    size = first.size
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation,first.quat)
    matrix = rotation.reshape(3,3)
    close(first.pos[1],0.)
    close(matrix[:,1],[0.,1.,0.])
    require(first.pos[0]>0 and min(size)>0)
    probe = first.pos+.4*size[2]*matrix[:,2]
    for j in range(count):
        a = 2*pi*j/count
        yaw = np.array([[cos(a),-sin(a),0.],[sin(a),cos(a),0.],[0.,0.,1.]])
        wall = m.geom(f"wall{j}")
        require(wall.bodyid[0]==body and wall.type[0]==box)
        q = np.empty(9)
        mj.mju_quat2Mat(q,wall.quat)
        close(wall.pos,yaw@first.pos)
        close(wall.size,size)
        close(q.reshape(3,3),yaw@matrix)
    target = destination(world)[0]+[world["drive"],0.,0.]
    close(target[2],world["z"])
    found = []
    for j in range(world["clutter"]):
        g = m.geom(f"neighbor{j}")
        require(g.bodyid[0]==0 and g.type[0]==cylinder)
        close(g.quat,[1.,0.,0.,0.])
        close(g.pos[2]-g.size[1],world["z"])
        require(all(abs(g.pos[:2]-surface.pos[:2])+g.size[0]<surface.size[:2]))
        close(v.geom(g.id).xpos,g.pos)
        d = float(np.linalg.norm(target[:2]-g.pos[:2]))
        props = dict(foot=float(foot.size[0]),z=float(foot.pos[2]),neighbor=float(g.size[0]),
                     top=float(2*g.size[1]),bottom=float(2*surface.size[2]),count=count,
                     radial=float(probe[0]),width=float(.99*size[1]),height=float(probe[2]))
        found.append(dict(neighbor=j,inputs=props,**bounds(d,**props)))
    return dict(target_mm=(target*1000).tolist(),neighbors=found,blocked=any(p["blocked"] for p in found))


def check(job):
    from fable import hardware,world
    from robot import home
    from . import rooms
    case = job.case
    rec = rooms.fixture(case)
    scene = rec["scene"]
    _,model,data,xml,_ = hardware.build(world.settings(dict(case,mode="M"),scene),world.stub_plan())
    reset,asset = home.state_hash(data),sha(xml.encode())
    ledger = {}
    for key in rooms.METHODS:
        path = JOBS/"cxrooms02/completed"/(key+job.key[1:]+".json")
        require(path.resolve()==path)
        raw = path.read_bytes()
        old = json.loads(raw)
        row, = old["rows"]
        require(row["configuration"]==key and row["scene_hash"]==row["room"]==rec["scene_sha256"]
                and row["seed"]==case["seed"] and row["valid"] and old["human_interventions"]==0)
        if key in "AB":
            require(reset==row["reset_sha256"] and asset==row["preflight_assets"])
        ledger[key] = dict(source=sha(raw),plan_s=row["plan_s"],cpu_s=old["cpu_s"],checks=row.get("checks"),
                           ran=bool(row["executed"]),credit=bool(row["credited"]),events=row["events"])
    return dict(job=job.key,task=case["task"],cell=case["cell"],scene=rec["scene_sha256"],
                asset=asset,initial=reset,ledger=ledger,**geometry(model,data,scene))


def worker(folder):
    twin.prepare(folder,KEY)
    import mujoco as mj
    from . import rooms,frozen
    require(mj.__version__=="3.3.7")
    subset = frozen.activate()
    jobs = {(j.case["task"],j.case["cell"]):j for j in rooms.schedule()[0] if j.variant=="B"}
    cpu = time.process_time()
    rows = [check(jobs[k]) for k in PANEL]
    save(folder/"result.json",dict(name=KEY,batch="cxgoal01",rows=rows,cpu_s=time.process_time()-cpu,
        checkpoint=CHECKPOINT,fable=FABLE,subset=subset,mujoco=mj.__version__,additional_task_rows=0,
        sources={f:sha((ROOT/"cx"/f).read_bytes()) for f in
                 ("destination.py","destination.sh","DESTINATION.md","rooms.py")}))


def report(folder):
    from .twin_read import measured
    g,r = measured(folder)
    require(g["name"]==r["name"]==KEY and r["batch"]=="cxgoal01" and r["mujoco"]=="3.3.7")
    require([(d["task"],d["cell"]) for d in r["rows"]]==list(PANEL))
    for d in r["rows"]:
        require(d["blocked"]==any(n["blocked"] for n in d["neighbors"]))
        for n in d["neighbors"]:
            verify = bounds(n["nominal_mm"]/1000.,**n["inputs"])
            require(verify["blocked"]==n["blocked"] and verify["witness"]==n["witness"])
    blocked = [d for d in r["rows"] if d["blocked"]]
    stats = {}
    for k in "BD":
        values = [d["ledger"][k] for d in blocked]
        stats[k] = dict(cpu_s=sum(d["cpu_s"] for d in values),checks=sum(d["checks"] for d in values),
                        wall_plan_s=sum(d["plan_s"] for d in values),executed=sum(d["ran"] for d in values))
    return dict(**r,guard=g,totals=stats,conflicts=len(blocked))


if __name__=="__main__":
    import re
    name = sys.argv[1]
    require(len(sys.argv)==(3 if name=="report" else 2))
    if name==KEY:
        with patch.dict(twin.TASKS,{KEY:("cx.destination",240.)}):
            twin.launch(KEY)
    elif name=="report":
        receipt, = sys.argv[2:]
        require(re.fullmatch("destination-[a-f0-9]{32}",receipt))
        print(json.dumps(report(twin.BASE/receipt),indent=2,sort_keys=True,allow_nan=False))
    else:
        require(re.fullmatch("destination-[a-f0-9]{32}",name))
        worker(twin.BASE/name)
