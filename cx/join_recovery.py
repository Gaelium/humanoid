"""cxjoin02. A direct G9 recovery comparison with a pre-motion camera intervention."""
from contextlib import contextmanager
from math import dist
import re
import sys
from unittest.mock import patch

from . import combine,join
from .co_run import require,sha
from .feed import save

BATCH = "cxjoin02"
ORIGINAL = (("cup","late"),("cup","still"),("block","early"),("spoon","late"),("cup","early"),
            ("block","still"),("block","late"),("spoon","still"),("spoon","early"))
SIDE = (("cup","late"),("cup","still"),("block","late"),("block","still"))
SIDES = {"cup":(930502,"room"),"block":(930575,"both")}
CASES = ORIGINAL+SIDE
EXTRA = (0,1,9,10)
FILES = join.FILES+("cx/join_recovery.py","cx/join_recovery.sh","cx/JOIN_RECOVERY.md")


def job(name):
    m = re.fullmatch("joinwatch(0|[1-9]|1[0-2])([ksivrmf])",name)
    require(m and (int(m[1]) in EXTRA or m[2] in "ksi"),"Not a registered recovery comparison")
    return int(m[1]),m[2]


def request(recover,index,code):
    from robot import home_domain,home_view
    task,kind = CASES[index]
    case, = [r for r in recover.g9_requests() if (r["task"],r["kind"])==(task,kind)]
    require(case["feedback_ms"]==20 and case["seed"]==71203 and case["sense_sides"]
            and case["camera_mount"]=="right" and case["cell"]=="nominal" and case["pulse"]==kind)
    case.update(mode="A")
    if index>=len(ORIGINAL):
        seed,cell = SIDES[task]
        scene = home_domain.generate(task,seed,cell)
        require(scene["skirt"]==1 and len(scene["neighbors"])==scene["clutter"]==2)
        case.update(room_spec=dict(scene,clutter=0,neighbors=[]),seed=seed)
    if code in join.MACHINES:
        case.update(variant=join.MACHINES[code])
    world = home_view.environment(case)
    require(not world.get("neighbors") and "room_spec" not in recover.brief(case))
    return case,world


def precheck(ex,room,detect):
    """Use only the calibrated observation and the donor's original comparison."""
    seen = ex.observe("pre_motion")
    ex.hold(ex.P["look_hold"],"Refresh")
    if seen is None:
        return ("unseen",)
    changes,values = detect(room,seen,ex.P)
    ex.note("compare",where="pre_motion",moved=changes,**values)
    if changes:
        return "moved",seen


@contextmanager
def early(recover,enabled):
    run = recover.Executor.attempt
    calls = []
    def check(ex,plan,info,room,commit):
        if not calls:
            require(ex.policy=="watch" and ex.P["look_hold"]==80 and commit)
            result = precheck(ex,room,recover.moved)
            calls.append(result[0] if result else "agree")
            if result:
                return result
        return run(ex,plan,info,room,commit)
    with patch.object(recover.Executor,"attempt",check if enabled else run):
        yield calls


@contextmanager
def recorder(cls,case,world,is_k):
    from cxsense.tape import Tape
    from robot import home,reacquire,home_motion
    import numpy as np
    seen = dict(steps=0,tape=Tape(),push=[])
    step = cls.step
    def capture(p,move,*args,**kwargs):
        i = p.i
        require(i==seen["steps"])
        if not i:
            seen.update(model=p.m,initial=home.state_hash(p.v))
        if i%10==0:
            seen["tape"].record(p,i/200.,None,move[0] if is_k else move)
        packet = step(p,move,*args,**kwargs)
        seen["steps"] += 1
        force = p.v.xfrc_applied[p.obj,:3]
        if np.any(force):
            require(force[0]==force[2]==0. and abs(force[1]/p.m.body_mass[p.obj]+8.6)<1e-12)
            seen["push"].append(i)
        if p.i==700:
            # Read only for scoring after the full wait. These fields never leave the observer.
            reference = reacquire.pose_after(world,p.item)
            target = home_motion.destination(reference)[0]+[reference["drive"],0.,0.]
            seen.update(post=home.state_hash(p.v),target_mm=(target*1000).tolist(),support_s=p.rest,
                        speed=float(np.linalg.norm(p.v.joint("object").qvel[:3])))
        return packet
    with patch.object(cls,"step",capture):
        yield seen
    onset = reacquire.ONSET[case["pulse"]]
    require("post" in seen and seen["push"]==([] if onset<0 else list(range(onset,onset+24))))


def checkpoint(folder,name,case,world):
    from robot import reacquire
    row,plans = {},[]
    native = reacquire.planning
    def timing(c,d):
        log = {}
        plan,choice = combine.record_time(log,native,c,d)
        if choice["executed"]:
            log.update(screen_mm=choice["stops"][choice["selected"]]["screen"]["mm"],
                       path=choice["path_sha256"],force_N=choice["effort_N"])
        plans.append(log)
        return plan,choice
    with recorder(reacquire.Session,case,world,True) as rec,patch.object(reacquire,"planning",timing):
        reacquire.solve(dict(case,policy="recover"),row)
    return row,plans,rec,[]


def donor(folder,name,case,world,ident,code):
    from fable import recover
    with recorder(recover.Plant,case,world,False) as rec,early(recover,code in "irmf") as calls:
        with combine.plans(ident["machine"],fast=code in "ivmf") as plans:
            row = recover.run_one(case,case["kind"],"A","stale","watch",options={})
    if "error" in row:
        raise RuntimeError(row["error"])
    require(len(plans)==len(row["plan_s"]))
    return row,plans,rec,calls


def accepted(done,events,interference,clock,scoring,action,plans):
    settled = scoring["support_s"]>=.25-1e-6 and scoring["speed"]<=.05
    error = dist(action["xyz_mm"],scoring["target_mm"]) if done else None
    placed = bool(done and error<=25 and action["tilt_deg"]<=12 and action["speed_m_s"]<=.05
                  and action["supported_s"]>=.25-1e-6 and action["free"])
    screens = [p["screen_mm"] for p in plans if "screen_mm" in p]
    screen = bool(screens and min(screens)>=0.)
    credit = placed and not events and not interference and settled and screen
    return dict(post_settled=settled,goal_error_mm=error,placed=placed,screen=screen,
                within_time=clock<=80.,strict=credit and clock<=80.,extended=credit)


def summarize(row,code,binding,scoring,plans,case):
    from cxsense.transfer_checks import channel
    k = code=="k"
    d = row["metrics" if k else "physical"]
    require(row["assets_sha256"]==binding["assets"] and d["initial_sha256"]==
            binding["initial"]==scoring["initial"])
    events = row["events" if k else "strict_events"]
    if k:
        elapsed = d["time_s"]
        attempts = d["attempts"]
        views = d["observations"]
        require(d["feedback_ms"]==20 and d["post_sha256"]==scoring["post"] and
                dist(d["desired_mm"],scoring["target_mm"])<1e-6 and d["room_sha256"]==binding["source_room"])
        raw = row["outcome"]=="pass"
    else:
        elapsed = row["sim_s"]
        attempts = row["attempts"]
        views = [r for r in row["log"] if r["what"]=="look"]
        require(row["room"]==binding["scene"] and row["policy"]=="watch" and row["source"]=="stale"
                and row["mode"]=="A" and row["kind"]==case[1] and row["looks"]==len(views))
        require(set(events)==set(row["monitor_events"])|set(row["session_events"])|set(row["task_failures"]))
        raw = bool(row["strict"])
    require(elapsed==scoring["steps"]/200. and views and ("interference" in d))
    expected = channel(binding["seed"],elapsed)
    require(all(expected[key]==d[key] for key in ("delay_ms","frames_lost")),"Actuator channel changed")
    done = bool(attempts and attempts[-1]["completed"])
    require(raw==(done and not events))
    action = attempts[-1]["action"] if done else None
    common = accepted(done,events,d["interference"],elapsed,scoring,action,plans)
    return dict(**common,raw=raw,done=done,contact=bool(d["interference"]),events=sorted(events),
            final=d["final_sha256"] if k else row["final_sha256"],image=views[0]["image_sha256"],
            frames_lost=d["frames_lost"],delay_ms=d["delay_ms"],sim_s=elapsed,attempts=len(attempts),
            looks=len(views),alarms=None if k else row["alarms"],declared=None if k else row["declared"],
            silent=None if k else bool(row["claimed"] and not common["placed"]),
            end_mm=action["end_mm"] if done else None,drift_mm=action["drift_mm"] if done else None,
            plan_cpu_s=sum(p["cpu_s"] for p in plans),plan_wall_s=sum(p["wall_s"] for p in plans),
            plan_overruns=sum(p["wall_s"]>(3.5 if j==0 else 2.) for j,p in enumerate(plans)))


def trial(folder,name):
    import mujoco as mj
    from . import frozen,forward,replay
    from robot import reacquire
    from robot.ledger import canonical
    require(mj.__version__=="3.3.7")
    index,code = job(name)
    fix = join.sources(FILES)
    fix["subset"] = frozen.activate()
    from fable import g7,recover
    require(recover.G9_WAIT==reacquire.WAIT==700 and recover.RATE==reacquire.RATE==200)
    case,world = request(recover,index,code)
    with forward.installed():
        mapped = dict(world)
        mapped.setdefault("neighbors",[])
        ident,_,_ = combine.inspect(case,mapped)
        ident["source_room"] = sha(canonical(world).encode())
        timing = {}
        if code=="k":
            raw,plans,rec,calls = combine.record_time(timing,checkpoint,folder,name,case,world)
        else:
            raw,plans,rec,calls = combine.record_time(timing,donor,folder,name,case,world,ident,code)
    tape = rec.pop("tape").save(rec.pop("model"),folder/"tapes",name)
    save(folder/"observation.json",g7.plain(dict(raw=raw,plans=plans,tape=tape,scoring=rec,pre_motion=calls)))
    values = summarize(raw,code,ident,rec,plans,CASES[index])
    replay.unpack(folder,dict(tape=tape,duration=values["sim_s"]))
    return g7.plain(dict(source=fix,index=index,code=code,case=CASES[index],binding=ident,plans=plans,
        tape=tape,values=values,elapsed=timing,scoring=rec,pre_motion=calls,
        observation=sha((folder/"observation.json").read_bytes())))


if __name__=="__main__":
    key, = sys.argv[1:]
    join.execute(key,BATCH,job,trial,"cx.join_recovery")
