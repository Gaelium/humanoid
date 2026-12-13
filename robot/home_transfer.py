"""Generate independent, mobile household trials from compact frozen inputs."""
import numpy as np

from . import home,home_motion as motion,home_domain as domain
from .ledger import canonical,digest
from .home_layout import nominal,FULL


KEEP=("dock_mm dock_deg prior_mm acquired_ms carry_fraction first_loss drift_mm overlap_ms "
      "clear_s rise_mm open_result stroke_mm peak_scrub_N end_mm heading_deg tilt_deg free "
      "retreat_mm speed_m_s reach_min_mm duty_ratio wrist_Nm wrist_N tip_mm wheel_slip_mm "
      "interference initial_sha256 final_sha256 reference_speed_ratio housing_margin_mm "
      "deepest saturated_fraction peak_tilt_deg supported_s xyz_mm").split()


def faults(p):
    z=p.check
    events=[]
    if z["reach_mm"]<0:
        events.append("reach")
    for k,v in zip(("lift","shoulder","elbow","yaw","pitch","roll"),z["axis_margin"],strict=True):
        if v<0:
            events.append("axis_"+k)
    if z["speed_ratio"]>1.001:
        events.append("speed")
    assert (not events)==z["feasible"]
    return events


def commands(c):
    task=c["task"]
    if task not in FULL or c["mode"] not in ("M","E"):
        raise ValueError("Use a rigid action and a known scene")
    room=nominal(task) if c["cell"]=="nominal" else domain.conditions(c)
    return plan_in_room(c,room)


def plan_in_room(c,room):
    """The reference search can also operate on an independently observed world model."""
    task=c["task"]
    if room["item"]!=task or task not in FULL:
        raise ValueError("Requested item differs from scene")
    settings=domain.program(c,room)
    if "camera_mount" in c:
        settings.update(camera_mount=c["camera_mount"])
    settings.update(neutral=True,dt=c.get("dt",.00025),swing=c.get("swing",False))
    if "design" in c:
        settings.update(design=c["design"])
    if c.get("band"):
        if task not in ("scrubber","palmbrush"):
            raise ValueError("Wipe audit needs a handheld cleaning implement")
        settings["band"]=True
        if c.get("sponge_k"):
            if task!="scrubber" or not 600.<=c["sponge_k"]<=6000.:
                raise ValueError("Use a stated sponge compliance")
            settings["sponge_k"]=c["sponge_k"]
        if "press_depth" in c:
            if not 0.<=c["press_depth"]<=.0025:
                raise ValueError("Keep enough height to protect the surface from the fingers")
            settings["press_depth"]=c["press_depth"]
    if c.get("clearance"):
        settings["clearance"]=True
    if c.get("carrier"):
        if not c.get("clearance"):
            raise ValueError("Need the clearance planner for the carriage profile")
        settings["carrier"]=True
    if c.get("upward"):
        if not c.get("carrier") or task!="handoff":
            raise ValueError("Use the angled handover with an upward donor release")
        settings["upward"]=True
    if c.get("trim_force"):
        if not c.get("align") or task not in ("plate","bowl"):
            raise ValueError("Force selection requires a known two-sided grip")
        settings["trim_force"]=True
    if c.get("align"):
        if task not in ("bowl","plate","spoon"):
            raise ValueError("Use a tilted dish or a stem grip")
        settings["maneuver"]="stem" if task=="spoon" else "normal"
    if c.get("along"):
        if settings["maneuver"]!="normal":
            raise ValueError("Tangential entry requires a tilted rim")
        settings["along"]=True
    if c.get("shallow"):
        if not c.get("along"):
            raise ValueError("Use the same wall alignment during a shallow approach")
        settings["shallow"]=True
    if c.get("load_audit"):
        settings["load_audit"]=True
    if c.get("landing"):
        if not c.get("shallow") or c["landing"] not in ("staged","wrist"):
            raise ValueError("Use a staged or feedback-assisted two-hand placement")
        settings["landing"]=c["landing"]
    if c.get("short_end"):
        settings["short_end"]=c["short_end"]
    if c.get("low_return"):
        settings["low_return"]=True
    if c.get("routes"):
        from .home_routes import choose
        return choose(settings,room,faults)
    opts=domain.offsets(room) if c["repark"] else (0.,)
    log=[]
    for move in opts:
        shifted=domain.shift(room,move)
        z=dict(settings,room=shifted)
        program=motion.make(z)
        failures=faults(program)
        log.append(dict(mm=move*1000,flags=failures))
        if not failures:
            break
    return z,program,dict(stops=log,room_sha256=digest(canonical(room).encode()),
                          time_s=program.duration,executed=not failures)


def solve(c,row,capture=None):
    cmd,p,record=commands(c)
    if c.get("cohort"):
        from .home_holdout import audit
        record["preflight"]=audit(domain.conditions(c),cmd,p)
        if record["executed"]:
            recipe=[p.names,p.grips,float(p.gap),float(p.effort),list(map(float,p.path.t)),
                    np.asarray(p.path.values,dtype=float).tolist()]
            record["path_sha256"]=digest(canonical(recipe).encode())
    if not record["executed"]:
        # Don't instantiate or silently clip an invalid reset pose.
        events=sorted(set(f for trial in record["stops"] for f in trial["flags"]))
        row.update(assets_sha256=digest(canonical(cmd).encode()),metrics=dict(**record,program=p.check),
                   events=events,event_s={k:0. for k in events},cause="reference",outcome="fail")
        return
    home.solve(cmd,row,capture)
    summarize(c,row,record)


def summarize(c,row,record):
    m=row["metrics"]
    if c.get("compact") and "drift_mm" in m:
        small={k:m[k] for k in KEEP if k in m}
        if c.get("cohort") or c.get("camera_mount"):
            small.update({k:m[k] for k in ("delay_ms","frames_sent","frames_lost","longest_gap_ms",
                                           "encoder_rms","encoder_peak","limit_excess","hard_stop_excess",
                                           "static_mm","program") if k in m})
        if "touch" in m:
            small["touch"]=m["touch"]
        if "band" in m:
            small["band"]=m["band"]
        if "landing" in m:
            small["landing"]=m["landing"]
        if "support_audit" in m:
            small["support_audit"]=m["support_audit"]
        if "jaw_drive" in m:
            small["jaw_mm_s"]=max(q["slider_mm_s"] for q in m["jaw_drive"].values())
        if m.get("housing") and c.get("summary"):
            key=min(m["housing"],key=lambda k:m["housing"][k]["mm"])
            small["worst_housing"]=dict(pair=key,**m["housing"][key])
        elif "housing" in m:
            small["housing"]=m["housing"]
        # Keep one sample before and after each first event. The exact
        # command law, initial conditions and end state remain replayable.
        times=np.array([a[0] for a in m["trace"]])
        indices={0,len(times)-1}
        for when in row["event_s"].values():
            j=int(np.searchsorted(times,when))
            indices.update(i for i in (j-1,j) if 0<=i<len(times))
        small["samples"]=[m["trace"][i] for i in sorted(indices)]
        row["metrics"]=small
    row["metrics"].update(record)
