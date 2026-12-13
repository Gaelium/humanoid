"""Uniform paired measurements for wrist and jaw drive comparisons."""
import numpy as np

from robot.bus_time import plan,ticks
from scripts.loaded_report import entry
from scripts.pwm_report import diagnostics
from scripts.stem_report import geometry


def reading(r):
    c,m=r["initial"],r["metrics"]
    e=entry(r)
    if "wrist_pwm" in m:
        e.update(diagnostics(r))
    dish=m.get("guide_sweep",{})
    if dish:
        geometry(dish)
        assert r["outcome"]=="fail" or (dish["lower_mm"]>=2. and dish["uncertainty_um"]<=10.)
    returns=m.get("recontact",{})
    if c["task"]=="sink":
        assert min(m["rail_calls"])>0 and "4.1.0" in r["environment"]
        np.testing.assert_allclose(np.abs(m["signed_mm"]),m["final_mm"],atol=1.e-6,rtol=0.)
    else:
        assert "3.3.7" in r["environment"]
    return dict(e,lower_mm=dish.get("lower_mm"),upper_mm=dish.get("upper_mm"),
                returns=returns.get("returns"),last_ms=returns.get("clear_ms"),
                return_N=returns.get("maximum_N"),contact_loss_ms=m.get("grip_loss_ms"),
                compression_mm=m.get("compress_mm"),head_N=m.get("peak_drag_N"),
                trigger=m.get("trigger_fraction"),pressure_N=m.get("mean_N"),
                coverage=m.get("area"),scrub_peak_N=m.get("force_max_N"),
                pressure_band=m.get("pressure_band"),floor_fraction=m.get("contact"))


def pair(r,prior):
    a=reading(prior)
    b=reading(r)
    assert all(b[k]==a[k] for k in ("seed","face","mode","motor","task"))
    b.update(original=prior["id"],previous=a["passed"],prior_flags=a["events"],
             changed=r["events"]!=prior["events"],prior_slip_mm=a["slip_mm"],
             prior_p05=a["p05"],prior_lower_mm=a["lower_mm"])
    for k in ("slip_mm","wrist_Nm","wheel_slip_mm","duration_s","duty_ratio","tip_mm",
              "shaft_mm_s","slider_mm_s","spring_N","grip_ratio","p05","pad_N","lower_mm",
              "brush_N","return_N","last_ms","peak_shaft_rad_s","pwm","torque_reserve_Nm","rms_A"):
        b["delta_"+k]=b[k]-a[k] if k in a and None not in (a[k],b[k]) else None
    return b


def traffic(r):
    c,m=r["initial"],r["metrics"]
    bus=m["wrist_bus"]
    tag=c["wrist_clock"]["wire"]
    scheme=plan(tag,c["dt"])
    p=m["wrist_pwm"]
    dt=c["dt"]
    n=p["steps"]
    assert n==round(m["duration_s"]/dt)
    assert p["every"]==ticks(5000,dt)
    assert (bus["schedule"],bus["slot_us"],bus["apply_us"])==(tag,scheme.slot,scheme.apply)
    seq=["yaw","pitch","roll"]
    assert bus["order"]==(seq[::-1] if scheme.last else seq)
    def issued(period,at):
        return (n+ticks(period,dt)-1-ticks(at,dt))//ticks(period,dt)
    assert bus["reads"]==(2*sum(issued(5000,i*scheme.slot) for i in range(6)) if scheme.slot else 0)
    assert p["count"]==issued(5000,scheme.apply)
    bits=max(bus["peak_pair_counts"].values())
    keys=dict(schedule=tag,wrist_us=scheme.apply,slot_us=scheme.slot,wrist_reads=bus["reads"],
              skew_counts=bits,order=" ".join(bus["order"]))
    assert set(m["jaw_drive"])=={"a","b"}
    for arm in ("a","b"):
        read,write=scheme.jaw(arm)
        d=m["jaw_drive"][arm]
        b=d["bus"]
        assert b["apply_us"]==write and b["read_us"]==read
        assert issued(1000,read)==b["reads"] and issued(1000,write)==b["writes"]==d["samples"]
        assert 0.<=b["peak_norm"]<=.790001
        keys.update({arm+"_"+k:b[k] for k in ("read_us","apply_us","reads","writes","peak_norm")})
    return keys


def high(rows,key):
    return max(r[key] for r in rows if r[key] is not None)


def low(rows,key):
    return min(r[key] for r in rows if r[key] is not None)


def change(rows,key):
    return max(abs(r["delta_"+key]) for r in rows if r["delta_"+key] is not None)


def count(rows,key="passed"):
    return sum(bool(r[key]) for r in rows)
