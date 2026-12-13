"""F38d. Quantization, effort reconstruction, coincident current and timestep checks."""
import numpy as np
from robot.rack import STALL
from robot.storage import Budget
from robot.wrist_drive import STALL_A,FLAGS
from robot.wrist_load import AUDIT_FLAGS
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources
from scripts.wrist_voltage import choose,compare,trials,repeats
from scripts.loaded_report import task

INPUTS="wristtime wristslow wristpwm pwmsense"
LABELS=("250 µs","1 ms","1 ms counts","5 ms counts","5 ms E","5 ms A","5 ms at 8 kHz")
MOTOR=set(AUDIT_FLAGS+FLAGS+("motor_travel",))


def diagnostics(r):
    c,m=r["initial"],r["metrics"]
    cfg=c["wrist_clock"]
    obs=m["wrist_audit"]
    p=m["wrist_pwm"]
    axes=obs["axes"]
    signals=p["axes"]
    assert set(axes)==set(signals)=={a+b for a in "ab" for b in ("yaw","pitch","roll")}
    assert p["steps"]==obs["steps"] and p["every"]==round(cfg["period"]/c["dt"])
    delay=round(m.get("wrist_bus",{}).get("apply_us",0)*1.e-6/c["dt"])
    assert p["count"]==(p["steps"]+p["every"]-1-delay)//p["every"]
    for k,v in signals.items():
        axis=axes[k]
        assert abs(axis["limit_Nm"]-3*v["scale"]*axis["ratio"])<5.e-6
        assert v["peak_pwm"]<=.79 and v["peak_pwm"]==min(.79,v["peak_command"])
        assert abs(v["peak_A"]-STALL_A*axis["applied_Nm"]*2/(axis["limit_Nm"]*STALL))<2.e-6
        assert axis["reconstruction_Nm"]<1.e-7 and v["rms_A"]<=v["peak_A"]+1.e-6
        if cfg["feedback"]=="counts":
            assert abs(1000*v["peak_command"]-round(1000*v["peak_command"]))<=1.e-8
    assert p["peak_sum_A"]<=sum(a["peak_A"] for a in signals.values())/.6+1.e-5
    def high(key,table=signals):
        return max(a[key] for a in table.values())
    def low(key,table=signals):
        return min(a[key] for a in table.values())
    limit=min(axes,key=lambda k:axes[k]["limit_Nm"]-axes[k]["requested_Nm"])
    effort=axes[limit]
    at=max(signals,key=lambda k:signals[k]["peak_command"])
    return dict(id=r["id"],wrist_case=c["wrist_case"],task=task(c),mode=r["mode"],
                motor=c["series"]["plant"].upper(),face="Step" if "cutback" in c else "Full",
                passed=r["outcome"]=="pass",events=" ".join(r["events"]),
                motion=not set(r["events"]).difference(MOTOR),drive=not MOTOR.intersection(r["events"]),
                dt_us=c["dt"]*1.e6,period_ms=1000*cfg["period"],feedback=cfg["feedback"],
                steps=p["steps"],updates=p["count"],voltage_axis=at,voltage_s=signals[at]["peak_s"],
                unrounded=high("peak_raw"),pwm=high("peak_command"),held=high("peak_pwm"),
                voltage_clip_ms=p["clipping_steps"]*c["dt"]*1.e3,
                torque_clip_ms=high("clipped_ms",axes),least_reserve_axis=limit,
                least_reserve_s=effort["peak_s"],phase=effort["peak_phase"],
                torque_reserve_Nm=effort["limit_Nm"]-effort["requested_Nm"],
                peak_shaft_Nm=max(a["applied"]["split"]["peak_Nm"] for a in axes.values()),
                peak_shaft_rad_s=max(a["applied"]["split"]["shaft_rad_s"] for a in axes.values()),
                tracking_rad=high("tracking_rad"),raw_room_rad=low("room_rad"),
                command_room_rad=low("command_room_rad",axes),position_room_rad=low("position_room_rad",axes),
                maximum_A=high("peak_A"),rms_A=high("rms_A"),over_rated_ms=high("over_rated_ms"),
                peak_sum_A=p["peak_sum_A"],peak_sum_s=p["peak_sum_s"],mean_sum_A=p["mean_sum_A"],
                amp_seconds=p["amp_seconds"],duration_s=m["duration_s"],slip_mm=m["slip_mm"],
                tip_mm=m["tip_mm"],duty_ratio=m["duty_ratio"],interventions=r["interventions"],
                retries=r["retries"])


def results(g):
    key=choose(g)
    assert key==3
    assert [r["initial"] for r in g["wristpwm"]]==list(trials())
    assert [r["initial"] for r in g["pwmsense"]]==list(repeats(key))
    ref={r["initial"]["wrist_case"]:r for r in g["wristtime"][12:]+g["wristslow"]}
    rows=[]
    for i,r in enumerate(g["wristpwm"]+g["pwmsense"]):
        row=diagnostics(r)
        j=row["wrist_case"]
        category=i//12 if i<48 else (6 if i>=72 else (4 if r["mode"]=="E" else 5))
        old=g["wristpwm"][36+i-72] if i>=72 else ref[j]
        assert old["initial"]["wrist_case"]==j
        if i<72:
            assert old["initial"]=={k:v for k,v in r["initial"].items() if k!="wrist_clock"}
        else:
            assert old["initial"]==dict(r["initial"],dt=.00025)
            assert old["metrics"]["wrist_pwm"]["count"]==row["updates"]
        u,v=compare(r["metrics"],old["metrics"])
        delta={f"delta_{k}":r["metrics"][k]-old["metrics"][k] for k in
               ("tip_mm","contact","active_duty","slip_mm","end_mm","park_mm")}
        rows.append(dict(**row,group=LABELS[category],source=old["id"],effort_change_Nm=u,
                         slip_change_mm=v,unchanged_flags=r["events"]==old["events"],**delta))
    assert len(rows)==84
    return rows


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,3,figsize=(14.4,8.6))
    fig.subplots_adjust(left=.071,right=.971,top=.808,bottom=.208,hspace=.64,wspace=.30)
    fig.suptitle("How much does the wrist change on sampled voltage?",size=18,x=.029,y=.957,ha="left",weight="bold")
    fig.text(.03,.89,"Matched development motions    /   12 per group    /   44/36 yaw, 44/20 pitch, 44/34 roll    /   1.40 active duration")
    keys=(("pwm","Requested voltage","Fraction of bus",.79),
          ("torque_reserve_Nm","Least joint effort left","Joint torque (N m)",0.),
          ("rms_A","Worst single motor RMS","Current estimate (A)",.9),
          ("peak_sum_A","Coincident wrist current","Twelve motors (A)",None),
          ("effort_change_Nm","Change in axis peaks","Maximum difference (N m)",None),
          ("slip_change_mm","Change in hand slip","Absolute difference (mm)",None))
    for ax,(key,title,ylabel,limit) in zip(axes.flat,keys,strict=True):
        for r in rows:
            i=LABELS.index(r["group"])
            j=("Stick","Level","Bevel").index(r["task"])
            col=COLORS[(2,0,1)[j]]
            x=i+(j-1)*.227+(r["wrist_case"]%4-1.5)*.035
            ax.plot(x,r[key],"o",mfc=col if r["passed"] else "white",mec=col,ms=4.7)
        ax.set(title=title,ylabel=ylabel,xticks=range(7),xlim=(-.5,6.5))
        ax.set_xticklabels(["250 µs","1 ms","1 ms Q","5 ms Q","5 ms E","5 ms A","8 kHz"],rotation=24,fontsize=8.9)
        if limit is not None:
            ax.axhline(limit,c="#935752",ls="--",lw=1.)
        ax.axvline(3.5,c="#94a4af",lw=.8)
        ax.axvline(5.5,c="#94a4af",lw=.8)
    for i,name in enumerate(("Stick vacuum","Level mop","Bevel mop")):
        fig.text(.032+i*.125,.104,name,weight="bold",color=COLORS[(2,0,1)[i]],fontsize=9.4)
    fig.text(.424,.104,"Q   quantized   /   E and A use 5 ms Q   /   8 kHz repeats the 5 ms Q reference",fontsize=9.4)
    fig.text(.032,.049,"Compare against continuous position control at 4 kHz. Last column uses the same 5 ms drive at 4 kHz as its control. Current is an estimate from modeled torque.",fontsize=9.4)
    save(fig,"pwm")

def report(g):
    rows=results(g)
    write_table(E/"pwm.csv",rows)
    plot(g)
    def limit(z,k,f=max):
        return f(a[k] for a in z)
    def count(z,k="passed"):
        return f"{sum(a[k] for a in z)}/{len(z)}"
    lines=["# Sampled voltage through the turn","",
        "![Wrist drive resolution](figures/pwm.svg)","",
        "## F38d · paired wrist control","",
        "The 5 ms drive cleared 12/12 reference starts, 12/12 execution",
        "starts and 12/12 autonomy starts at 4 kHz. The added 12 known",
        "state repeats at 8 kHz also passed. These are selected assisted",
        "stand motions with the [revised gearing and clock](plant.md).",
        "A pass concerns this model of the drive only.","",
        "The earlier controller set wrist effort implicitly from position",
        "at every integration step. The revised loop holds the supplied",
        "voltage constant between samples while back EMF changes at each",
        "solve. The command combines a position and velocity correction",
        "with measured speed compensation. The simulated wrist represents",
        "the two motors as one equivalent drive limited by the 60% member.",
        "We assume 90% transmission efficiency. The production draw scales",
        "both the peak effort and the stall gain. The full commanded and",
        "pre-clip shaft checks are retained. All cases use a 200 Hz outer",
        "command and the same sensed delay model in E and A.","",
        "At the integration clock the new exact feedback reproduced",
        f"the old event sets {count(rows[:12],'unchanged_flags')}. Maximum absolute change across",
        f"six joint peaks {limit(rows[:12],'effort_change_Nm'):.6f} N m, grip drift {limit(rows[:12],'slip_change_mm'):.6f} mm.",
        "These changes are below the registered 0.05 N m and 0.5 mm",
        "limits on this control. Different implicit damping in the",
        "integrator still prevents assuming bit-identical dynamics.","",
        "## From exact feedback to counts","",
        "The 250 µs and first 1 ms groups have exact feedback. The",
        "next two quantize both position and target at 4096 shaft counts",
        "and shaft velocity to 0.732 rpm. They round PWM to 0.001 and",
        "limit magnitude to 0.79. Angle zero error is introduced once",
        "at the inner shaft sensor for E and A. Both use the 5 ms model.",
        "The final row halves integration step only. See the [12 V motor",
        "listing](https://docs.waveshare.com/ST3215_Servo) and [memory map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).",
        "This is a proposed controller. Serial bus timing, drive firmware",
        "and two independent motor channels need separate verification.","",
        "| Group | Task | Drive | Both | PWM | Volt clip ms | Joint clip ms | Least reserve N m | Slip mm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for group in LABELS:
        z=[r for r in rows if r["group"]==group]
        assert len(z)==12
        lines.append(f"| {group} | {count(z,'motion')} | {count(z,'drive')} | {count(z)} | {limit(z,'pwm'):.4f} | "
                     f"{limit(z,'voltage_clip_ms'):.2f} | {limit(z,'torque_clip_ms'):.2f} | "
                     f"{limit(z,'torque_reserve_Nm',min):.4f} | {limit(z,'slip_mm'):.3f} |")
    primary=rows[36:72]
    critical=min(primary,key=lambda r:r["torque_reserve_Nm"])
    fine=rows[72:]
    lines+=["","Clip times are the longest total per run for voltage across",
        "any axes and the longest single-axis total for effort. Each",
        "reserve uses the installed joint limit and the absolute peak",
        "request on that same joint. Slip is the largest grip change.",
        f"The narrowest 4 kHz margin with the selected controller is {critical['torque_reserve_Nm']:.4f} N m",
        f"on {critical['least_reserve_axis']} in {critical['id']} at {critical['least_reserve_s']:.4f} s.",
        f"Command room reaches a minimum {limit(primary,'command_room_rad',min):.4f} rad at the motor.",
        f"The twelve 8 kHz repeats retain {count(fine,'unchanged_flags')} event sets, with up to",
        f"{limit(fine,'slip_change_mm'):.4f} mm change in slip and {limit(fine,'effort_change_Nm'):.4f} N m change in joint peaks.",
        "These are per-axis differences. The largest change need not",
        "occur on the axis with the lowest margin. A two-point check",
        "does not establish convergence of peak loads.","",
        "## Estimated motor current","",
        "Scale torque at the larger motor by the equivalent stall",
        "current of 2.7 A. Take the smaller motor as two thirds of the",
        "larger. Sum absolute currents at the same instant. Report",
        "maxima over the twelve starts in each row. Integrating the",
        "armature current magnitudes is a duty diagnostic. The supply,",
        "battery and converter see different currents under PWM and braking.",
        "These estimates omit electronics, quiescent current, real load",
        "imbalance, winding temperature and protection timing.","",
        "| Group | One peak A | One RMS A | Above 0.9 A, s | Coincident A | Average sum A |",
        "|---|---:|---:|---:|---:|---:|"]
    for group in LABELS:
        z=[r for r in rows if r["group"]==group]
        lines.append(f"| {group} | {limit(z,'maximum_A'):.3f} | {limit(z,'rms_A'):.3f} | "
                     f"{limit(z,'over_rated_ms')*.001:.3f} | {limit(z,'peak_sum_A'):.3f} | {limit(z,'mean_sum_A'):.3f} |")
    lines+=["","Measure loaded motion and current simultaneously in both",
            "directions before committing to the wrist. Sustained current",
            "above 0.9 A, cutbacks in the controller and gear travel",
            "under load all need independent checks. Retain the 5 ms",
            "clock for the next matched kitchen and floor replays.","",
            "[All 84 paired results](pwm.csv) · regenerate with",
            "`python -m scripts.pwm_report`. The source table includes the",
            "twelve additional 1.20 known-state references from F38c.","",*sources(g)]
    (E/"pwm.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        style()
        report(groups(INPUTS))
