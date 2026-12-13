"""Paired valve approach, support and drain placement at fixed dish timing."""
import numpy as np

from robot.sink import trajectory,valve_motion
from robot.storage import Budget
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources
from scripts.valve_timing import choose,starts,repeats
from scripts.pwm_report import diagnostics
from scripts.wrist_voltage import compare

INPUTS="drivesink valvelead tapcheck"


def row(r,old):
    m,c=r["metrics"],r["initial"]
    baseline=old["metrics"]
    assert "MuJoCo-4.1.0" in r["environment"]
    assert m["rail_backend"]==baseline["rail_backend"] and m["duration_s"]==baseline["duration_s"]
    if c["dt"]==old["initial"]["dt"]:
        assert r["assets_sha256"]==old["assets_sha256"]
    assert {k:v for k,v in c.items() if k not in ("valve_lead","dt")}=={
        k:v for k,v in old["initial"].items() if k not in ("valve_lead","dt")}
    assert c["wrist_clock"]==dict(period=.005,feedback="counts")
    path,times=trajectory(dict(c,radius=m["chosen_radius"]))
    assert abs(path.duration-m["duration_s"])<1.e-5
    approach=valve_motion(c,times)
    key="apitch"
    axis=m["wrist_pwm"]["axes"][key]
    motor=m["wrist_audit"]["axes"][key]["applied"]["split"]
    d=diagnostics(r)
    clearance=np.linalg.norm(np.subtract(m["signed_mm"],baseline["signed_mm"]))
    motion,slip=compare(m,baseline)
    return dict(**d,lead_ms=c.get("valve_lead",0.)*1000,seed=r["seed"],source=old["id"],
                start_s=approach.t[2],ready_s=approach.t[3],rinse_s=times["rinse"],
                pitch_command=axis["peak_command"],pitch_time_s=axis["peak_s"],
                during_approach=approach.t[2]<=axis["peak_s"]<=approach.t[3],
                pitch_clip_ms=axis["clipped_ms"],pitch_A=axis["peak_A"],pitch_Nm=motor["peak_Nm"],
                pitch_speed_rad_s=motor["shaft_rad_s"],pitch_duty=motor["duty"],
                button_N=m["button_N"],valve_mm=m["peak_press_mm"],valve_loss_ms=m["valve_loss_ms"],
                grip_loss_ms=m["grip_loss_ms"],flow=m["flow"],brush_N=max(m["brush_peak_N"]),
                pressure=min(m["pressure_fraction"]),wash=min(m["wash"]),rinse=m["rinse"],
                ratio_p05=m["support"]["ratio_p05"],peak_pad_N=m["support"]["peak_pad_N"],
                returns=m["recontact"]["returns"],last_ms=m["recontact"]["clear_ms"],
                return_peak_N=m["recontact"]["maximum_N"],impact_mps=m["impact_mps"],
                retreat_mm=m["retreat_mm"],shift_from_source_mm=clearance,
                slip_change_mm=slip,effort_change_Nm=motion,
                brush_change_N=abs(max(m["brush_peak_N"])-max(baseline["brush_peak_N"])),
                pwm_change=d["pwm"]-max(x["peak_command"] for x in baseline["wrist_pwm"]["axes"].values()))


def results(g):
    selected=choose(g["valvelead"])
    assert [r["initial"] for r in g["drivesink"]]==starts()
    assert [r["initial"] for r in g["tapcheck"]]==repeats(selected)
    refs={r["initial"]["wrist_case"]:r for r in g["drivesink"]}
    same={r["initial"]["wrist_case"]:r for r in g["valvelead"] if r["initial"]["valve_lead"]==selected}
    rows=[]
    for name in INPUTS.split():
        for r in g[name]:
            key=r["initial"]["wrist_case"]
            src=(same if r["initial"]["dt"]==.000125 else refs)[key]
            rows.append(row(r,src))
    assert len(rows)==64
    return rows


def sets(g):
    rows=results(g)
    d=round(choose(g["valvelead"])*1000)
    return [(s,mode,us,[r for r in rows if r["mode"]==mode and
            r["lead_ms"]==s and r["dt_us"]==us]) for s,mode,us in
            [(0,m,250) for m in "MEA"]+[(100,"M",250),(250,"M",250),(d,"E",250),(d,"A",250),(d,"M",125)]]


def plot(g):
    z=sets(g)
    fig,axes=plt.subplots(2,2,figsize=(12.4,8.2))
    fig.subplots_adjust(left=.078,right=.968,bottom=.133,top=.825,wspace=.23,hspace=.5)
    fig.text(.027,.94,"Advancing the free arm leaves the dish clock intact",fontsize=18,weight="bold")
    fig.text(.027,.898,"Assisted sink   /   Motor estimates   /   Known state (M), execution (E), autonomy (A)   /   8 starts per column")
    for j,(key,label) in enumerate([("pwm","Highest request  ·  % of bus"),("pitch_speed_rad_s","A pitch shaft  ·  rad/s"),
                                    ("slip_mm","Disc drift  ·  mm"),("return_peak_N","Recontact on release  ·  N")]):
        a=axes.flat[j]
        a.set_title(label,loc="left",pad=10,fontsize=12)
        a.set_axisbelow(True)
        a.grid(axis="y",lw=.7,color="#dce4e6")
        for i,(lead,mode,us,rows) in enumerate(z):
            for q in rows:
                motor=int(q["motor"]=="M6")
                face=int(q["face"]=="Step")
                seed=int(q["seed"]==42001)
                a.scatter(i+(motor-.5)*.35+(face-.5)*.115+(seed-.5)*.055,q[key]*(100 if j==0 else 1),
                          marker="^" if face else "o",edgecolor=COLORS[motor],s=34,
                          facecolor=COLORS[motor] if seed else "white")
        a.set_xticks(range(len(z)),[f"{s}\n{mode}"+("*" if u==125 else "") for s,mode,u,_ in z])
        if j==0:
            a.axhline(79.,color="#9f3038",lw=1)
            a.axhline(75.,color="#455773",lw=.8,ls="--")
        if j>=2:
            a.set_xlabel("Departure advance  ·  ms")
        a.axvline(2.5,color="#9badb2",lw=.8)
    fig.text(.5,.042,"Teal M1   /   Orange M6   /   Circle full face   /   Triangle stepped   /   Solid seed 42001   /   Open 42000",
             ha="center",fontsize=9)
    fig.text(.5,.015,"Solid line 79% cap   /   Dashed 75% target   /   * 8 kHz instead of 4 kHz   /   All drive commands held for 5 ms",
             ha="center",fontsize=9)
    save(fig,"valve")


def report(g):
    z=sets(g)
    chosen=round(choose(g["valvelead"])*1000)
    rows=results(g)
    base=rows[:24]
    clipped=[a for a in base if a["voltage_clip_ms"]]
    assert len(clipped)==6 and {r["wrist_case"] for r in clipped}==set(range(156,168,2))
    def high(a,k):
        return max(r[k] for r in a)
    def low(a,k):
        return min(r[k] for r in a)
    def passed(a):
        return sum(r["passed"] for r in a)
    selected=[r for r in rows if r["lead_ms"]==chosen and r["dt_us"]==250]
    fine=z[-1][-1]
    assert len(selected)==24 and all(len(a)==8 for *_,a in z)
    assert all(a["period_ms"]==5. and a["feedback"]=="counts" for a in rows)
    assert len({r["wrist_case"] for r in selected})==24
    assert all(r["during_approach"] and r["voltage_axis"]=="apitch" for r in clipped)
    table=[]
    wet=[]
    for ms,mode,us,part in z:
        mark=f"{mode} · {ms} · {1000//us}"
        table.append(f"| {mark} | {passed(part)}/8 | {100*high(part,'pwm'):.1f} | "
                     f"{high(part,'pitch_clip_ms'):.2f} | {high(part,'pitch_speed_rad_s'):.3f} | "
                     f"{high(part,'pitch_Nm'):.3f} | {high(part,'pitch_A'):.3f} | "
                     f"{high(part,'rms_A'):.3f} | {low(part,'torque_reserve_Nm'):.3f} |")
        wet.append(f"| {mark} | {high(part,'slip_mm'):.3f} | {low(part,'ratio_p05'):.3f} | "
                   f"{high(part,'button_N'):.2f} | {high(part,'brush_N'):.3f} | {100*low(part,'wash'):.2f} | "
                   f"{100*low(part,'rinse'):.2f} | {high(part,'return_peak_N'):.3f} | {high(part,'last_ms'):.3f} |")
    script="""python -m scripts.valve_timing
python -m scripts.valve_timing select
python -m scripts.valve_report"""
    a=next(r for r in base if r["wrist_case"]==158)
    b=next(r for r in selected if r["wrist_case"]==158)
    text=f"""# Rotation before the rinse

![Valve lead comparison](figures/valve.svg)

On the assisted wash, changing the free arm's departure by
**{chosen} ms** moved the full result from {passed(base)}/24 to
{passed(selected)}/24. The valve press and loaded arm timeline
are unchanged. The 8 kHz mechanical checks passed {passed(fine)}/8.

## F38f · the limiting movement

Six failures used M1, the first 220 mm disc and both faces.
They include two each in M, E and A. All retained the original
motion criteria. A pitch requested as much as {100*high(base,"pwm"):.1f}%
of the bus during approach against a 79% cap. Total time at
excess request reached {high(base,"pitch_clip_ms"):.1f} ms. The
torque and voltage constraints are separate. The control
applied only the capped voltage.

On known-state case 158 the free wrist turns from 1.36 rad
to horizontal. Originally this took {a["ready_s"]-a["start_s"]:.2f} s.
Now the robot starts moving the free arm earlier, extending
the turn to {b["ready_s"]-b["start_s"]:.2f} s. The peak command
fell from {100*a["pwm"]:.1f}% at {a["voltage_s"]:.3f} s to
{100*b["pwm"]:.1f}% at {b["voltage_s"]:.3f} s. The other
hand carried the disc continuously. The rinse is scheduled
at {b["rinse_s"]:.2f} s in both cases.

The two earlier departures both passed their eight known-state
tests at 4 kHz. The 100 ms version peaked at {100*high(z[3][-1],"pwm"):.1f}%,
above the 75% design target. The 250 ms option reached
{100*high(z[4][-1],"pwm"):.1f}%. The chosen schedule passed its
eight control and eight autonomy repeats at 4 kHz. The
declared 5 ms command hold remains unchanged. The bus wire
time needs an independent check.

| Mode · advance ms · kHz | Pass | PWM % | Clip ms | Speed rad/s | Shaft N m | Peak A | RMS A | Reserve N m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(table)}

Speed, shaft effort, peak current and clip duration refer to
the higher-load motor estimate or pair voltage on A pitch.
PWM, greatest RMS and least joint reserve include both arms.
The speed limit reflects back EMF. Current is a torque proxy.
The clocks do not include packet timing. M uses privileged
reference commands. E adds execution disturbances and A
estimates the disc before the motion. The same two seeds,
motors and faces are reused throughout.

## Contact and placement

| Mode · advance ms · kHz | Slip mm | Support | Button N | Rail N | Wash % | Rinse % | Return N | Clear ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(wet)}

Each column reports its own worst case. Support is the lowest run's
fifth percentile during carry. Wash is the lesser of the
two area proxies. Rinse also measures geometric exposure.
Peak return force and time clear concern contact after
opening at the drain tray. Maximal change in grip drift
on the 24 pairs was {high(selected,"slip_change_mm"):.6f} mm, in
final center {high(selected,"shift_from_source_mm"):.6f} mm. The
new schedule retained flow during at least
{100*low(selected,"flow"):.2f}% of rinse samples. No change in
the duration of any complete pair.

Halving the integration step on the eight selected M starts
changed peak joint efforts by up to {high(fine,"effort_change_Nm"):.4f} N m,
slip by {high(fine,"slip_change_mm"):.4f} mm, peak rail force by
{high(fine,"brush_change_N"):.4f} N and signed placement by
{high(fine,"shift_from_source_mm"):.4f} mm in Euclidean distance.
A passing grip alone cannot establish converged wet contact.
Keep the [release study](withdraw.md) beside these values.

The same spring rails, guided trays, unbreakable disc model
and valve button are present throughout. Handheld sponges,
real water, cleaning effectiveness and arbitrary sinks are
outside this study. Both versions use the isolated native
CPU MuJoCo 4.1.0 runtime. [All 64 starts](valve.csv) include
matched source IDs. Each finer start uses the selected 4 kHz
M result as its source. Other new starts use drivesink.

```sh
{script}
```
"""
    return "\n".join([text,*sources(g),""])


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        style()
        write_table(E/"valve.csv",results(g))
        plot(g)
        (E/"valve.md").write_text(report(g))
