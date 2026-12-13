"""F38e. All seven assisted development tasks on the common sampled drive."""
from collections import Counter
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources
from scripts.drive_sample import pair,high,low,change,count
from scripts.drive_transfer import bases,command,check_reuse,BATCHES,trials
from scripts.loaded_report import TASKS,MODES,FACES

ORIGINAL="reachtools reachsink rimcheck rimtarget"
DRIVEN="wristpwm wristtime pwmsense "+" ".join(BATCHES)
INPUTS=ORIGINAL+" "+DRIVEN


def driven(g):
    records=check_reuse(g)
    for name,cases in zip(BATCHES,trials(),strict=True):
        assert [r["initial"] for r in g[name]]==cases
        records+=g[name]
    rows=sorted(records,key=lambda r:r["initial"]["wrist_case"])
    assert [r["initial"]["wrist_case"] for r in rows]==list(range(240))
    return rows


def results(g):
    d=bases()
    previous={}
    for name in ORIGINAL.split():
        for r in g[name]:
            k=r["initial"]["matched_case"]
            if d[k]==r["initial"]:
                assert k not in previous
                previous[k]=r
    assert len(previous)==240 and all(r["outcome"]=="pass" for r in previous.values())
    rows=[]
    for i,r in enumerate(driven(g)):
        src=previous[i]
        assert r["initial"]==command(src["initial"])
        row=pair(r,src)
        assert row["dt_us"]==250 and row["period_ms"]==5 and row["feedback"]=="counts"
        assert row["face"]==FACES[(i%4)//2] and row["mode"]==MODES[(i%12)//4]
        m=r["metrics"]
        row.update(trigger_s=r.get("event_s",{}).get("slip"),
                   vertical_mm=m.get("rim",{}).get("displacement_mm",[None]*3)[2],
                   slip_s=m.get("rim",{}).get("peak_at_s"),
                   estimated_radius=m.get("reference_radius"),pickup_error_mm=m.get("center_error_mm"),
                   return_floor_mm=m.get("park_mm") if r["initial"]["task"]=="floor" else None)
        rows.append(row)
    return rows


def slices(rows):
    return [[r for r in rows if r["task"]==task] for task in TASKS]


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,3,figsize=(14,7.6))
    fig.subplots_adjust(left=.067,right=.979,bottom=.12,top=.81,wspace=.245,hspace=.55)
    fig.suptitle("Seven tasks with the same sampled wrist",x=.026,y=.97,ha="left",size=18,weight="bold")
    fig.text(.026,.887,"20 development starts   /   Two jaw faces   /   Two fitted drive models   /   Known state, execution and depth   /   4 kHz integration")
    labels=["Stick","Level","Bevel","Counter","Load","Unload","Sink"]
    for j,(key,factor,bound,title) in enumerate([
        ("torque_reserve_Nm",1.,0.,"Least wrist reserve   ·   N m"),
        ("pwm",100.,79.,"Highest voltage request   ·   %"),
        ("rms_A",1.,.9,"Greatest RMS estimate   ·   A"),
        ("duty_ratio",100.,100.,"Sustained duty   ·   %"),
        ("delta_slip_mm",1.,0.,"Change in grip drift   ·   mm"),
        ("slip_mm",1.,None,"Peak drift   ·   mm")]):
        a=axes.flat[j]
        a.set_title(title,loc="left",pad=9)
        if bound is not None:
            a.axhline(bound,color="#9e3534" if bound else "#627883",lw=.9,ls="--")
        for i,s in enumerate(slices(rows)):
            for r in s:
                color=COLORS[FACES.index(r["face"])]
                x=i+(MODES.index(r["mode"])-1)*.23+(.05 if r["face"]=="Step" else -.05)
                a.scatter(x,r[key]*factor,s=22,edgecolor=color,lw=.8,
                          facecolor=color if r["motor"]=="M6" else "white")
                if not r["passed"]:
                    a.scatter(x,r[key]*factor,s=65,marker="x",color="#842338",zorder=4)
        a.set_xticks(range(7),labels,rotation=26)
        a.set_xlim(-.5,6.5)
    fig.text(.5,.026,"Teal full face    /    Orange stepped    /    Open M1    /    Solid M6    /    Within each task left to right M, E, A    /    Cross for any failure",
             ha="center",size=9)
    save(fig,"transfer")


def tables(rows):
    by_task=[]
    by_motor=[]
    for task,s in zip(TASKS,slices(rows)):
        by_task.append(f"| {task} | {len(s)} | {count(s,'motion')} | {count(s,'drive')} | "
                       f"{count(s)} | {low(s,'torque_reserve_Nm'):.4f} | {100*high(s,'pwm'):.1f} | "
                       f"{high(s,'rms_A'):.3f} | {high(s,'duty_ratio'):.3f} | {high(s,'slip_mm'):.3f} | "
                       f"{change(s,'slip_mm'):.3f} |")
    for face in FACES:
        for motor in ("M1","M6"):
            part=[r for r in rows if r["face"]==face and r["motor"]==motor]
            for mode in MODES:
                s=[r for r in part if r["mode"]==mode]
                assert len(s)==20
                by_motor.append(f"| {face} | {motor} | {mode} | {count(s,'motion')} | "
                                f"{count(s,'drive')} | {count(s)} | {high(s,'peak_shaft_Nm'):.3f} | "
                                f"{high(s,'shaft_mm_s'):.2f} | {high(s,'slider_mm_s'):.2f} | "
                                f"{high(s,'spring_N'):.2f} | {high(s,'slip_mm'):.3f} |")
    return by_task,by_motor


def report(g):
    rows=results(g)
    task,faces=tables(rows)
    rack=[r for r in rows if r["task"] in ("Load","Unload")]
    scrub=[r for r in rows if r["task"]=="Counter"]
    floor=[r for r in rows if r["task"] in TASKS[:3]]
    failures=[r for r in rows if not r["passed"]]
    flags=Counter(r["events"] for r in failures)
    assert flags=={"wrist_voltage":6,"slip":1}
    assert rows[143]["events"]=="slip"
    a,b,c=[rows[i] for i in (135,139,143)]
    least=min(rows,key=lambda r:r["torque_reserve_Nm"])
    closest=min(rack,key=lambda r:r["lower_mm"])
    assert all(r["delta_duration_s"]>0 for r in floor)
    return f"""# Transfer of the wrist and jaw drive

![Assisted transfer across tasks](figures/transfer.svg)

**{count(rows)}/240** complete assisted simulations versus
{count(rows,"previous")}/240 with the previous wrist model
and reference speeds. Six new voltage flags during a valve
approach and one unload drift flag. Keep the [revised valve
results](valve.md) separate from this comparison.

## F38e · all registered starts

| Task | Starts | Task pass | Wrist pass | Both | Reserve N m | Request % | RMS A | Duty | Slip mm | Max Δ mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(task)}

Each column reports its own worst case. Task pass includes
the earlier jaw, stability and contact criteria. Wrist pass
covers the new force, travel, command and current checks.
Max Δ is the greatest absolute paired change in grip drift.
Duty is the original sustained joint demand ratio. RMS current
is per wrist motor and ignores losses outside the model.
The limiting wrist is {least['least_reserve_axis']} in
{least["id"]} at {least["least_reserve_s"]:.4f} s during
{least["phase"]}. The lowest estimated joint reserve was
{least["torque_reserve_Nm"]:.4f} N m. Across all 240 runs,
absolute wrist currents sum to as much as {high(rows,"peak_sum_A"):.3f} A
simultaneously and reach {high(rows,"maximum_A"):.3f} A on one motor.
Neither is a battery current estimate.

| Face | Motor | Mode | Task | Wrist | Both / 20 | Shaft N m | Rack mm/s | Slide mm/s | Spring N | Slip mm |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(faces)}

Shaft is the larger estimated torque of a wrist pair. Rack
speed uses the jaw shaft times pinion radius. Spring load is
per side. M knows the starting state, E adds real-time control
disturbances and A uses estimates. Each row uses the same
20 starts. The two drive models and finger alternatives are
matched. No confidence bound for unseen homes follows.

## Failures and transfer

Case 143 ({c['id']}, A, stepped M6, 220 mm) crosses
10 mm drift at {c['trigger_s']:.3f} s. At {c['slip_s']:.3f} s
the maximum is {c['slip_mm']:.6f} mm including a vertical
component of {c['vertical_mm']:.6f} mm in plate coordinates.
It previously reached {c['prior_slip_mm']:.3f} mm. This
run still reached the V tray. Its new M and E counterparts
{a['id']} and {b['id']} reach {a['slip_mm']:.3f} and
{b['slip_mm']:.3f} mm. E uses a known center and A has
{c['pickup_error_mm']:.3f} mm center error. These are
different pickup histories. Separate plate contact motion,
orientation and numerical creep before attributing this
difference to perception. Minimum guide clearance over all
48 complete cycles is {closest['lower_mm']:.3f} mm in
{closest['id']}. Lowest fifth-percentile grip support is
{low(rack,'p05'):.3f} times static weight. The dishwasher
still needs an upright disc, sleeve, saddle and prescribed
geometry.

The assisted sink has 24 task passes. The six 79% voltage
cap failures involve M1 on one disc during an unloaded wrist
turn. The counter trials reach at least
{100*low(scrub,"coverage"):.2f}% geometric coverage with
peak force {high(scrub,"scrub_peak_N"):.2f} N. The 144 floor
trials retain the prepared stand and 1.40 active stroke
duration multiplier. They reach at most {high(floor,"wheel_slip_mm"):.3f} mm
wheel slip, at least {low(floor,"tip_mm"):.3f} mm support margin
and at least {100*low(floor,"floor_fraction"):.2f}% head contact.
Both timing and wrist model differ from the earlier floor
benchmark. Repeat with measured handles, suction and surfaces
before making compatibility or cleaning claims.

## Reproduction

[240 joins by original ordinal](transfer.csv). Use 36 exact
4 kHz results from [F38d](pwm.md), plus 132 new tool motions,
48 rack cycles and 24 washes. Keep 3.3.7 for floor, scrub and
rack, and 4.1.0 for the isolated wash. Retain predecessor
configurations including rim change for the second unload.
The sources table shows full batches. Totals in this report
use only matching original cases. Interruptions remain in the
ledger. Rebuild with `python -m scripts.drive_transfer`
and `python -m scripts.transfer_report`.

{chr(10).join(sources(g))}
"""


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        g=groups(INPUTS)
        style()
        write_table(E/"transfer.csv",results(g))
        plot(g)
        (E/"transfer.md").write_text(report(g))
