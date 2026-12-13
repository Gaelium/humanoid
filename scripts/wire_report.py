"""F38g. Individual read and grouped duty timing at two wrist and one or two jaw buses."""
import numpy as np

from robot.bus_time import SCHEDULES,wire_time
from robot.storage import Budget
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources
from scripts.drive_sample import pair,traffic,high,low,change,count
from scripts.wire_trials import controls,select

INPUTS="wiretime wristpwm drivetools"
LABELS=("Zero","Wrist","Jaw","Four","Three","Yaw last","Stress")


def results(g):
    refs=controls(g)
    rows=[]
    for r in g["wiretime"]:
        c=r["initial"]
        base=refs[c["wrist_case"]]
        assert r["assets_sha256"]==base["assets_sha256"]
        assert {**c,"wrist_clock":base["initial"]["wrist_clock"]}==base["initial"]
        rows.append(dict(**pair(r,base),**traffic(r)))
    assert len(rows)==88
    return rows


def slices(rows):
    return [[r for r in rows if r["schedule"]==tag] for tag in SCHEDULES]


def plot(g):
    data=slices(results(g))
    fig,axes=plt.subplots(2,3,figsize=(14.,7.4))
    fig.subplots_adjust(left=.064,right=.98,bottom=.115,top=.815,hspace=.49,wspace=.245)
    fig.suptitle("One extra bus for both hands",x=.023,y=.975,ha="left",weight="bold",size=18)
    fig.text(.025,.89,"Two wrist buses    /    5 ms position target    /    1 ms jaw command    /    Assisted tasks at 4 kHz    /    Known state")
    titles=["Passes including all drive limits","Wrist effort reserve   ·   N m",
            "Jaw shaft and slide   ·   mm/s","Wrist request and jaw duty   ·   %",
            "Highest coupling load   ·   N per side","Change in grip drift   ·   mm"]
    for j,a in enumerate(axes.flat):
        a.set_title(titles[j],loc="left",pad=10)
        a.set_xticks(range(7),LABELS,rotation=22)
        a.set_xlim(-.48,6.48)
        a.axvspan(3.56,4.44,color="#deefe9",zorder=-2)
        for i,s in enumerate(data):
            if not j:
                n=count(s)
                a.bar(i,n,color=COLORS[0],width=.5)
                a.text(i,n+.6,f"{n}/{len(s)}",ha="center",fontsize=9)
                a.set_ylim(0,17)
                continue
            if j==1:
                a.scatter(i,low(s,"torque_reserve_Nm"),color=COLORS[0],s=30)
                a.set_ylim(0.,.08)
            elif j==2:
                for k,key in enumerate(("shaft_mm_s","slider_mm_s")):
                    a.scatter(i,high(s,key),marker="o^"[k],color=COLORS[k],s=32)
            elif j==3:
                a.scatter(i,100*high(s,"pwm"),color=COLORS[0])
                a.scatter(i,100*max(high(s,"a_peak_norm"),high(s,"b_peak_norm")),
                          color=COLORS[1],marker="^")
            elif j==4:
                a.scatter(i,high(s,"spring_N"),color=COLORS[0])
            else:
                x=i+np.linspace(-.23,.23,len(s))
                a.scatter(x,[r["delta_slip_mm"] for r in s],color=COLORS[0],s=13)
        if j in (2,3,4):
            a.axhline({2:40.,3:79.,4:36.}[j],lw=1,ls="--",color="#9f3038")
        if j==5:
            a.axhline(0,lw=.8,color="#8291a1")
    fig.text(.50,.02,"Shading indicates the selected schedule   /   Circles for wrist voltage and jaw shaft speed   /   Triangles for jaw duty and slide speed",
             ha="center",size=9)
    save(fig,"wire")


def report(g):
    tag=select(g)
    rows=results(g)
    a=slices(rows)
    selected=[r for r in rows if r["schedule"]==tag]
    assert tag=="three" and count(rows)==88 and len(selected)==14
    critical=min(selected,key=lambda r:r["torque_reserve_Nm"])
    stress=a[-1]
    table=[]
    motion=[]
    for label,s in zip(LABELS,a):
        r=s[0]
        table.append(f"| {label} | {r['wrist_us']} | {r['a_apply_us']-r['a_read_us']} | "
                     f"{r['b_apply_us']-r['b_read_us']} | {count(s)}/{len(s)} | "
                     f"{100*high(s,'pwm'):.1f} | {low(s,'torque_reserve_Nm'):.4f} | {high(s,'peak_sum_A'):.3f} | "
                     f"{high(s,'skew_counts')} |")
        motion.append(f"| {label} | {high(s,'shaft_mm_s'):.2f} | {high(s,'slider_mm_s'):.2f} | "
                      f"{high(s,'spring_N'):.3f} | {high(s,'slip_mm'):.3f} | "
                      f"{change(s,'slip_mm'):.4f} | {change(s,'shaft_mm_s'):.3f} | "
                      f"{change(s,'slider_mm_s'):.3f} |")
    packets=[]
    for name,n,fb in (("One wrist",6,4),("Both wrists",12,4),("One jaw",1,2),("Both jaws",2,2)):
        read=wire_time(n,fb)
        packets.append(f"| {name} | {n} | {fb} | {read['read_us']} | {read['write_us']} | "
                       f"{read['total_us']} | {wire_time(n,fb,True)['total_us']} |")
    return f"""# Contact under a delayed drive command

![Clock comparison](figures/wire.svg)

**{count(rows)}/88** assisted development simulations passed.
Each delayed schedule used the full and stepped
pads on the three floor motions and the stepped face on the
counter. The four zero-delay controls reproduced every original
metric, flag and asset hash after removing only the bus fields.
Among the complete schedules, use **{tag} buses** in the transfer
study. Keep two wrist buses independent. The two jaws can
share their own third bus under these assumptions.

## F38g · measured in simulation

| Schedule | Wrist delay µs | A jaw age µs | B jaw age µs | Pass | Wrist % | Reserve N m | Sum A | Skew |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(table)}

The wrist delay starts at the common 200 Hz target. Read two
shafts per axis in six successive slots. Use the average of
quantized readings with their own timestamps. Apply all duties
together. For yaw last swap the outer two axis slots. Skew is
the largest difference in paired position counts due to timing.
The pair still shares one simulated joint. Sum is the peak sum
of absolute wrist armature currents. The closest selected
approach to an effort limit is {critical["id"]}, {critical["least_reserve_axis"]}
at {critical["least_reserve_s"]:.4f} s in {critical["phase"]}, with
{critical["torque_reserve_Nm"]:.4f} N m estimated reserve. The
wrist peak stayed below the 79% voltage cap. The jaw regulator
reached its own software limit of
{100*high(selected,"a_peak_norm"):.1f}% on A and
{100*high(selected,"b_peak_norm"):.1f}% on B. This is saturated
operation. Inspect current, limits and heat on real hardware.

| Schedule | Shaft mm/s | Slide mm/s | Spring N | Slip mm | Δ slip | Δ shaft | Δ slide |
|---|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(motion)}

Maximum by column, shaft expressed at the rack. Deltas are
the largest absolute paired changes against each zero-delay
original in the same units. The stress schedule used 500 µs
read slots and slower dedicated jaw links. It changed maximum
drift by up to {change(stress,"slip_mm"):.4f} mm. Every
[measurement](wire.csv) includes original ID and observed
read and write counts. Verify these against the solve duration
including partial final frames. Stand, contact, pressure and
task flags are included in the decision. The floor tools use stands.
None of these motions exercises cloth handling.

## Transmission hypothesis

Assume 8N1 at 1 Mbit/s. A read request takes eight bytes,
a reply takes six plus feedback and a grouped duty write
uses eight plus three per unit. A possible synchronized
read request uses eight plus one per unit. These are raw
wire times in microseconds per frame, excluding turnaround,
firmware, sensor update delays and electrical retries.
[Protocol](https://docs.waveshare.com/Servo_Communication_Protocol)
and [register map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
Support for the optional read and actual update rate need
verification. The simulation uses separate read requests.

| Bus | Motors | Feedback bytes per unit | Reads | Write | Total | With sync read |
|---|---:|---:|---:|---:|---:|---:|
{chr(10).join(packets)}

With three buses the wrist read slots each have 70 µs beyond
the packet time. A final 500 µs interval includes a 260 µs
write. Jaw A reads at zero, B at 250 µs, followed by a shared
write in the next 250 µs interval ending at 750 µs. Each read
has 90 µs extra and the write has 110 µs. The simulation assumes
the clock at each read reflects a fresh sensor value. Measure
this, worst response time, dropouts, end-to-end age and current
under reversal before relying on the timing. Include local stop
handling, position scales, compute and telemetry in that test.
The schedule has no allowance for an unbounded retry.

Regenerate with `python -m scripts.wire_trials` and
`python -m scripts.wire_report`. Transfer to the
[revised wash](valve.md), dishwasher and other tools is
independent. The held duty and small skew here do not
qualify the proposed gear train or prove physical timing.

{chr(10).join(sources(g))}
"""


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        style()
        write_table(E/"wire.csv",results(g))
        plot(g)
        (E/"wire.md").write_text(report(g))
