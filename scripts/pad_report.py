"""F39i–j. The load cell, the gripped point and time to stop."""
import numpy as np

from robot import pad_bridge as bridge,load_stop
from robot.run import clean
from robot.storage import Budget
from scripts import pad_trials,cell_trials,hand_cost
from scripts.bom import D,read,usd,breakdown
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources

INPUTS="earlyfit cellscale padbridge loadstop"
LEVEL=("Bench","Moving","Warm","No tare")


def results(g):
    assert cell_trials.pick(g["cellscale"])["case"]==7
    old=g["earlyfit"][14]
    assert round(old["metrics"]["stop_N"],2)==bridge.STOP
    rows,stops=[],[]
    for name,gen,fn in (("padbridge",pad_trials.sensors,bridge.evaluate),("loadstop",pad_trials.stops,load_stop.evaluate)):
        for r,c in zip(g[name],gen(),strict=True):
            assert c==r["initial"]
            m,flags=fn(c)
            assert flags==r["events"] and clean(m)==r["metrics"]
            series=dict(id=r["id"],case=r["case"],passed=not flags,events=" ".join(flags),kg=c["kg"])
            m=r["metrics"]
            scalars={k:v for k,v in m.items() if not isinstance(v,(list,dict))}
            if name=="padbridge":
                item=dict(**series,step=c["step"],ratio=c["ratio"],cross=c["cross"],service=c["service"],
                          **scalars,**{"bias_"+k+"_N":v for k,v in m["components_N"].items()})
                for axis,i in enumerate("xyz"):
                    item["arm_"+i+"_mm"]=m["moment_per_N_mm"][axis]
                for field,d in (("vertex","vertex_mm"),("shear","tangent")):
                    item[field+"_x"],item[field+"_z"]=m[d]
                for k,(a,b) in zip(bridge.STOPS,m["stop_range_N"],strict=True):
                    item[f"min_{k}_N"]=a
                    item[f"max_{k}_N"]=b
                rows.append(item)
            else:
                assert all(c[k]==v for k,v in old["initial"].items() if k!="model")
                assert m["corners"]==128
                assert (m["bounded_peak_N"] is None)==("hard_contact" in r["events"])
                assert m["task_count"]>=m["force_count"]>=m["stop_count"]
                stops.append(dict(**series,reference=old["id"],speed=c["rate_mm_s"],
                     target_N=c["load_N"],delay=c["lag_ms"],**scalars,
                     variation=" ".join(str(int(x)) for x in m["variation"])))
    assert len(rows)==96 and len(stops)==120
    return rows,stops


def subset(rows,kg):
    return [r for r in rows if r["step"] and r["ratio"]==.78 and r["cross"]==.005 and r["kg"]==kg]


def limiting(stops,kg,level,speed):
    x=[r for r in stops if r["kg"]==kg and r["target_N"]==level and r["speed"]==speed]
    assert [r["delay"] for r in x]==list(load_stop.LAGS)
    assert len(set(r["latest_36_ms"] for r in x))==1
    return x


def plot(g):
    rows,stops=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.6,8.2))
    fig.subplots_adjust(left=.084,right=.977,top=.844,bottom=.105,wspace=.225,hspace=.54)
    fig.text(.036,.95,"Measuring directly still leaves a small grip margin",fontsize=17,weight="bold")
    fig.text(.036,.899,"Analytical bounds    /    stepped grip    /    shear ratio 0.78    /    0.5% assumed residual cross sensitivity",color="#4a6470")
    a,b,c,d=axes.flat
    cmd=bridge.REQUESTS
    x,y=bridge.tolerance(cmd)
    enc=np.array(g["cellscale"][7]["metrics"]["ramp"]["envelope_N"]).T
    line=lambda v,w:100.*np.maximum(1.-v/cmd,w/cmd-1.)
    a.fill_between(cmd,0.,line(x,y),color="#dde6ed",label="Allowed")
    a.plot(cmd,line(*enc),lw=1.85,c=COLORS[2],label="Shaft estimate")
    for kg,col in ((5,0),(10,1)):
        limits=bridge.interval(bridge.errors(kg,"warm",.005,True,.78),cmd)
        a.plot(cmd,line(*limits),c=COLORS[col],lw=1.8,label=f"{kg} kg bar")
    a.set(xlim=(1.,12.),ylim=(0,62),xlabel="Requested force (N)",ylabel="Worst error (%)")
    a.legend(fontsize=8.,frameon=False,ncol=2)
    a.set_title("A    Low end of the force ramp",loc="left",fontsize=11)
    new=subset(rows,10)
    base=np.zeros(4)
    for i,(label,fields) in enumerate((("Bridge",["bridge"]),("Readout",["adc","reference"]),
                 ("Creep and drift",["creep","temperature"]),("Motion",["gravity","acceleration"]))):
        more=np.array([sum(r["bias_"+k+"_N"] for k in fields) for r in new])
        b.bar(range(4),more,bottom=base,color=COLORS[i],width=.56,label=label)
        base+=more
    b.axhline(new[0]["max_bias_N"],lw=1.15,color="#394d57",ls="--")
    b.set(xticks=range(4),xticklabels=LEVEL,ylabel="Uncertainty allowance (N)",ylim=(0,1.19))
    b.legend(loc="upper left",frameon=False,fontsize=8.)
    b.set_title("B    10 kg bar and allowable bias",loc="left",fontsize=11)
    positions=np.arange(4)
    for j,kg in enumerate((5,10)):
        q=[r for r in rows if r["kg"]==kg and r["cross"]==.005 and r["service"]=="bench" and r["step"]]
        z=[v for k in ("capacity_ratio","stop_ratio") for v in [r[k] for r in q]]
        c.bar(positions+.32*(j-.5),z,width=.32,color=COLORS[j],label=f"{kg} kg bar")
    c.set(xticks=positions,xticklabels=["36 N\nno shear","36 N\nshear","56.92 N\nno shear","56.92 N\nshear"],
          ylabel="Rated force / equivalent force",ylim=(0.,2.35))
    c.axhline(1.,ls=":",c="#364756")
    c.axhline(2.,ls="--",c="#364756")
    c.legend(frameon=False,fontsize=8.,loc="upper right",ncol=2,bbox_to_anchor=(1.,.86))
    c.set_title("C    Reserve under primary bending",loc="left",fontsize=11)
    for j,speed in enumerate(load_stop.SPEEDS):
        z=limiting(stops,10,31.5,speed)
        end=z[0]["to_hard_stop_ms"]
        lag=np.array([r["delay"] for r in z])
        valid=lag<end
        f=np.array([r["elastic_plus_drag_N"] for r in z])
        d.plot(lag[valid],f[valid],"o-",c=COLORS[j],label=f"{speed:g} mm/s",lw=1.6,ms=4.)
        d.scatter(lag[~valid],np.full((~valid).sum(),45.)+.52*j,c=COLORS[j],marker="x",s=32)
    d.axhline(36.,color="#354959",ls="--")
    d.set(xlim=(-.1,28.2),ylim=(31.6,47.5),xlabel="Delay after force threshold (ms)",ylabel="Peak per jaw (N)")
    d.legend(fontsize=7.8,frameon=False,ncol=2,loc="upper left")
    d.set_title("D    Warm 10 kg sensor and 31.5 N request",loc="left",fontsize=11)
    fig.text(.055,.022,"Lines join tested points. Crosses indicate a rigid stop with unknown peak force. The dashed lines in B–D mark the bias budget, 2× reserve and 36 N guard.",fontsize=9.)
    save(fig,"padsense")


def price():
    items=read("pad_sense.csv")
    prior=hand_cost.totals()[1]["Economy"]["total"]
    lines=["## Incremental cost for both hands","",
           "US planning prices checked 2026-12-13 UTC. Keep existing axial",
           "cells, position sensors and contact strips. Choose one bar row.",
           "Give each bar a dedicated converter. A local switch at each palm",
           "addresses the duplicate I²C addresses. Link length, addressing",
           "of the two switches, polling time and bus integrity remain open.","",
           "| Item | Qty | Each | Basis | Availability |","|---|---:|---:|---|---|"]
    for r in items:
        lines.append(f'| [{r["component"]}]({r["source"]}) | {r["quantity"]} | {usd(D(r["unit_usd"]))} | '
                     f'{r["price_basis"]} | {r["availability"]} |')
    assert items[0]["unit_usd"]==items[1]["unit_usd"]
    delta=breakdown([r for r in items if r["group"]!="5kg"],shipping=D(0))
    lines+=["",f'This adds {usd(delta["subtotal"])} before tax and {usd(delta["total"])} at 8% tax,',
            "assuming consolidation with existing orders and zero extra freight.",
            f'The [pooled economy scenario](../hardware/hand-cost.md) rises from {usd(prior)}',
            f'to {usd(prior+delta["total"])}. The change includes {usd(delta["estimated_lines"])} of estimates',
            "before tax. Machining, addressing changes and sealing may cost more.",
            "Use the [item ledger](../hardware/pad_sense.csv) as a rejected",
            "option. Do not add these parts to the recommended machine.",""]
    return lines


def report(g):
    rows,stops=results(g)
    assert not any(r["passed"] for r in rows)
    assert sum(r["misses"]==0 for r in rows)==26
    assert sum(r["passed"] for r in stops)==38
    q=subset(rows,10)[2]
    z=subset(rows,5)[2]
    lines=["# F39i–j · direct pressure sensing and delay at a blocked grip","",
        "![Sensing and stop sensitivity](figures/padsense.svg)","",
        "Reject this bar inside the current pad. The proposed assembly is",
        f'{q["assembly_mm"]:.1f} mm thick and exceeds the available thickness by {q["excess_mm"]:.1f} mm.',
        "The 10 kg version falls short of the proposed twofold rating",
        "reserve under eccentric load. The 5 kg version can exceed its",
        "nominal single-axis rating. All 96 configurations retain the",
        "missing multiaxis and wet-service qualifications.","",
        "## F39i · separate error from load rating","",
        "Use the [supplier drawing](https://cdn-shop.adafruit.com/product-files/4542/C14641+C14642+C14643+datasheet.png)",
        "as a planning hypothesis for both bars. Its local SHA-256 is",
        "`"+bridge.DRAWING+"`.",
        "The [20 kg listing](https://www.adafruit.com/product/4543) links to a",
        "[drawing for 1–10 kg](https://cdn-shop.adafruit.com/product-files/4543/4543_diagram.jpg).",
        "Exclude that higher range pending confirmation. Use the",
        "[supplier sizing suggestion](https://www.adafruit.com/product/4542)",
        "as a screening factor only. It cannot rate a load at an arbitrary angle.","",
        "The 75 × 12.7 × 12.7 mm bar has pairs of holes 10 mm apart,",
        "44 mm between the inner pair. The mean attachment at each end",
        "is 27 mm from the center. With a 2 mm contact layer and two",
        "3 mm plates separated from the bar by 0.5 mm stand-offs, a normal",
        "contact at the edge of the 104 mm pad has a 52 mm lever.",
        "Tangential force on the 11.85 mm offset adds another 9.243 mm at",
        "a shear ratio of 0.78. For each N of grip at a projected corner",
        "take the cross product of (X − 151, −11.85, Z) mm with the force",
        "(tₓ, 1, t_z). For independent signs on shear and the three moment",
        "errors maximize the signed sum over the whole tangential disk.",
        "This is exact for the rectangular supports and the stated linear",
        "error model. The pad uses the [F39c](gear.md) projected corners,",
        "excluding round-nose contact beyond X = 176 and flex of the backing.","",
        f'Primary bending at 36 N corresponds to {q["max_at_gate_N"]:.2f} N on the nominal lever.',
        f'The rated-to-equivalent ratios are {z["capacity_ratio"]:.3f} and {q["capacity_ratio"]:.3f}.',
        f'At the [56.92 N spring extreme](cell.md) the equivalent reaches {q["max_at_stop_N"]:.2f} N.',
        f'The torsional and transverse bending lever bounds are {q["arm_z_mm"]:.2f} and {q["arm_y_mm"]:.2f} mm.',
        "The component maxima need not occur together. Even a larger rated",
        "capacity would not resolve unsupported torsion, reverse bending,",
        "jacket clearance or bending stress at the fasteners.","",
        f'A rectangular aluminum envelope at an assumed 2.70 g/cm³ gives {q["gross_bar_g"]:.2f} g',
        "per bar before holes, gauges and wiring. Four envelopes total",
        f'{4*q["gross_bar_g"]:.1f} g before replacing any core material or mounting plates.',
        "The 65 g compensated face mass is an assumption. Retest mass and",
        "all wrist limits if a sensor is integrated.","",
        "## Error over 610 commands","",
        "For each design let B bound additive force error and a the",
        "fractional error from shear and moment sensitivity. Even with",
        "exact regulation of the reading to R, possible true load extends",
        "from max(0, (R − B) / (1 + a)) through (R + B) / (1 − a).",
        "The largest admissible B is the minimum over all requests and",
        "both sides of the [previous tolerance band](cell.md). Here a",
        f'0.5% assumed residual coefficient gives a = {q["coupling"]:.5f}.',
        "Use the sum of both absolute shear components and the three",
        "absolute moment errors divided by 27 mm, after subtracting",
        "the calibration moment. The residual coefficient is unmeasured.","",
        "| kg | Condition | B (N) | B allowed (N) | 1.07 N range | 2.30 N range | 31.5 N range | Misses /610 | Misses /4 |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---:|"]
    for kg in (5,10):
        for r,label in zip(subset(rows,kg),LEVEL,strict=True):
            def band(f):
                return f'{r[f"min_{f}_N"]:.3f}–{r[f"max_{f}_N"]:.3f}'
            lines.append(f'| {kg} | {label} | {r["bias_N"]:.4f} | {r["max_bias_N"]:.4f} | {band(1.07)} | '
                         f'{band(2.3)} | {band(31.5)} | {r["misses"]} | {r["stop_misses"]} |')
    lines+=["","The table uses the stepped pad, 0.78 shear ratio and 0.5% residual.",
        "The encoder case has 172 ramp misses but clears all four nominal",
        "loads. Direct sensing can move the failure to the lightest targets.",
        "Across the [whole screen](padsense.csv), 26 envelopes pass the",
        "measurement calculation alone. Worst-case summation assumes",
        "errors can align. It gives no statistical yield. B includes 0.14%",
        "of full scale for bridge and corner effects, 0.02 N reference and",
        "0.01 N electronics targets. Moving adds gravity compensation and",
        "acceleration uncertainty. Warm adds three minutes of creep and",
        "5 °C drift. No tare loses the gravity compensation. Keep the",
        "unverified terms in the [protocol](../paper/experiments.md).","",
        "## F39j · when do the loads become unacceptable?","",
        "Test all 128 Early variants. A shaft advancing against an already",
        "blocked rack loads the coupling. Add 18 N s/m times speed to its",
        "spring reaction. Solve for the deflection when the sensor can last",
        "reach the threshold, then add speed times assumed stopping delay.",
        "Check the first possible 2.65 mm hard stop. End the elastic model",
        "there. A rigid path can transmit much more load. This optimistic",
        "screen assumes instant arrest after the delay. It excludes impact,",
        "inertia and subsequent controller action. Only 38/120 combinations",
        "remain within both upper bounds at every corner. The pressure test",
        "checks excess force only. No positive grip or power-loss hold follows.","",
        "| Reading | N | mm/s | Time to task limit (ms) | Time to 36 N (ms) | 1 ms | 3.125 ms | 5.125 ms | 14.5 ms | 27 ms |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for kg in (0,5,10):
        for load in load_stop.LEVELS:
            for speed in load_stop.SPEEDS:
                y=limiting(stops,kg,load,speed)
                v=y[0]
                peak=["Hard" if r["bounded_peak_N"] is None else f'{r["bounded_peak_N"]:.2f}' for r in y]
                lines.append(f'| {str(kg)+" kg" if kg else "Exact"} | {load} | {speed:g} | '
                             f'{v["latest_task_ms"]:.3f} | {v["latest_36_ms"]:.3f} | '+" | ".join(peak)+" |")
    lines+=["","Peak forces are in N. Hard means at least one physical corner",
        "reaches the rigid stop. Negative time means the upper task bound",
        "could already be exceeded at first detection. The two modeled bars",
        "use warm service. The 10 kg case can first read 2.30 N at 2.82 N",
        "true load, above the allowed 2.76 N. At 31.5 N and 15 mm/s, only",
        "3.158 ms remain to the task limit, 5.805 ms to 36 N. With perfect",
        "measurement the same deadlines increase to 6.154 and 8.800 ms.","",
        "The [NAU7802 rate register](https://www.nuvoton.com/export/resource-files/en-us--DS_NAU7802_DataSheet_EN_Rev2.7.pdf#page=28)",
        "offers up to 320 samples/s. The [cycle-start description](https://www.nuvoton.com/export/resource-files/en-us--DS_NAU7802_DataSheet_EN_Rev2.7.pdf#page=26)",
        "gives four sample periods for a fresh conversion. The 3.125 ms",
        "sample period and 12.5 ms fresh conversion time do not measure",
        "continuous filter latency. Measure the full signal path including",
        "mux polling, processor and motor. Retain a physical force limit.",
        "Without monitoring, the static spring reaction could already reach",
        f'{stops[0]["retained_limit_N"]:.2f} N at the earliest hard limit or 56.92 N at the latest.',
        "Removing power does not prove relaxation or continued retention.",
        "This model establishes neither overload protection nor a safety rating.","",
        *price(),
        "## Minimum next check","",
        "Use one spare 10 kg beam on the bench with a light coupon and a",
        "known weight. Compare center and both ends, then vary direction",
        "and add a lateral load. Reverse each load in the dry fixture.",
        "Measure return to zero after 3 minutes and after a temperature",
        "change. For a 1.07 N reading, error over 0.214 N in any condition",
        "already contradicts the light test. Record any load bypass and",
        "stop on binding or damage. Do not power a grip from these bounds.",
        "Compare a thinner force path and a mechanical overload release.","",
        "Regenerate with `python -m scripts.pad_report`. [Blocked approaches](loadstop.csv)",
        "include corner counts, worst tolerances, travel to the hard stop and",
        "unbounded force flags. The model is static with a prescribed delay.","",
        *sources({k:g[k] for k in ("padbridge","loadstop")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        g=groups(INPUTS)
        a,b=results(g)
        write_table(E/"padsense.csv",a)
        write_table(E/"loadstop.csv",b)
        style()
        plot(g)
        (E/"padsense.md").write_text(report(g))
