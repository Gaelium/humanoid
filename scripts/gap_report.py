"""F39x. Compare matched pin geometry with and without shoulder selection."""
import numpy as np
from functools import lru_cache
from robot.storage import Budget
from robot.pin_law import configuration
from scripts import pin_report,pin_gap as trial,match_report
from scripts.cloth_report import E,groups,sources,write_table,style,plt,save,COLORS
from scripts.drive_sample import high,low,count

INPUTS="pingap pinguide pininside"
NAMES=("Free","Fitted")


@lru_cache(maxsize=1024)
def estimated(key,t):
    return trial.prediction(key,t)


def measure(r,c):
    assert r["initial"]==match_report.initial(c)
    a=pin_report.observe(r)
    key=a["fit"]
    assert a["inverse"]=="Early" and a["slide_um"]==100
    gaps,rates,mu,radii,touch=configuration(key)
    t=a["N"]
    v=estimated(key,t)
    stop=t*a["limit_pct"]*.01
    codes=r["metrics"]["count_trace"]
    assert len(codes["codes"])==40 and codes["um"]==100
    assert set(map(str,codes["codes"]))==set(a["codes_100um"].split())
    item={k:a[k] for k in ("id","case","fit","N","motor","slot","khz","shift_um","seat_N","seat_sd_N","peak_N",
          "peak_spring_N","travel_mm","first_ms","last_ms","target_room_N","pct","limit_pct","passed",
          "events","changes_100um","codes_100um","passive_error_nN")}
    return dict(**item,rule=key[0],rates_1=rates[0],rates_2=rates[1],radius_1_mm=radii[0]*1000.,
                radius_2_mm=radii[1]*1000.,touch_1_um=round(touch[0]*1.e6,3),touch_2_um=round(touch[1]*1.e6,3),
                gap_1_um=gaps[0],gap_2_um=gaps[1],estimate_N=v,static_room_N=stop-abs(v-t),
                static_pass=abs(v-t)<=stop,change_N=a["seat_N"]-v,balanced=trial.balanced(key))


def pair(a,b):
    assert a["rule"]=="t" and b["rule"]=="u" and a["fit"][2:]==b["fit"][2:]
    assert all(a[k]==b[k] for k in ("motor","slot","khz","shift_um","N"))
    for x,y in ((a,b),(b,a)):
        x.update(mate=y["id"],fitted_minus_free_N=b["seat_N"]-a["seat_N"],
                 changed_gate=a["passed"]!=b["passed"])


def clocks(z):
    n=len(z)//3
    assert n*3==len(z)
    for i in range(n):
        group=z[i::n]
        assert tuple((x["khz"],x["slot"]) for x in group)==trial.pin_match.PHASES
        assert len({(x["shift_um"],x["motor"],x["N"],x["fit"]) for x in group})==1
        a,b,c=group
        for r in group:
            r.update(a8=a["id"],a48=b["id"],b48=c["id"],clock_N=b["seat_N"]-a["seat_N"],
                     slot_N=c["seat_N"]-b["seat_N"],clock_flip=a["passed"]!=b["passed"],
                     slot_flip=b["passed"]!=c["passed"])


def results(g):
    z=[]
    for tag,rule in zip(INPUTS.split(),trial.RULES):
        edges={(k,t):d for _,t,d,k,x in trial.bounds(rule)}
        selected={(k,t):set() for k,t in edges}
        for name,t,d,k,x in trial.bounds(rule):
            selected[k,t].add(name)
        items=[]
        for r,c in zip(g[tag],trial.cases(rule),strict=True):
            a=measure(r,c)
            key=(a["fit"],a["N"])
            a.update(selection=edges[key],opposed_extreme="opposed" in selected[key],
                     balanced_extreme="balanced" in selected[key])
            items.append(a)
        assert len(items)==756 and count(items,"opposed_extreme")==count(items,"balanced_extreme")==432
        assert count(items,"balanced")==432
        clocks(items)
        z.append(items)
    for a,b in zip(*z,strict=True):
        pair(a,b)
    new=[measure(r,c) for r,c in zip(g["pininside"],trial.interior(),strict=True)]
    assert len(new)==192
    for a,b in zip(new[::2],new[1::2],strict=True):
        pair(a,b)
    return z[0]+z[1],new


def plot(g):
    z,added=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(11.9,5.2),gridspec_kw=dict(width_ratios=(.94,1.14)))
    fig.subplots_adjust(left=.081,right=.977,top=.771,bottom=.213,wspace=.24)
    fig.text(.03,.926,"Seat adjustment leaves one stop outside the force band",fontsize=15.6,weight="bold")
    fig.text(.03,.863,"Symmetric jaw simulation   /   free cavity versus a fitted interval   /   M1, 20 N, 48 kHz, delayed read on the right",fontsize=9.6,color="#435d6d")
    for i,key in enumerate(("t","u")):
        pool=[r for r in z if r["rule"]==key and r["N"]==20.]
        x=[r["estimate_N"] for r in pool]
        y=[r["seat_N"] for r in pool]
        col=COLORS[1-i]
        a.scatter(x,y,s=15,c=col,alpha=.48,marker="o^"[i],label=NAMES[i])
        for d in range(2):
            test=[r for r in pool if r["motor"]=="M1" and r["slot"]=="b" and r["selection"]=="high"
                  and r["balanced"]==bool(d)]
            assert len(test)==9
            b.plot([r["shift_um"] for r in test],[r["seat_N"] for r in test],ls=("--","-")[d],
                   marker="o^"[d],ms=4,lw=1.25,c=col,label=NAMES[i]+(" · 0 / +5%"," · −5 / +5%")[d])
    limits=(17.66,22.65)
    a.plot(limits,limits,c="#576a7b",lw=.9,zorder=0)
    for ax in (a,b):
        ax.axhline(22.,color="#ad5725",ls=":",lw=1.1)
    a.axhline(18.,color="#ad5725",ls=":",lw=1.1)
    a.set(xlim=limits,ylim=limits,xlabel="Static prediction (N)",ylabel="Final 200 ms mean (N)")
    a.legend(loc="center left",frameon=False,fontsize=8.5)
    b.set(xlim=(-55,55),ylim=(21.2,22.65),xticks=[-50,-25,0,25,50],xlabel="Stop offset (µm)",ylabel="Final 200 ms mean (N)")
    b.legend(loc="upper center",frameon=False,ncol=2,fontsize=8.4)
    a.set_title("A    Both motors, both slots and both clocks",loc="left",fontsize=11)
    b.set_title("B    Two high predictions on one motor",loc="left",fontsize=11)
    fig.text(.035,.036,"Dotted lines mark the 18 and 22 N limits. Signs give the primary and secondary rate errors. New intermediate builds are scored separately.",
             color="#435d6d",fontsize=8.9)
    save(fig,"pingap")

def report(g):
    runs,new=results(g)
    free,fitted=runs[:756],runs[756:]
    assert count(free)==710 and count(fitted)==755 and count(new)==192
    assert all(r["N"]==20. and r["rates_2"]==1.05 and r["events"]=="regulation" for r in runs if not r["passed"])
    assert [r["case"] for r in fitted if not r["passed"]]==[677]
    bad=fitted[677]
    assert bad["fit"]=="u_24220000" and bad["shift_um"]==25.
    assert count(free,"changed_gate")==45
    lines=["# F39x · sensitivity to assembly and timing","",
        "![Static and dynamic reactions](figures/pingap.svg)","",
        "Allowing either spring to be nominal leaves one missed",
        "20 N case with a fitted seat. The equal-and-opposite",
        "subset clears all selected fitted cases, with just 0.039 N",
        "minimum margin. Preserve that subset for further work.",
        "Neither free-gap rule passes. Changing only the residual",
        "gap bands recovers 45/46 misses without creating a new one.",
        "Every miss uses a +5% secondary rate.","",
        "## Matched stop decisions","",
        "At each gap rule there are 17 rate pairs with signed errors",
        "of opposite sign or at least one zero. Five have equal and",
        "opposite errors, including the nominal pair. Enumerate",
        "three independent radius, shoulder and gap levels on each",
        "track for 12,393 discrete assemblies per rule. Free means",
        "0, 22.5 or 45 µm of positive seat play or exact seating.",
        "Fitted uses ±10 µm around 35, 22.5 or 10 µm for early,",
        "nominal or late take-up. These are gaps after measuring",
        "the spring and cavity. Neither permits negative play.","",
        "Select the highest and lowest computed static load at each",
        "command separately for the 17 and five pair groups.",
        "Each selected geometry runs on two motors over nine",
        "offsets from −50 to +50 µm, with A at 8 and 48 kHz",
        "and B at 48 kHz. Of 432 selections in each group, 108",
        "are shared. The union has 756 distinct tests per gap",
        "rule. Changing the rule retains the exact same rate,",
        "radius and shoulder settings in all 756 comparisons.",
        "Do not add overlapping rows or interpret these selection",
        "counts as the yield of real parts.","",
        "| Seat | Selection | Pass | Least mean force margin at 1.07 / 2.3 / 20 / 31.5 N (N) | Peak spring (N) |",
        "|---|---|---:|---|---:|"]
    for j,(name,a) in enumerate(zip(NAMES,(free,fitted),strict=True)):
        for k,label in (("opposed_extreme","17 pair extrema"),("balanced_extreme","5 pair extrema"),
                       (None,"Union"),(None,"Intermediate, B")):
            z=new[j::2] if label.startswith("Intermediate") else [r for r in a if not k or r[k]]
            margin=" / ".join(f'{min(r["target_room_N"] for r in z if r["N"]==t):.4f}' for t in trial.LOADS)
            lines.append(f'| {name} | {label} | {count(z)}/{len(z)} | {margin} | {high(z,"peak_spring_N"):.3f} |')
    lines+=["",
        "The intermediate series uses 12 further builds per rule,",
        "eight of them with balanced rates. Each build has one of",
        "four previously unused stop offsets. Eight motor and",
        "request combinations per build give 96 per rule. All pass.",
        "The series does not bound off-grid loads or establish",
        "behavior of either rule after wear.","",
        "## Why a static check alone fails","",
        "The static estimate uses commanded spring extension with",
        "sinusoidal pin motion and no sliding load or dynamics.",
        "A static pass below means only that predicted force lies",
        "in the mean band. The complete test includes the drive,",
        "clearance, timing and final 200 ms mean. Clock changes",
        "compare A at 8 to A at 48 kHz. Slot changes compare A",
        "to B at 48 kHz. Each contrast uses 252 pairs.","",
        "| Seat | Static pass | Changed decisions | Largest difference (N) | Clock flips | Slot flips |",
        "|---|---:|---:|---:|---:|---:|"]
    for name,z in zip(NAMES,(free,fitted),strict=True):
        flips=sum(r["passed"]!=r["static_pass"] for r in z)
        lines.append(f'| {name} | {count(z,"static_pass")}/756 | {flips} | '+
                     f'{max(abs(r["change_N"]) for r in z):.4f} | {count(z[:252],"clock_flip")} | {count(z[:252],"slot_flip")} |')
    lines+=["",
        f'The fitted miss `{bad["id"]}` uses M1 at +25 µm,',
        "nominal primary, +5% secondary, both radii +50 µm,",
        "both shoulders early and both gaps 25 µm. The static",
        f'estimate is {bad["estimate_N"]:.6f} N. The A readings at 8 and 48 kHz are',
        f'{fitted[173]["seat_N"]:.6f} and {fitted[425]["seat_N"]:.6f} N. B reads 250 µs later',
        f'and reaches {bad["seat_N"]:.6f} N, over the 22 N maximum.',
        "All three show only code 23 during the last 200 ms.",
        f'The −5% primary in the paired B case gives {fitted[683]["seat_N"]:.6f} N.',
        "Try finite rate intervals with a softer secondary.",
        "Tight spring and seat distributions remain unverified.","",
        "[1,512 selected motions](pingap.csv) · [192 additional builds and loads](pininside.csv) ·",
        "[Generator](../scripts/pin_gap.py) · [Protocol](../paper/experiments.md).",
        "Run `python -m scripts.gap_report`.","",
        *sources(g),""]
    assert all(fitted[i]["codes_100um"]=="23" for i in (173,425,677))
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        for name,z in zip(("pingap","pininside"),results(g),strict=True):
            write_table(E/(name+".csv"),z)
        style()
        plot(g)
        (E/"pingap.md").write_text(report(g))
