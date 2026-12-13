"""F39g–h. Map physical travel and measurement uncertainty to force error."""
import numpy as np

from robot.storage import Budget
from robot.hub_cell import STOPS,TOL
from robot.cell_scale import REQUESTS
from scripts import cell_trials,spring_variants
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources

INPUTS="hubcell hubcal earlyfit cellscale"


def results(g):
    parents=g["earlyfit"]
    trials=g["cellscale"]
    assert [r["initial"] for r in parents]==spring_variants.cases()
    assert [r["initial"] for r in trials]==cell_trials.cases()
    assert tuple(r["case"] for r in parents if r["metrics"]["good_hardware"]==128)==cell_trials.PICKS
    control=parents[9]["metrics"]
    old=g["hubcell"][22]["metrics"]
    cal=g["hubcal"][7]["metrics"]
    assert control["radii_mm"]==old["arm_mm"] and control["gaps_mm"]==old["gap_mm"]
    for k,out in (("extension_mm","travel_mm"),("compression","compression"),("bearing_N","bearing_N")):
        assert old["upper"][k]==control[out]
    assert old["acceptable"]==cal["control"]["passed"]==control["uncalibrated"]
    assert control["acceptable"]==[b["passed"] for b in cal["bounds"]]
    assert control["slack_um"]==cal["smallest_um"]
    physical,reference=[],[]
    for r in parents+trials:
        c,m=r["initial"],r["metrics"]
        j=dict(id=r["id"],case=r["case"],events=" ".join(r["events"]),profile=c["profile"],
               second=c["second"],stop_mm=c["stop"],arm_mm=m["radii_mm"][1],gap_mm=m["gaps_mm"][1])
        j.update({k:m[k] for k in ("good_hardware","uncalibrated","travel_mm","stroke_reserve_mm",
                 "coil_mm","bearing_N","compression","stop_N","valid_stop","slack_um","worst_load_N","ordered")})
        j.update({"valid_"+k:v for k,v in zip(("0","12p5","25","50"),m["acceptable"],strict=True)})
        assert m["passed"]==j["valid_25"]
        if r["batch"]=="earlyfit":
            j.update({"min_mm_"+k:v for k,v in m["min_mm"].items()})
            j.update({"miss_"+k:v for k,v in m["misses"].items()})
            physical.append(j)
            continue
        p=parents[c["parent_case"]]
        ramp=m["ramp"]
        if c["schedule"]=="original":
            assert p["events"]==r["events"]
            assert {k:v for k,v in m.items() if k!="ramp"}==p["metrics"]
        curve=np.array(ramp["envelope_N"])
        assert len(REQUESTS)==ramp["count"]==610 and curve.shape==(610,2)
        lo,hi=curve.T
        assert np.all(hi>=lo) and np.all(np.diff(curve,axis=0)>=0.)
        diff=np.maximum(REQUESTS-lo,hi-REQUESTS)
        frac=diff/REQUESTS
        assert abs(max(diff)-ramp["max_N"])<1.e-6 and abs(max(frac)-ramp["ratio"])<1.e-6
        assert REQUESTS[np.argmax(diff)]==ramp["at_N"] and REQUESTS[np.argmax(frac)]==ramp["relative_at_N"]
        bad=REQUESTS[(frac>np.interp(REQUESTS,STOPS,TOL))|(hi>36.)]
        assert np.array_equal(bad,ramp["missed_loads"]) and len(bad)==ramp["miss_count"]
        assert not set(bad).intersection(STOPS)
        if r["case"]==0:
            np.testing.assert_allclose(curve[np.searchsorted(REQUESTS,STOPS)],
                np.array([cal["bounds"][2][k] for k in ("lo_N","hi_N")]).T,atol=.000001,rtol=0.)
        reference.append(dict(**j,parent=p["id"],schedule=c["schedule"],knots_N=" ".join(map(str,ramp["knots"])),
                        first_N=bad.min(),last_N=bad.max(),**{k:ramp[k] for k in (
                            "count","miss_count","max_N","at_N","ratio","relative_at_N","peak_N")}))
    return physical,reference


def plot(g):
    p,q=results(g)
    choice=cell_trials.pick(g["cellscale"])
    assert choice["case"]==7 and spring_variants.pick(g["earlyfit"]) is None
    fig,axes=plt.subplots(2,2,figsize=(12.,7.3))
    fig.subplots_adjust(left=.081,right=.98,bottom=.095,top=.825,hspace=.51,wspace=.21)
    fig.text(.04,.95,"A shorter stop keeps the coils apart",fontsize=18,weight="bold")
    fig.text(.04,.894,"Analytical screen   /   128 tolerance combinations per layout   /   25 µm extra travel error",
             color="#455d6b",fontsize=10.5)
    a,b,c,d=axes.flat
    for j,(start,label) in enumerate(((9,"Middle"),(12,"Early, same pins"),(15,"Early, new pins"))):
        rows=p[start:start+3]
        x=[r["stroke_reserve_mm"] for r in rows]
        y=[r["coil_mm"] for r in rows]
        a.plot(x,y,"o-",color=COLORS[j],lw=1.35,label=label)
        if j==1:
            for v,w,r in zip(x,y,rows):
                a.annotate(f'{r["stop_mm"]:.1f}',(v,w),xytext=(5,6),textcoords="offset points",fontsize=8)
    a.axvline(.1,color="#44596a",lw=1,ls="--")
    a.axhline(0.,color="#44596a",lw=1,ls="--")
    a.set(xlabel="Travel after 36 N before earliest stop (mm)",ylabel="Coil reserve (mm)",xlim=(-.23,.52))
    a.set_title("A    Same spring pair, three stop positions",loc="left")
    a.legend(fontsize=8,frameon=False,loc="upper right")
    for j,i in enumerate((0,6,7,8)):
        u=q[i]
        v=1000*u["ordered"]
        b.barh(3-j,v,color=COLORS[j],height=.6)
        b.text(v+(1 if v>0 else -1),3-j,f"{v:.1f}",ha="left" if v>0 else "right",va="center",fontsize=9)
    b.axvline(0,color="#44596a",lw=.8)
    b.set_yticks([3,2,1,0],["Middle","Early","Early wide","Early sparse"])
    b.set(xlim=(-34,34),xlabel="Min. separation between reading bands (µm)")
    b.set_title("B    Test weights affect ordering",loc="left")
    for i,(r,label) in enumerate(((g["cellscale"][0],"Middle"),(choice,"Early wide"))):
        low,high=np.array(r["metrics"]["ramp"]["envelope_N"]).T
        y=np.maximum(REQUESTS-low,high-REQUESTS)/REQUESTS*100.
        c.plot(REQUESTS,y,label=label,color=COLORS[i],lw=1.8)
    c.plot(REQUESTS,np.interp(REQUESTS,STOPS,TOL)*100.,ls="--",color="#354b61",label="Band")
    c.set(ylabel="Worst error (%)",xlabel="Requested force per jaw (N)",xlim=(1,31.8),ylim=(0,60))
    c.set_title("C    A wide error band after pickup",loc="left")
    c.legend(frameon=False,fontsize=8,loc="upper right")
    low,high=np.array(choice["metrics"]["ramp"]["envelope_N"]).T
    d.fill_between(REQUESTS,low,high,color=COLORS[1],alpha=.23,label="Early wide")
    d.plot(REQUESTS,REQUESTS,color="#354b61",ls="--",lw=1.)
    idx=np.searchsorted(REQUESTS,STOPS)
    d.scatter(REQUESTS[idx],REQUESTS[idx],s=27,c=COLORS[0],label="Scored loads")
    d.axhline(36.,ls=":",color=COLORS[1],lw=1.25)
    d.set(xlabel="Requested force per jaw (N)",ylabel="Predicted force (N)",xlim=(0,32),ylim=(0,37.5))
    d.set_title("D    All four test loads pass",loc="left")
    d.legend(frameon=False,fontsize=8,loc="upper left",bbox_to_anchor=(0,.93))
    save(fig,"cell")

def report(g):
    p,q=results(g)
    trial=cell_trials.pick(g["cellscale"])
    selected=q[trial["case"]]
    fit=p[trial["initial"]["parent_case"]]
    assert selected["case"]==7 and selected["miss_count"]==172
    lines=["# Early pickup, physical stops and calibration","",
        "![Travel reserves and the force envelope](figures/cell.svg)","",
        "The only layout to meet the original package and calibration screen",
        "is the Middle control. An earlier pickup in the same hub would run",
        "out of coil travel. A shorter stop and new test spacing restore four",
        "test loads across 128 modeled corners. The denser sweep still fails",
        "at 172 of 610 load requests. Withhold full-range qualification.","",
        "## F39g · test the hardware before changing the readings","",
        "The [27 layouts](earlyfit.csv) use the [existing cartridge](fit.md).",
        "Only five clear every geometric corner. All five use the LCM080B 02 M",
        "secondary spring. The earlier option shown below keeps both pin radii.",
        "A positive stroke reserve leaves room to reach 36 N before the first",
        "possible stop. A positive coil reserve leaves travel at the latest stop.",
        "Both bounds include ±0.05 mm equivalent stop error. Retain at least",
        "0.10 mm stroke reserve and the [other fit criteria](../paper/experiments.md).","",
        "| Case | Law | Stop (mm) | 36 N travel (mm) | Stroke reserve (mm) | Coil reserve (mm) | Geometry /128 | Calibrated /128 |",
        "|---:|---|---:|---:|---:|---:|---:|---:|"]
    for u in p[9:18]:
        lines.append(f'| {u["case"]} | {u["profile"]} | {u["stop_mm"]:.2f} | {u["travel_mm"]:.3f} | '
                     f'{u["stroke_reserve_mm"]:.3f} | {u["coil_mm"]:.3f} | {u["good_hardware"]} | {u["valid_25"]} |')
    lines+=["","Gap keeps the matched Middle pin positions for each spring and",
        "changes only the gap. Retune also changes the pin radii. For case 14,",
        f'the second follower moves from {p[9]["gap_mm"]:.3f} to {fit["gap_mm"]:.3f} mm clearance.',
        f'The compression at 36 N is at most {100*fit["compression"]:.1f}% of nominal available travel.',
        "This calculation excludes impact, assembly preload, coil tolerances and wear.",
        f'The computed peak spring reaction at the far stop is {fit["stop_N"]:.2f} N per jaw,',
        "well above the 36 N operating gate. The rigid limit can transmit additional",
        "force through the pins. It cannot serve as overload protection. Where coils",
        "would bind the table excludes that corner from the stop force estimate.",
        "The existing fit CAD retains Middle dimensions. A new drum and a physical",
        "test of keeper fit and end stops are needed before using Early.","",
        "## F39h · test weights and the response between them","",
        "All five control repeats match the original metrics exactly. The original",
        "readings at 2.7 and 3.1 N have overlapping uncertainty for Early. The wide",
        "schedule moves the 3.1 N point to 4.4 N. Sparse drops that one point.",
        "The assumed reference uncertainty remains ±0.10 N and ±15 µm, plus",
        "±25 µm independently at use. Both alternative schedules restore the",
        "ordering test. [All 15 calibration comparisons](cellscale.csv) retain",
        "the original failures. Pass counts refer to the four specified loads.",
        "Intermediate misses are a separate development test on the ramp.","",
        "| Case | Stop case | Schedule | Separation (µm) | Calibrated /128 | Max error (N) | Misses /610 |",
        "|---:|---:|---|---:|---:|---:|---:|"]
    for u in q:
        if u["parent"] in (p[9]["id"],fit["id"]):
            lines.append(f'| {u["case"]} | {u["parent"].split("-")[1]} | {u["schedule"]} | {1000*u["ordered"]:.2f} | '
                         f'{u["valid_25"]} | {u["max_N"]:.3f} | {u["miss_count"]} |')
    m=trial["metrics"]
    lines+=["",f'The registered selection is {trial["id"]}, earlier engagement at',
        f'{fit["stop_mm"]:.2f} mm stop travel, wide schedule. It has {fit["uncalibrated"]}/128',
        "uncalibrated passes. The selected order and position gates retain all",
        f'128 with 25 µm extra error and {selected["valid_50"]} with 50 µm. The smallest',
        f'allowance is {selected["slack_um"]:.2f} µm at {selected["worst_load_N"]:.2f} N.',
        "The selected spacing wins on absolute error over the sparser schedule.",
        "Selection within this screen allows a bench comparison only.","",
        "| Request (N) | Lowest (N) | Highest (N) | Type |","|---:|---:|---:|---|"]
    for x in (1.07,2.3,2.7,5.,10.,20.,31.5):
        a,b=m["ramp"]["envelope_N"][np.searchsorted(REQUESTS,x)]
        lines.append(f'| {x:.2f} | {a:.3f} | {b:.3f} | '+("Scored" if x in STOPS else "Intermediate")+" |")
    lines+=["",f'The missed samples span {selected["first_N"]:.2f} to {selected["last_N"]:.2f} N.',
        f'The largest relative error is {100*selected["ratio"]:.1f}% at {selected["relative_at_N"]:.2f} N.',
        "A reading taken at the output can also mix in rack take-up. This table",
        "isolates the spring and assumes travel across it can be measured directly.",
        "The demonstrated spacing does not resolve the physical sensor placement.",
        "Test direct force measurement at the pads, including shear, contact location",
        "and loading direction. Require a force-limited response to loss of feedback.",
        "Actual rising and falling force must be measured before any powered use.","",
        "The ramp checks 1.07 N and 1.10 through 31.50 N every 0.05 N.",
        "At each request take the extrema over the 128 tolerance combinations and",
        "both endpoints of the calibration and measurement intervals. The relative",
        "band is 20% through 2.3 N and 10% above 20 N, with linear interpolation",
        "between them. Each missed request is counted once. Full force envelopes",
        "are in each cellscale record in that order. The [calculation](../robot/cell_scale.py)",
        "checks monotonicity on the sampled ramp. No claims between samples,",
        "about production yield, or about trajectory tracking are implied.","",
        *sources(g),"","Regenerate with `python -m scripts.cell_report`.",""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        p,q=results(g)
        write_table(E/"earlyfit.csv",p)
        write_table(E/"cellscale.csv",q)
        style()
        plot(g)
        (E/"cell.md").write_text(report(g))
