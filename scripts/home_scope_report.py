"""Pair transfer strata, report model-dependent bounds and gains, retain every start."""
from collections import Counter,defaultdict
from math import sqrt

import numpy as np

from robot import home_domain as d,home_scope as scope
from robot.storage import Budget
from scripts.cloth_report import E,groups,write_table,style,save,plt
from scripts.home_report import label
from scripts.home_scope_trials import N,START

KEYS=tuple(g.key for g in scope.VARIANTS)
NAMES=("Aha estimate","Twin","Twin with deck clearance","Lower wrist","Outboard lifts","Longer links")
CELLS=("Familiar","New item","New room","Both new")
HUE=("#6e7986","#607fa1","#197469","#b2542c","#434890","#9a6c14")


def interval(k,n):
    z=1.959963984540054
    p=k/n
    m=(p+z*z/(2*n))/(1+z*z/n)
    w=z*sqrt(p*(1-p)/n+z*z/(4*n*n))/(1+z*z/n)
    return round(100*(m-w),3),round(100*(m+w),3)


def results(rows):
    by=defaultdict(dict)
    for r in rows:
        c=r["initial"]
        assert c["seed"] not in by[c["task"],c["cell"]]
        z=r["metrics"]
        assert z["support_margin_mm"]>=0.
        assert (r["outcome"]=="pass")==z["geometry"]["clear"]["any_stop"]
        by[c["task"],c["cell"]][c["seed"]]=z
    assert len(rows)==len(d.TASKS)*4*N
    out=[]
    for task in d.TASKS:
        for cell in d.CELLS:
            index=by[task,cell]
            assert set(index)==set(range(START,START+N))
            for key in KEYS:
                same=by[task,"same"]
                score=Counter()
                failures=Counter()
                for seed,z in index.items():
                    opt=z["geometry"][key]
                    passed=opt["any_stop"]
                    assert not opt["fixed"] or passed
                    score["fixed"]+=opt["fixed"]
                    score["possible"]+=passed
                    score["closer"]+=passed and opt["shift_mm"]>0
                    score["back"]+=passed and opt["shift_mm"]<0
                    for name,baseline in (("vs_chassis",z["geometry"]["clear"]["any_stop"]),
                                          ("vs_familiar",same[seed]["geometry"][key]["any_stop"])):
                        score[name+"_gain"]+=passed and not baseline
                        score[name+"_loss"]+=baseline and not passed
                    failures.update(opt["flags"])
                assert score["fixed"]+score["closer"]+score["back"]==score["possible"]
                lo,hi=interval(score["possible"],N)
                out.append(dict(task=task,cell=cell,geometry=key,n=N,**score,lower_pct=lo,upper_pct=hi,
                                **{k:failures[k] for k in scope.PROBLEMS}))
    return out


def sum_by(out,key,name="possible",cell=None,task=None):
    return sum(r[name] for r in out if r["geometry"]==key and
               (cell is None or r["cell"]==cell) and (task is None or r["task"]==task))


def plot(out):
    from matplotlib.colors import LinearSegmentedColormap
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(12.6,8.6),gridspec_kw={"width_ratios":[1,.9]})
    fig.subplots_adjust(left=.14,right=.951,bottom=.13,top=.802,wspace=.25)
    ink="#172f40"
    fig.text(.036,.94,"Reach changes with the room",weight="bold",fontsize=19,color=ink)
    fig.text(.036,.90,"100 paired starts per task and condition. Geometry only. These counts exclude all contact and control checks.",fontsize=11)
    vals=np.array([[sum_by(out,"clear",cell=cell,task=k) for cell in d.CELLS] for k in d.TASKS])
    cmap=LinearSegmentedColormap.from_list("reach",["#f7d6bc","#f3ede5","#a6dccc","#106b64"])
    a.imshow(vals,aspect="auto",vmin=0,vmax=100,cmap=cmap,interpolation="nearest")
    for (i,j),n in np.ndenumerate(vals):
        a.text(j,i,str(n),ha="center",va="center",color="white" if n>=87 else ink,
               weight="bold" if n<80 else "normal",fontsize=9)
    a.set_yticks(range(len(d.TASKS)),[label(k) for k in d.TASKS])
    a.set_xticks(range(4),CELLS,fontsize=9)
    a.xaxis.tick_top()
    a.set_xticks(np.arange(5)-.5,minor=True)
    a.set_yticks(np.arange(len(d.TASKS)+1)-.5,minor=True)
    a.grid(which="minor",color="white",lw=1.3)
    a.tick_params(which="both",length=0)
    a.set_title("Current Twin after parking choice",loc="left",pad=26)
    for s in a.spines.values():
        s.set_visible(False)
    keys=["aha","clear","suspended","outboard","longer"]
    b.set_title("Coverage by design",loc="left",pad=26)
    b.set_ylim(-.65,len(keys)-.3)
    b.set_xlim(0,7950)
    b.set_xticks([0,1800,3600,5400,7200],["0","1,800","3,600","5,400","7,200"])
    b.set_xlabel("Starts passing the endpoint checks",fontsize=10)
    b.set_yticks([])
    b.spines["left"].set_visible(False)
    b.grid(axis="x",alpha=.20)
    for index,key in enumerate(keys):
        i=len(keys)-1-index
        color=HUE[KEYS.index(key)]
        fixed=sum_by(out,key,"fixed")
        possible=sum_by(out,key)
        name="Current Twin" if key=="clear" else NAMES[KEYS.index(key)]
        b.barh(i,possible,height=.29,color="#b3cecd")
        b.barh(i,fixed,height=.29,color=color)
        b.text(0,i+.26,name,color=ink,weight="bold",fontsize=11)
        b.text(possible+110,i,f"{possible:,}",va="center",fontsize=10,color=ink,weight="bold")
        b.text(0,i-.29,f"{fixed:,} at one stop    +{possible-fixed:,} by repositioning",fontsize=9)
    fig.text(.036,.046,"The pale bar segments count cases recovered at a second or third parking pose. Unknown enclosure clearance on the AhaRobot estimate is excluded.",fontsize=9)
    save(fig,"homescope")

def report(values,rows):
    lines=["# G2a · Endpoint opportunity in unfamiliar homes","",
        "Moving the base recovers 762 requests on the present machine. The best isolated "
        "change adds 309 net opportunities by moving the lifts outward and letting them descend. "
        "This result justifies testing real clearances and contact. It cannot establish reliable pickup.","",
        "![Geometry by task, room and design](figures/homescope.svg)","",
        "## Matched starts","",
        "Each of 18 tasks contributes 100 latent indices. Each index generates four exposures by crossing "
        "two room families with two object families. All six machines use the same frames. The endpoint data "
        "contain no dynamic stepping, collision-free route or fabric acquisition. The same index recurs in "
        "the four cells. The fraction over 7,200 exposures weights each task equally and is not an estimate "
        "of work done in a particular house.","",
        "| Design | One stop | With base choice | Gained vs current | Lost vs current | "
        "Familiar | Item | Room | Both |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for name,key in zip(NAMES,KEYS,strict=True):
        vals=[sum_by(values,key,v) for v in ("fixed","possible","vs_chassis_gain","vs_chassis_loss")]
        vals.extend(sum_by(values,key,cell=cell) for cell in d.CELLS)
        lines.append("| "+name+" | "+" | ".join(f"{v:,}" for v in vals)+" |")
    tips=scope.floor_bound()
    count=lambda k:sum(z["metrics"][k] is not None and z["metrics"][k]<5. for z in rows)
    lines.extend(["",
        "The first four count columns each use 7,200 starts. Each family column uses 1,800. The "
        "[432 task and condition rows](homescope.csv) include paired gains, losses, limit counts "
        "and 95% Wilson intervals per 100 starts. The [input](configs/homescope.json) and "
        "[protocol](../paper/experiments.md) specify all draws. Shards "
        "[0000](runs/homescope.0000.jsonl) through [0071](runs/homescope.0071.jsonl) each hold "
        "100 full case records including seed, digest and replay command. No missing starts or "
        "initial support violations. This is the [AhaRobot reconstruction](../design/baseline.md), "
        "with no assumption of matching enclosures or published task performance.","",
        "### Which change buys access?","",
        "- The present Twin recovers 652 requests by moving closer and 110 by standing farther back. "
        "The Twin clears 651 more requests than the reconstruction with its own lift and opening limits. "
        "Use the reported gains and losses because these are different sets of requests.",
        "- A fixed 115 mm wrist drop gains every floor target but sacrifices 999 previous opportunities. "
        "Outboard columns gain 398 and lose 89. Longer links gain 170 and lose 32, with no floor recovery. "
        "See [cost assumptions and competing designs](../hardware/access.md).",
        "- New objects change jaw friction, geometry and orientation. Friction does not enter the reach check. "
        "The unchanged total for isolated object novelty on the current design cannot establish grasp transfer. "
        "On the new room variants vertical lift and radial reach limit entry and extraction, especially at the basin and basket.",
        f"- The fitted Twin also has {count('hand_gap_mm')} paired-hand endpoints with less than 5 mm lateral "
        f"case spacing by the simple span estimate and {count('headroom_mm')} shelf cases with less than 5 mm "
        "nominal overhead. These indicators flag risks outside the common reach score. Full geometry and load checks "
        "are required. A route that changes the approach may avoid them.","",
        "## Floor bound","",
        "A level chassis has a modeled minimum lift of 230 mm. The farthest nose is 184 mm forward. "
        "Allow 60 mm of slide, 16 mm pad thickness, 3 mm center travel and 52 mm of heel half-width "
        "at that same point, even though the nose is narrower. The largest distance is bounded by "
        f"√(184² + 79² + 52²) = {tips['radius_mm']:.2f} mm. With any wrist rotation the lowest point is "
        f"at least {tips['nominal_mm']:.2f} mm above the floor. A vertical approach stops "
        f"{tips['vertical_mm']:.0f} mm above the floor. A 4 mm flat sock is out of reach. This "
        "geometric bound assumes nominal stops and a level, undeformed machine.","",
        "The 223 mm deck and 62 mm carriage half-height also overlap in plan at the current shoulders. "
        "Adjacent links can be omitted from automatic collision pairs. Requiring another 5 mm gives "
        "a 290 mm carriage floor. Using this constraint does not change the endpoint count in this set. "
        "An outboard carriage at ±235 mm leaves 15 mm to the side of the 360 mm deck. Tire, elbow, "
        "cross-tie and actual ground clearance remain independent questions.","",
        "Rebuild with `python -m scripts.home_scope_report`. The fallible first control remains "
        "available in the [integrated comparison](home.md).",""])
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(15000000):
        rows=groups("homescope")["homescope"]
        out=results(rows)
        write_table(E/"homescope.csv",out)
        plot(out)
        (E/"homescope.md").write_text(report(out,rows))
