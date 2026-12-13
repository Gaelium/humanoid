"""F36t. Keep anchored and reflected placement criteria and observe both hems."""
from functools import lru_cache
import numpy as np

from robot import crease,fold_score
from robot.storage import Budget
from scripts import hands_report,center_fold
from scripts.cloth_report import E,groups,write_table,style,plt,save,COLORS,device_report,sources
from scripts.drive_sample import low,high,count

INPUTS="twohands midfold"
COLUMNS=("time_s","near_min_mm","far_min_mm","near_x_mm","far_x_mm","gap_xy_mm","gap_xyz_mm")


def reflected():
    """Perfectly place the original near half over the reversed far half."""
    shape=(25,33)
    grid=np.zeros((*shape,3))
    grid[:,:,0]=np.linspace(-.12,.12,shape[0])[:,None]
    grid[:,:,1]=np.linspace(-.16,.16,shape[1])
    result=grid.copy()
    result[:12,:,0]+=.120
    result[:12,:,2]=.003
    result[12:,:,0]=.120-result[12:,:,0]
    x,y=result.reshape(-1,3),grid.reshape(-1,3)
    return {**fold_score.placement(x,y,shape),**crease.inverted(x,y,shape)}


def observe(r):
    c,m=r["initial"],r["metrics"]
    x,parts=hands_report.observe(r)
    assert r["mode"]=="M" and not r["interventions"] and not r["retries"]
    assert m["inverted_flags"]==crease.alternative(m,r["events"])
    assert (m["stationary_mm"]>45.)==("anchor" in r["events"])
    assert (m["above"]<.85)==("ordering" in r["events"])
    assert (m["across"]<.85)==("incomplete" in r["events"])
    assert x["trace_samples"]==1338
    curves=m["hem_profile"]
    assert [q[0] for q in curves]==[i/10 for i in range(1,134)]
    hem={v[0]:v for v in curves}
    x.update(style=c["crease"],edge_case=c["two_case"],
             alternative=not m["inverted_flags"],alternative_flags=" ".join(m["inverted_flags"]),
             near_return_s=m["return_s"][0],far_return_s=m["return_s"][1],
             crest_hem_mm=hem[5.5][-2],start_hem_mm=hem[6.8][-2],pre_hem_mm=hem[9.8][-2],
             near_pre_mm=hem[9.8][3],far_pre_mm=hem[9.8][4],
             opening_hem_mm=hem[11.][-2],release_delta_mm=m["hem_mm"]-hem[9.8][-2],
             max_transfer_mm=max(m["carry_motion_mm"]))
    for k in ("above_clear","crease_x_mm","reflected_mm","reflected_p90_mm","pause_min_mm"):
        x[k]=m[k]
    rows=[dict(id=r["id"],**dict(zip(COLUMNS,line,strict=True))) for line in curves]
    return x,parts,rows


@lru_cache(maxsize=4)
def reference(style,opening):
    c=next(c for c in center_fold.cases() if c["crease"]==style and c["opening"]==opening)
    return crease.check(c)


def results(g):
    all_=[]
    parts=[]
    hems=[]
    for r,c in zip(g["midfold"],center_fold.cases(),strict=True):
        assert c==r["initial"]
        x,z,h=observe(r)
        other=g["twohands"][c["two_case"]]
        baseline=hands_report.observe(other)[0]
        assert r["assets_sha256"]==other["assets_sha256"]
        for k,v in reference(c["crease"],c["opening"]).items():
            np.testing.assert_allclose(r["metrics"]["reference"][k],v,atol=1.e-6,rtol=0.)
        for k in ("motor","width","mode","spring","khz","order","nx","ny"):
            assert x[k]==baseline[k]
        x.update(edge_id=other["id"],edge_pass=baseline["passed"],edge_flags=baseline["flags"],
                 old_carry=baseline["carry"],old_hold=baseline["hold"],old_fold_mm=baseline["fold_mm"],
                 same_source=r["code_sha256"]==other["code_sha256"])
        all_.append(x)
        parts.extend(z)
        hems.extend(h)
    for a,b in zip(g["midfold"][:6],g["midfold"][6:],strict=True):
        for key in ("hem_profile","curve"):
            assert a["metrics"][key][:68]==b["metrics"][key][:68]
    assert len(all_)==12 and len(parts)==48 and len(hems)==1596
    return all_,parts,hems


def plot(g):
    z,_,h=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.,5.25),gridspec_kw=dict(width_ratios=(1.08,1.)))
    fig.subplots_adjust(left=.073,right=.976,top=.765,bottom=.244,wspace=.24)
    fig.text(.027,.93,"Both hands keep their grip, but the crease opens on release",fontsize=15.5,weight="bold")
    fig.text(.027,.868,"Flat 240 × 320 mm sheet   /   two guided 155 mm hands   /   M1 powered slides   /   10 mm cloth mesh   /   48 kHz",fontsize=9.5,color="#435d6d")
    a.axvspan(9.96,11.18,color="#eee6da",alpha=.75)
    for j,i in enumerate((1,4,7,10)):
        d=[r for r in h if r["id"]==z[i]["id"] and r["time_s"]>=6.8]
        a.plot([r["time_s"] for r in d],[r["gap_xy_mm"] for r in d],lw=1.65,
               c=COLORS[j//2],ls="--" if j%2 else "-",label=z[i]["style"].title()+" "+str(z[i]["width"]))
    a.set(xlabel="Time (s)",ylabel="90th percentile hem mismatch (mm)",xlim=(6.8,13.4),ylim=(0.,86.))
    a.text(10.57,2.1,"Open",ha="center",fontsize=8.3,color="#78582e")
    a.legend(loc="upper left",ncol=2,frameon=False,fontsize=8.4)
    a.set_title("A    Path and starting opening (mm)",loc="left",fontsize=11)
    c=g["midfold"][1]
    sections=c["metrics"]["sections"]
    for k,(t,label) in enumerate(((9.8,"Before opening"),(13.38,"After retreat"))):
        section=next(s for s in sections if s["t"]==t)
        material=np.array(section["material_mm"])
        for sign,nodes in enumerate((material[:13],material[12:])):
            b.plot(nodes[:,0],nodes[:,2]+(1-k)*43.,lw=1.65,c=COLORS[sign],marker="o",ms=2.1,
                   label=("Near half","Far half")[sign] if k==0 else None)
        b.text(-13,34+(1-k)*43.,label,fontsize=9.,weight="bold",color="#415965")
        b.axhline((1-k)*43.,lw=.75,color="#738392")
    b.set(xlim=(-15,137),ylim=(-7,89),xlabel="Across the fold (mm)",yticks=[])
    b.set_aspect("equal",adjustable="box")
    b.legend(loc="upper right",ncol=2,fontsize=8.,frameon=False,handlelength=1.3)
    b.set_title("B    Cloth section at one hand, line 36",loc="left",fontsize=11)
    fig.text(.03,.038,"The shaded interval marks the opening command. The two side views share a scale and have separate table lines. Dots mark cloth nodes.",
             fontsize=9.1,color="#435d6d")
    save(fig,"midfold")

def report(g):
    all_,_,_=results(g)
    truth=reflected()
    assert max(truth["fold_mm"],truth["reflected_mm"])<1.e-8 and truth["above_clear"]==1.
    assert count(all_,"passed")==count(all_,"alternative")==0
    assert low(all_,"carry")==low(all_,"hold")==1. and high(all_,"end_force_N")==0.
    assert high(all_,"face_hits")==0
    a,b=all_[1:3]
    lines=["# F36t · forming the crease from the center","",
        "![Hems and strip cross section](figures/midfold.svg)","",
        "**No complete fold in 12 starts** with either placement",
        "rule. All 12 hold both sides through the carry. Every",
        "one misses the 15 mm median pairing and 20 mm height",
        "requirements. On the straight 36 mm path the two powered",
        "hands approach the alignment target before release,",
        "then the loose edge moves back. Keep that path for",
        "a controlled release comparison.","",
        "## Geometry of the two scores","",
        "Begin with a flat 240 × 320 mm proxy on a continuous",
        "horizontal surface. Two palms descend at the midline",
        "from above, 208 mm apart, using the 155 mm hand with",
        "the 44 mm stepped end. No attached points or supports.",
        "The table, contact and self-collision are simulated.",
        "M supplies the pose. Arm paths are prescribed after",
        "reach and rate checks. Guide directly drives the finger",
        "carriages. M1 and M6 use the Staged drive and finite",
        "shaft dynamics. Keep the 10 mm grid, order two pressure",
        "sampling and 48 kHz integration as development choices.","",
        "The [previous edge test](twohands.md) moves the near half",
        "over a stationary far half. Its two direct guides gave",
        "one pass. Its four powered starts lost the grip. The",
        "new target brings both hems together toward the center",
        "and transports the center crease forward. Even a",
        "synthetic exact reflection of the far half on the",
        f'25 × 33 grid yields {truth["stationary_mm"]:.0f} mm of median movement against',
        "the original 45 mm limit. Both placement scores were",
        "fixed before testing. The extra score keeps every gate",
        "except that displacement test and adds stricter alignment,",
        "clearance and height requirements. See F36t in [the protocol](../paper/experiments.md).",
        "The [edge controls](twohands.csv) and center tests share",
        "assets but span source revisions and different motions.",
        "Do not attribute the difference to one component.","",
        "## Grip and release","",
        f'Hands have {low(all_,"reach_mm"):.1f} mm minimum modeled reach reserve and',
        f'use up to {high(all_,"joint_fraction"):.1%} of the joint rate limits. Lowest',
        f'lift is {low(all_,"lift_mm"):.2f} mm. Through the 0.4 s high pause both',
        f'hems stay at least {low(all_,"pause_min_mm"):.2f} mm clear. Both fingertips',
        "on each hand maintain ≥0.05 N through every pre-release",
        f'carry sample. Largest tracked grip drift is {high(all_,"slide_mm"):.2f} mm',
        f'during the hold and {high(all_,"max_transfer_mm"):.2f} mm through transport.',
        f'No deep face events. Minimum retreat is {low(all_,"retreat_mm"):.2f} mm.',
        "End force is zero on every attempt.","",
        "Read the planar 90th percentile mismatch between paired hem",
        "points at the end of placement (9.80 s), during the opening",
        "command (11.00 s) and after retreat (13.38 s). Record",
        "first near and far hem returns to within 0.05 mm of the",
        "table after exceeding 5 mm clearance in 10 ms samples.","",
        "| Path | Start (mm) | Drive | Near / far return (s) | Hem p90, three times (mm) | Median / p90 pairing (mm) | Height (mm) | Above (%) |",
        "|---|---:|---|---:|---:|---:|---:|---:|"]
    for r in all_:
        label=r["motor"].replace("GUIDE","Guide")
        lines.append(f'| {r["style"].title()} | {r["width"]} | {label} | {r["near_return_s"]:.2f} / {r["far_return_s"]:.2f} | '
                     f'{r["pre_hem_mm"]:.2f} → {r["opening_hem_mm"]:.2f} → {r["hem_mm"]:.2f} | '
                     f'{r["fold_mm"]:.2f} / {r["p90_mm"]:.2f} | {r["height_mm"]:.2f} | {100*r["above_clear"]:.1f} |')
    lines+=["","Above requires ≥1.5 mm vertical separation with the near",
        "half on top. This concerns corresponding material pairs",
        "and does not establish that the entire folded area is",
        "in contact. Straight and curved matched traces coincide",
        "through 6.80 s. The curved path moves the ridge sooner",
        "in the forward direction while keeping the hems in the",
        "air longer on the two wide powered starts. All six arcs",
        "fail the original ordering test.","",
        f'In straight 36 mm M1, from 9.8 s to final rest the',
        f'gap grows by {a["release_delta_mm"]:.2f} mm. For M6 the increase',
        f'is {b["release_delta_mm"]:.2f} mm. Test the same openings with a lower',
        "ridge, longer forward reach and a one-sided release.",
        "No path met the rule for mesh refinement. A clean release",
        "alone is insufficient evidence to advance to garments.","",
        "[Outcomes and drive measurements](midfold.csv) ·",
        "[hem histories](midhems.csv) · [face audit](midfaces.csv) ·",
        "`python -m scripts.crease_report`.","",
        *device_report(g["midfold"]),*sources({"midfold":g["midfold"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(28_000_000):
        g=groups(INPUTS)
        for key,z in zip(("midfold","midfaces","midhems"),results(g),strict=True):
            write_table(E/(key+".csv"),z)
        style()
        plot(g)
        (E/"midfold.md").write_text(report(g))
