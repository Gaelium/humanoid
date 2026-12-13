"""F40c. Counterfactual bounds on each pose of 48 full plate returns."""
from collections import Counter

import numpy as np

from robot import cover_probe,rim_clearance
from robot.ledger import canonical
from robot.storage import Budget
from scripts import common_report,cover_trials
from scripts.cloth_report import E,groups,sources,style,plt,COLORS,save,write_table

INPUTS="plateguard covercheck"
TABLES=("covercheck","trimpath","trimrate")
SHAPES=("original",*cover_probe.NAMES)
SIZES=(26.,*cover_probe.HEIGHTS)
CLOCKS=(4,8,16)


def status(lo,hi):
    return "clear" if lo>=2. else "miss" if hi<2. else "uncertain"


def interval(a,b):
    """Both the same-bound change and the entire allowed distance difference."""
    lo=max(0.,max(a["lower_mm"],b["lower_mm"])-min(a["upper_mm"],b["upper_mm"]))
    hi=max(a["upper_mm"]-b["lower_mm"],b["upper_mm"]-a["lower_mm"])
    shift=max(abs(a[k]-b[k]) for k in ("lower_mm","upper_mm"))
    return dict(min_delta_mm=lo,max_delta_mm=hi,bound_change_mm=shift,
                bound_agree=shift<=1.,agreement="yes" if hi<=1. else "no" if lo>1. else "uncertain")


def controls(r,prior):
    c,m=r["initial"],r["metrics"]
    old=prior.get(canonical({k:v for k,v in c.items() if k!="cover_probe"}))
    assert (old is None)==(c["dt"]==1/16000)
    if old is not None:
        for field in ("assets_sha256","events","event_s","cause","outcome","retries","interventions"):
            assert r[field]==old[field],(field,r["id"])
        assert {k:v for k,v in m.items() if k!="cover_probe"}==old["metrics"]
    a=common_report.audit(r)
    sample=m["guide_sweep"]
    probe=m["cover_probe"]
    trace=np.asarray(probe["approach_s_mm_axis"])
    assert trace.shape==(301,7)
    np.testing.assert_allclose(trace[:,0],68.+np.arange(301)*.01,atol=1.e-6,rtol=0.)
    np.testing.assert_allclose(np.linalg.norm(trace[:,4:],axis=1),1.,atol=1.e-6,rtol=0.)
    assert probe["samples"]==sample["samples"]>0
    header=dict(id=r["id"],start=c["matched_case"],mode=c["mode"],motor=a["motor"],
                diameter_mm=round(c["radius"]*2000),level=c["build_mass"],khz=round(.001/c["dt"]))
    row=dict(**header,prior=old["id"] if old else None,slip_mm=a["slip_mm"],spring_N=a["spring_N"],
             slider_mm_s=a["slider_mm_s"],shaft_mm_s=a["shaft_mm_s"],contact_N=m["rim"]["contact_N"],
             adjusted_x_mm=m["correction_mm"][0],adjusted_y_mm=m["correction_mm"][1],
             error_mm=m["center_error_mm"],latched=m["latched"],seated=m["seated"],
             passed=a["passed"],band=a["band"],events=" ".join(r["events"]))
    paths=[]
    for tag,height in zip(SHAPES,SIZES,strict=True):
        q=sample if tag=="original" else probe["unions"][tag]
        bound=interval(q,sample)
        if tag=="partition":
            assert bound["min_delta_mm"]<=.001
        assert q["samples"]==probe["samples"] and q["uncertainty_um"]<=10.00001
        flags=rim_clearance.flags(q,.002)
        if tag=="original":
            assert set(flags)==set(r["events"])&{"gap_precision","gap_margin","gap_uncertain","no_transfer"}
        else:
            assert q["events"]==flags
            for label in ("lower","upper"):
                src=probe["rear"] if q[label+"_part"]=="rear" else probe["front"][tag]
                assert q[label+"_mm"]==src[label+"_mm"]
                assert set(("axis","box_mm","cylinder_mm")).issubset(src)
        t=q["closest_s"] if tag=="original" else q["upper_s"]
        item=dict(**header,shape=tag,height_mm=height,samples=q["samples"],lower_mm=q["lower_mm"],
                  upper_mm=q["upper_mm"],precision_um=q["uncertainty_um"],
                  lower_s=q["lower_s"],upper_s=t,lower_side=q.get("lower_part"),upper_side=q.get("upper_part"),
                  changed_ms=round(1000.*(t-sample["closest_s"]),5),
                  clearance=status(q["lower_mm"],q["upper_mm"]),events=" ".join(flags))
        paths.append(item)
    for a,b in zip(paths[1:],paths[2:]):
        assert a["upper_mm"]+.00001>=b["lower_mm"]
    return row,paths


def pairs(a,b,x,y):
    assert a["start"]==b["start"] and a["level"]==b["level"] and a["khz"]*2==b["khz"]
    assert x["shape"]==y["shape"]
    slip=abs(a["slip_mm"]-b["slip_mm"])
    return dict(coarse=a["id"],fine=b["id"],start=a["start"],mode=a["mode"],level=a["level"],
                shape=x["shape"],coarse_khz=a["khz"],fine_khz=b["khz"],
                same_events=a["events"]==b["events"],original_pair=a["band"] and b["band"] and slip<=1.,
                slip_change_mm=slip,slip_check=slip<=1.,x_change_mm=abs(a["adjusted_x_mm"]-b["adjusted_x_mm"]),
                both_clear=x["clearance"]==y["clearance"]=="clear",**interval(x,y))


def results(g):
    base={canonical(r["initial"]):r for r in g["plateguard"]}
    z=g["covercheck"]
    assert [r["initial"] for r in z]==list(cover_trials.cases())
    rows,paths,delta=[],[],[]
    last=None
    for i,r in enumerate(z):
        a,q=controls(r,base)
        if i%3:
            b,p=last
            delta.extend(pairs(b,a,x,y) for x,y in zip(p,q,strict=True))
        rows.append(a)
        paths.extend(q)
        last=a,q
    assert len(rows)==48 and len(paths)==240 and len(delta)==160
    return rows,paths,delta

def plot(tables):
    rows,paths,pairs=tables
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(12.6,6.),gridspec_kw=dict(width_ratios=[1.1,1.]))
    fig.subplots_adjust(left=.081,right=.97,bottom=.138,top=.78,wspace=.29)
    fig.suptitle("One millimeter of relief is insufficient",x=.044,y=.982,ha="left",weight="bold",fontsize=18)
    fig.text(.044,.899,"48 assisted unloads   /   moving plate   /   2 mm required over the entire transfer   /   saved poses only",fontsize=11)
    a.set_title("A   Lower bound on the original paths",loc="left",pad=12)
    p=[q for q in paths if q["shape"]=="nominal"]
    k=[q for q in paths if q["shape"]=="original"]
    lim=max(x["upper_mm"] for x in p)+.4
    a.plot([0,lim],[0,lim],ls=":",color="#6b7e87",lw=.9)
    for i,v in enumerate(CLOCKS):
        group=[(x,y) for x,y in zip(k,p,strict=True) if x["khz"]==v]
        a.scatter([x["lower_mm"] for x,y in group],[y["lower_mm"] for x,y in group],s=39,
                  label=f"{v} kHz",color=COLORS[i],marker=("o","^","s")[i],alpha=.8)
    a.axvline(2.,ls="--",lw=.85,c="#516678")
    a.axhline(2.,ls="--",lw=.85,c="#516678")
    a.axhspan(0.,2.,color="#f5e4dc",alpha=.5,zorder=-1)
    a.set(xlabel="Uncut housing (mm)",ylabel="Front reduced by 1 mm (mm)",xlim=(0,lim),ylim=(0,lim))
    b.set_title("B   Closest approach for each start",loc="left",pad=12)
    categories=[]
    b.axvspan(0,2.,color="#f5e4dc",alpha=.5)
    b.axvline(2.,ls="--",lw=.9,c="#516678")
    for i in range(0,48,3):
        group=p[i:i+3]
        y=i//3
        categories.append(str(group[0]["start"])+("   + mass" if group[0]["level"]=="margin" else "   guard"))
        x=[q["lower_mm"] for q in group]
        b.hlines(y,min(x),max(x),color="#90a7b1",lw=1.)
        for j,v in enumerate(x):
            b.scatter(v,y+(j-1)*.16,color=COLORS[j],s=27,marker=("o","^","s")[j],zorder=3)
    b.set(xlabel="Lower bound with 1 mm front relief (mm)",yticks=range(len(categories)),
          yticklabels=categories,ylim=(15.7,-.7),xlim=(0,lim))
    b.tick_params(axis="y",labelsize=8.4)
    fig.legend(*a.get_legend_handles_labels(),ncol=3,loc="upper left",bbox_to_anchor=(.035,.884),frameon=False)
    save(fig,"covercheck")


def report(g,tables):
    rows,paths,pairs=tables
    main=[q for q in paths if q["shape"]=="original"]
    primary=[q for q in paths if q["shape"]=="nominal"]
    b=[q for q in pairs if q["shape"]=="original"]
    best=min(primary,key=lambda t:t["lower_mm"])
    worst=min(main,key=lambda t:t["lower_mm"])
    eq=sum(q["prior"] is not None for q in rows)
    out=["# How far must the leading corner move?","",
         "F40c · Only the existing full housing took part in contact dynamics.",
         "The three trims are calculations over the recorded path. None",
         "moves the drive, changes the earlier decision or qualifies a cover.","",
         f"The primary 25 mm front half-height still leaves a minimum of",
         f"{best['lower_mm']:.4f}–{best['upper_mm']:.4f} mm at start {best['start']} with",
         f"the {best['level']} mass at {best['khz']} kHz. That is below 2 mm.",
         "Even the 24.8 mm variant misses. Advance the stepped cover with",
         "a matching bracket to a separate full interactive comparison.","",
         "![Measured versus assumed front wall](figures/covercheck.svg)","",
         "## All 48 transfers","",
         "Each lower and upper value brackets the minimum across sampled",
         "poses. The two parts meet at X = 97.4 mm. The perturbed front",
         "extends to X = 121.4. Rear height stays at 26 mm. The partition",
         "control preserves the original volume. Its distance intervals",
         "intersect those from the unsplit model in all 48 cases.","",
         "| Geometry | Front half-height mm | ≥2 mm | Below | Uncertain | Lowest bound mm | Max width µm |",
         "|---|---:|---:|---:|---:|---:|---:|"]
    for key,h in zip(SHAPES,SIZES,strict=True):
        z=[r for r in paths if r["shape"]==key]
        d=Counter(t["clearance"] for t in z)
        out.append(f"| {key} | {h:.1f} | {d['clear']} | {d['miss']} | {d['uncertain']} | "
                   f"{min(t['lower_mm'] for t in z):.5f} | {max(t['precision_um'] for t in z):.4f} |")
    out+=["",f"The smallest original actual-path clearance is bounded by {worst['lower_mm']:.4f}",
          f"and {worst['upper_mm']:.4f} mm. Maximum guide contact normal force across",
          f"these runs is {max(r['contact_N'] for r in rows):.4f} N. A clearance miss",
          "and an actual contact are distinct. Saved transforms cover 68–71 s",
          f"at 10 ms with {sum(q['samples'] for q in main):,} full-rate poses evaluated overall.",
          f"The primary trim changes the reported upper witness time by up",
          f"to {max(abs(q['changed_ms']) for q in primary):.3f} ms. The hardest original pose alone cannot",
          "establish the limit under a geometry change.","",
          "## Which starts miss even with the primary trim?","",
          "| Start | Mode | Mass | kHz | Original mm | Revised interval mm | Spring N |",
          "|---:|---|---|---:|---:|---:|---:|"]
    for q,t,w in zip(rows,primary,main,strict=True):
        if t["clearance"]!="clear":
            out.append(f"| {q['start']} | {q['mode']} | {q['level']} | {q['khz']} | {w['lower_mm']:.3f} | "
                       f"{t['lower_mm']:.4f}–{t['upper_mm']:.4f} | {q['spring_N']:.2f} |")
    out+=["","## Clocks and controls","",
          f"{eq}/32 matched 4 and 8 kHz controls reproduce original XML,",
          "event sets, timestamps, metrics and outcomes after removing only",
          f"the new observer. All {sum(q['latched'] and q['seated'] for q in rows)} recorded seated and latched",
          f"ends include {sum(q['passed'] for q in rows)} full passes. Keep the",
          f"{sum('spring_force' in q['events'] for q in rows)} spring-limit misses visible. Largest slip",
          f"{max(q['slip_mm'] for q in rows):.3f} mm, peak spring {max(q['spring_N'] for q in rows):.3f} N.",
          f"{sum(q['slip_check'] for q in b)}/32 adjacent pairs meet 1 mm slip agreement.",
          f"{sum(q['original_pair'] for q in b)}/32 also pass both earlier full decisions.",
          "For clearance compare like bounds to one another, then test the",
          "entire possible distance difference across the two intervals.","",
          "| Profile | kHz | Like bounds ≤1 mm | Entire interval ≤1 mm | Unresolved | Largest possible Δ mm |",
          "|---|---|---:|---:|---:|---:|"]
    for key in SHAPES:
        for rate in CLOCKS[1:]:
            q=[v for v in pairs if v["shape"]==key and v["fine_khz"]==rate]
            n=Counter(t["agreement"] for t in q)
            out.append(f"| {key} | {rate//2} and {rate} | {sum(t['bound_agree'] for t in q)}/16 | "
                       f"{n['yes']}/16 | {n['uncertain']} | {max(t['max_delta_mm'] for t in q):.4f} |")
    out+=["","The [rack observation](outbound.md) isolates a large change",
          "in X before the hand acquires the dish. The [mechanical response](elastic.md)",
          "also limits the feasible housing shape. Neither is an estimate",
          "of wet hand friction or of collision probability between samples.","",
          "```bash",g["covercheck"][1]["replay"],"python -m scripts.cover_report","```","",
          "[Original outcomes](covercheck.csv) · [Geometry](trimpath.csv) · [Clock pairs](trimrate.csv)","",
          *sources(g),""]
    return "\n".join(out)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        tables=results(g)
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        (E/"covercheck.md").write_text(report(g,tables))
        plot(tables)
