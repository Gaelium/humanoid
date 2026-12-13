"""F37i. Pair actual cylinder clearance with corrections, support and task outcomes."""
from collections import Counter
import numpy as np

from robot.storage import Budget
from scripts.rim_targets import INPUTS as CONTROL,BASE,LEVELS,choose,original,regression,trials
from scripts.loaded_report import entry
from scripts.stem_report import geometry
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources

INPUTS=CONTROL+" rimcheck"
ORDER=(BASE,*LEVELS)
METRICS=("lower_mm","slip_mm","p05","duty_ratio","duration_s","correct_x_mm",
         "correct_y_mm","center_error_mm","slider_mm_s","tip_mm","closest_s")


def sample(r,prior):
    c,m=r["initial"],r["metrics"]
    i=c["matched_case"]
    tag=(r["design"],c["lip"])
    assert c==dict(prior["initial"],design=tag[0],lip=tag[1])
    assert c["dt"]==.00025 and c["guide_sweep"]
    d=m["guide_sweep"]
    gap=geometry(d)
    assert d["samples"]>0 and d["lower_mm"]<=d["upper_mm"]
    assert d["uncertainty_um"]<=10.
    assert (d["lower_mm"]<2.)==any(e.startswith("gap_") for e in r["events"])
    dx,dy=m["correction_mm"]
    return dict(**entry(r),source=prior["id"],matched_case=i,level=ORDER.index(tag),
                reach_mm=int(tag[0][-3:]),target_mm=1000*c["lip"],check_upper_mm=gap,
                correct_x_mm=dx,correct_y_mm=dy,center_error_mm=m["center_error_mm"],
                ref_radius_mm=1000*m["reference_radius"],seated=m["seated"],
                final_max_mm=max(m["final_mm"]),**{k:v for k,v in d.items() if not isinstance(v,list)})


def paired(rows):
    old={r["matched_case"]:r for r in rows if r["level"]==0}
    assert sorted(old)==list(range(108,156))
    for r in rows:
        if r["level"]:
            a=old[r["matched_case"]]
            assert all(a[k]==r[k] for k in ("mode","face","task","motor","seed"))
            assert a["id"]==r["source"]
            yield dict(first=a["id"],second=r["id"],matched_case=r["matched_case"],
                       task=r["task"],level=r["level"],rescued=r["passed"] and not a["passed"],
                       lost=not r["passed"] and a["passed"],
                       **{"delta_"+k:r[k]-a[k] for k in METRICS})


def results(g):
    src=original(g)
    assert sorted(src)==list(range(108,156)) and len(src)==48
    assert [r["initial"] for r in g["rimtarget"]]==list(trials())
    assert [r["initial"] for r in g["rimcheck"]]==list(regression(g))
    rows=[sample(r,src[r["initial"]["matched_case"]]) for r in
          list(src.values())+g["rimtarget"]+g["rimcheck"]]
    assert len({(r["matched_case"],r["level"]) for r in rows})==120
    winner=ORDER.index(choose(g))
    assert sorted(r["matched_case"] for r in rows if r["level"]==winner)==list(range(108,156))
    return rows,list(paired(rows))


def plot(g):
    rows,_=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.5,8.3))
    fig.subplots_adjust(left=.078,right=.965,top=.808,bottom=.182,wspace=.21,hspace=.53)
    fig.suptitle("Aim 4 mm higher on the plate rim",size=18,x=.03,y=.958,ha="left",weight="bold")
    fig.text(.033,.89,"Assisted dishwasher    /    Rigid disc    /    Minimum guide clearance at 4 kHz    /    155 or 159 mm hand reach")
    for col,(key,title,unit) in enumerate((("slip_mm","Slip","Rim slip (mm)"),("p05","Support","Grip ratio, 5th percentile"))):
        for j in range(2):
            ax=axes[j,col]
            data=[r for r in rows if (r["matched_case"]>=144)==(j==0)]
            for i in sorted({r["matched_case"] for r in data}):
                z=sorted([r for r in data if r["matched_case"]==i],key=lambda r:r["level"])
                if j:
                    ax.plot([r["lower_mm"] for r in z],[r[key] for r in z],lw=.7,c="#8599a3",alpha=.55)
                for r in z:
                    x,y=r["lower_mm"],r[key]
                    marker={"M":"o","E":"s","A":"^"}[r["mode"]]
                    color=COLORS[(1,3,0,2)[r["level"]]]
                    ax.plot(x,y,marker,ms=5.6,mfc=color if r["motor"]=="M1" else "white",mec=color,mew=1.15)
                    if r["face"]=="Step":
                        ax.plot(x,y,"_",ms=10,mew=1.,c=color)
                    if not r["passed"]:
                        ax.plot(x,y,"x",ms=10,mew=1.35,c="#1a1d28")
            if not j:
                ax.axvline(2.,lw=1.,c="#a65854",ls="--")
            ax.set(title=title+(" on second unload" if not j else " on both loads and first unload"),
                   xlabel="Minimum gap bound (mm)",ylabel=unit)
    for i,(hand,lip) in enumerate(ORDER):
        fig.text(.034+i*.189,.098,f"{hand[-3:]} mm, aim {lip*1000:.0f} mm",weight="bold",
                 color=COLORS[(1,3,0,2)[i]],fontsize=9.6)
    fig.text(.797,.098,"Cross   failed motion",fontsize=9.5)
    fig.text(.034,.048,"Circle   M    /    Square   E    /    Triangle   A    /    Filled   M1    /    Open   M6    /    Bar   stepped face    /    Lower panels link matched starts.",fontsize=9.4)
    save(fig,"rim")

def report(g):
    rows,pairs=results(g)
    write_table(E/"rim.csv",rows)
    write_table(E/"rim_pairs.csv",pairs)
    plot(g)
    win=ORDER.index(choose(g))
    controls=[r for r in rows if r["matched_case"]>=144]
    winner=[r for r in rows if r["level"]==win]
    changes=[r for r in pairs if r["level"]==win]
    assert len(controls)==48 and len(winner)==len(changes)==48 and win==2
    assert all(r["delta_correct_x_mm"]==r["delta_correct_y_mm"]==r["delta_center_error_mm"]==0.
               for r in changes)
    assert Counter(r["mode"] for r in winner)==dict(M=16,E=16,A=16)
    def bound(z,key,f=max):
        return f(r[key] for r in z)
    def interval(z,k):
        return f"{bound(z,k,min):.3f} to {bound(z,k):.3f}"
    def count(z):
        return f"{sum(r['passed'] for r in z)}/{len(z)}"
    def table(z,label):
        return (f"| {label} | {count(z)} | {bound(z,'lower_mm',min):.3f} | {bound(z,'slip_mm'):.3f} | "
                f"{bound(z,'p05',min):.3f} | {bound(z,'center_error_mm'):.3f} | {bound(z,'duty_ratio'):.4f} | "
                f"{bound(z,'duration_s'):.3f} |")
    header=["| Group | Pass | Gap mm | Slip mm | Grip p05 | Error mm | Duty | Time s |",
            "|---|---:|---:|---:|---:|---:|---:|---:|"]
    lines=["# How much plate rim should the hand cover?","",
           "![Dishwasher transfer](figures/rim.svg)","",
           "## F37i · assisted lower rack development","",
           "A 155 mm hand aiming 28 mm above the rim cleared the",
           "registered checks on every matched load and unload. This",
           "preserves the shorter fingers. Keep the 104 mm rear pad",
           "height for tool handles. The ideal overlap at this target is",
           "24 mm. The reference center uses the estimate after pulling",
           "the rack out. The motion does not adapt to the observed gap.","",
           "Each start uses a manual sleeve, V tray, one upright rigid disc",
           "and a closed door. The two disc sizes are 220 and 240 mm in",
           "diameter at 250 and 600 g. Each direction uses both seeds with",
           "two motor fits, both faces and M, E and A. M uses known state,",
           "E adds control and sensing errors and A uses the simulated",
           "observation path. The early single unload is a development",
           "case. The other three are regressions on seen inputs. These",
           "are placements and retrievals with an assisted setup. They",
           "cannot establish general dish handling in a new kitchen.","",
           "## Same twelve second unloads","",*header]
    for j,(name,h) in enumerate(ORDER):
        lines.append(table([r for r in controls if r["level"]==j],f"{name[-3:]} mm, aim {1000*h:.0f} mm"))
    lines+=["","Columns give the least gap, maximum slip, minimum fifth",
        "percentile retention ratio, maximum center estimation error,",
        "maximum full cycle duty ratio and longest motion. Each column",
        "can represent a different trial. Duty here is the original",
        "joint RMS screen. The [wrist constraints](wrist.md) are",
        "a separate hardware requirement.","",
        "The gap is a conservative lower bound over all sampled poses",
        "in the transfer. The verification script reconstructs witness",
        f"points and checks the upper bound. Worst uncertainty was {bound(rows,'uncertainty_um'):.3f} µm",
        f"over {sum(r['samples'] for r in rows):,} pose samples at 4 kHz.",
        "This does not bound motion between samples. The only failed",
        "trial in the table missed a 2 mm gap. No direct guide load",
        f"above {bound(rows,'guide_N'):.4f} N was recorded.","",
        "### Matched case 153 · sensed unload, full-width M6","",
        "| Attempt | Closest s | Gap mm | Correction x, y mm | Slip mm | Result |",
        "|---|---:|---:|---|---:|---|"]
    for r in sorted((r for r in rows if r["matched_case"]==153),key=lambda r:r["level"]):
        lines.append(f"| {r['id']} | {r['closest_s']:.5f} | {r['lower_mm']:.4f} | "
                     f"{r['correct_x_mm']:.3f}, {r['correct_y_mm']:.3f} | {r['slip_mm']:.4f} | {r['events'] or 'pass'} |")
    lines+=["","The 159 mm hand changed the plate correction before the",
        "pick. Its gain in the table includes prior rack interaction.",
        "Changing only the rim target preserved every x and y correction",
        "and center error to the precision recorded on all 48 pairs.","",
        "## Selected 155 mm, 28 mm setting","",*header]
    for operation in ("Load","Unload"):
        for mode in ("M","E","A"):
            z=[r for r in winner if r["task"]==operation and r["mode"]==mode]
            assert len(z)==8
            lines.append(table(z,operation+" "+mode))
    decline=max(changes,key=lambda r:r["delta_slip_mm"])
    lines+=["",f"All {len(changes)} gap changes were positive, {interval(changes,'delta_lower_mm')} mm.",
        f"Slip changed by {interval(changes,'delta_slip_mm')} mm. The largest increase",
        f"was case {decline['matched_case']}. Retention changed by {interval(changes,'delta_p05')}.",
        f"Total retries {sum(r['retries'] for r in winner)}, interventions {sum(r['interventions'] for r in winner)}.",
        "No guarantee extends to different pad compliance, a wet object",
        "with another profile, a changed wrist or an upper rack.",
        "Repeat with the candidate transmission and vary height error",
        "on a retained plastic disc before selecting the grasp.","",
        "[All 120 motions](rim.csv) · [72 differences](rim_pairs.csv).",
        "Rebuild with `python -m scripts.rim_report`. Source counts",
        "include other reach settings in the earlier pilot. Only its",
        "twelve 155 mm controls appear above.","",*sources(g)]
    (E/"rim.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
