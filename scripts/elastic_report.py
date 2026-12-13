"""F40e–k. Compare full load paths, motion convergence and solver repeats."""
import json
import numpy as np

from hardware.cad import backed_check,relief_check
from hardware.fea import audit
from robot.storage import Budget
from scripts.cloth_report import E,style,COLORS,plt,save,write_table

TABLES=("elastic","tab_change","tab_work","tab_order")
LABELS=("Original","Cut","Tab","Web","Both")


def trial(q):
    return q["drive_mm"]<=.10 and q["outer_norm_mm"]<.20


def shape_masses():
    d=json.loads(relief_check.SOURCE.with_name("stiffen.json").read_text())
    cut=-.00124*relief_check.check()["cut"]["removed_mm3"]
    return dict(original=0.,taper=cut,**{k:v["delta_old_g"] for k,v in d["cases"].items()})


def cases(main):
    for name,item in main.items():
        m=item["result"]
        for t in m["tests"]:
            yield dict(case=name,solid=m["key"],pitch_mm=m["mm"],nodes=m["n"],tets=m["elements"],
                       mesh_error=m["volume_error"],seat_mm2=m["seat_mm2"],drive_mm2=m["drive_mm2"],
                       working_negative_N=m["working_negative_N"],working_positive_N=m["working_positive_N"],
                       **{k:v for k,v in t.items() if not isinstance(v,list)},motion=trial(t),
                       seconds=item["cost"]["seconds"],peak_kib=item["cost"]["peak_kib"],
                       bytes=item["archive_bytes"])


def compare(a,b):
    fields=("drive_mm","outer_norm_mm")
    tests=np.array([abs(b[k]-a[k]) for k in fields])
    ratios=tests/np.array([b[k] for k in fields])
    return dict(absolute_mm=max(tests),relative=max(ratios),
                change=max(tests)<=.025 and max(ratios)<=.10,
                motion=trial(a) and trial(b),modulus_MPa=max(a["modulus_MPa"],b["modulus_MPa"]))


def differences(main):
    mass=shape_masses()
    for shape in audit.SHAPES:
        samples=[x["result"] for x in main.values() if x["result"]["key"]==shape]
        samples.sort(key=lambda m:-m["mm"])
        for prior,latest in zip(samples,samples[1:]):
            for a,b in zip(prior["tests"],latest["tests"],strict=True):
                assert (a["restraint"],a["load"])==(b["restraint"],b["load"])
                yield dict(shape=shape,old_mm=prior["mm"],new_mm=latest["mm"],support=a["restraint"],
                           load=a["load"],added_g=round(mass[shape],7),**compare(a,b))


def work(main):
    for name,item in main.items():
        for key in audit.SUPPORT:
            entry=item["contributions"][key]
            target=next(a["drive_mm"] for a in item["result"]["tests"]
                        if a["restraint"]==key and a["load"]=="working")
            assert abs(sum(entry["drive_um"])*.001-target)<.001
            for band,u,f in zip(audit.BANDS,entry["drive_um"],entry["energy_pct"],strict=True):
                yield dict(case=name,support=key,band=band,drive_um=u,energy_pct=f)


def repeats(main,paired):
    for name,q in paired.items():
        prior=main[name]
        a,b=prior["cost"],q["cost"]
        yield dict(case=name,direct_s=a["seconds"],ordered_s=b["seconds"],ratio=a["seconds"]/b["seconds"],
                   direct_peak_kib=a["peak_kib"],ordered_peak_kib=b["peak_kib"],
                   direct_bytes=prior["archive_bytes"],ordered_bytes=q["archive_bytes"],
                   max_difference_mm=q["result"]["baseline"]["max_delta_mm"])


def results(local=False):
    main,paired=audit.check(local=local)
    return list(cases(main)),list(differences(main)),list(work(main)),list(repeats(main,paired))


def summary(tables):
    rows,change,_,_=tables
    for k,name in zip(audit.SHAPES,LABELS,strict=True):
        final=[t for t in change if t["shape"]==k and t["new_mm"]==.58]
        worst=[t for t in rows if t["solid"]==k and t["pitch_mm"]==.58]
        assert len(worst)==len(final)==6
        yield dict(key=k,name=name,grams=final[0]["added_g"],stable=all(t["change"] for t in final),
                   margin=min(t["inward_margin_mm"] for t in worst),stroke=max(t["stroke_mm"] for t in worst),
                   drive=max(t["drive_mm"] for t in worst),motion=all(t["motion"] for t in final),
                   modulus=max(t["modulus_MPa"] for t in final),rel=max(t["relative"] for t in final),
                   absolute=max(t["absolute_mm"] for t in final))


def selection(items):
    pool=[t for t in items if t["key"] in audit.NEW and t["stable"] and t["motion"] and t["grams"]<10.]
    return min(pool,key=lambda t:t["grams"])["key"] if pool else None


def plot(tables):
    rows,_,shares,_=tables
    style()
    fig,axs=plt.subplots(2,2,figsize=(11.8,7.6))
    fig.subplots_adjust(left=.085,right=.97,top=.815,bottom=.105,wspace=.25,hspace=.55)
    fig.suptitle("How much of the jaw motion reaches the shoe?",x=.045,y=.987,ha="left",
                 weight="bold",fontsize=18)
    fig.text(.045,.916,"36 N  /  155 mm load line  /  2 GPa estimate  /  two restraint assumptions",fontsize=11)
    colors=[COLORS[i] for i in (4,1,0,3,2)]
    for j,key in enumerate(audit.SUPPORT):
        ax=axs[0,j]
        ax.set_title(("A   Full bearing land","B   Near the four screws")[j],loc="left",pad=10)
        ax.grid(axis="y",alpha=.18)
        ax.axhline(.10,ls="--",lw=1.,c="#344556")
        ax.set(xlim=(2.08,.5),ylim=(.018,.119),ylabel="Drive displacement (mm)",xlabel="Nominal mesh pitch (mm)")
        for k,name,color in zip(audit.SHAPES,LABELS,colors,strict=True):
            a=[t for t in rows if t["solid"]==k and t["restraint"]==key and t["load"]=="working"]
            ax.plot([t["pitch_mm"] for t in a],[t["drive_mm"] for t in a],c=color,marker="o",
                    markersize=4,lw=2 if k=="tab" else 1.3,label=name)
        ax.text(2.04,.103,"0.10 mm screen",fontsize=9)
    fig.legend(*axs[0,0].get_legend_handles_labels(),ncol=5,loc="upper left",bbox_to_anchor=(.039,.907),
               frameon=False,columnspacing=2.)
    ax=axs[1,0]
    ax.set_title("C   Contributions to drive travel near screws",loc="left",pad=10)
    base=np.zeros(5)
    for i,band in enumerate(audit.BANDS):
        x=np.array([t["drive_um"] for t in shares if t["case"].endswith("0580") and t["band"]==band
                    and t["support"]=="holes"])
        ax.barh(LABELS,x,left=base,color=COLORS[i],height=.64,label=band.title())
        base+=x
    ax.set(xlabel="Signed contribution (µm)",xlim=(0,115))
    ax.legend(loc="upper center",ncol=4,fontsize=8.5,frameon=False,bbox_to_anchor=(.48,-.19))
    ax.invert_yaxis()
    ax=axs[1,1]
    ax.set_title("D   Travel between drive and shoe",loc="left",pad=10)
    for i,k in enumerate(audit.SHAPES):
        r=[t["stroke_mm"] for t in rows if t["solid"]==k and t["pitch_mm"]==.58 and t["load"]=="working"]
        ax.plot(r,[i,i],color="#a5b0ba",zorder=1)
        for j,v in enumerate(r):
            ax.scatter(v,i,marker=("o","s")[j],s=45,color=COLORS[j],zorder=2,
                       label=("Land","Screws")[j] if i==0 else None)
    ax.set(yticks=range(5),yticklabels=LABELS,xlim=(.0,.94),ylim=(4.55,-.55),xlabel="Work divided by load (mm)")
    ax.legend(loc="upper center",ncol=2,fontsize=9,frameon=False,bbox_to_anchor=(.51,-.19))
    save(fig,"elastic")

def report(tables):
    rows,change,shares,pairs=tables
    items=list(summary(tables))
    chosen=selection(items)
    assert chosen=="tab"
    d=backed_check.check()
    relief=relief_check.check()
    assert min(e["mm"] for q in d["poses"] for e in q["inward"])==.20
    cut=relief["cut"]
    def percent(v):
        return f"{v:.2%}"
    def active(shape):
        return next(a for a in rows if a["solid"]==shape and a["pitch_mm"]==.58 and
                    a["restraint"]=="holes" and a["load"]=="working")
    a=active(chosen)
    t=active("taper")
    tab=[e for e in rows if e["solid"]==chosen and e["restraint"]=="holes" and e["load"]=="working"]
    sample=[e for e in shares if e["case"]=="taper-0580" and e["support"]=="holes"]
    output=[
        "# Which part of the 155 mm hand needs more stock?","",
        "F40e–k · Unpowered CAD and finite elements. Development only.","",
        "Keep the cover cut and add a 0.35 mm layer to the inside of the tab.",
        "The cut alone misses one slide count of drive compliance. The extra",
        "stock brings it below 0.10 mm at both modeled restraints. It clears",
        "the bearing block by only 0.35 mm. Verify that dimension on a loose",
        "part first. A remote load still produces considerable shoe motion.",
        "Keep the web alternatives for the grip comparison.","",
        "![Motion under the 36 N screening load](figures/elastic.svg)","",
        "## The interference and the fix","",
        f"The old tab collides with each new blank by {relief['prior_interference_mm3'][0]:.0f} mm³.",
        f"Relieving {cut['removed_mm3']:.1f} mm³ leaves {cut['rack_margin_mm']:.2f} mm to the rack and",
        f"{cut['block_margin_mm']:.2f} mm to the block in the cut check. The selected buildup stays",
        "inside the outside envelope. At the nine checked poses, each with",
        f"{d['poses'][0]['pairs']:,} solid pairs, no interference above 0.001 mm³ was found.",
        "Both covers have 0.40 mm nominal separation and 0.20 mm at the",
        "inward tolerance. Each added land leaves 0.35 mm to the block,",
        "0.50 mm to the rack and 5.85 mm to the rail. These are static",
        "positions. Intermediate motion and tolerance stacks are unverified.","",
        "## Screening the load paths","",
        "The 0.58 mm results below use the worst of six cases per part.",
        "The margin subtracts the maximum **norm** in the covered band",
        "from the 0.20 mm gap. The modulus lower bound and displacement",
        "changes use both 0.64 and 0.58 mm meshes. Changes compare drive",
        "and covered band separately against the finer result. The stroke",
        "is external work divided by 36 N. It includes remote shoe movement.",
        "The original remains a control because it interferes.","",
        "| Solid | Δ g / slide | Drive mm | Margin mm | Stroke mm | Min GPa¹ | Δ mm | Δ relative | Motion and mesh |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---|"]
    for e in items:
        verdict="Pass" if e["stable"] and e["motion"] else "Miss"
        output.append(f"| {e['name']} | {e['grams']:+.3f} | {e['drive']:.5f} | {e['margin']:.5f} | "
                      f"{e['stroke']:.5f} | {e['modulus']*.001:.4f} | {e['absolute']:.5f} | "
                      f"{percent(e['rel'])} | {verdict} |")
    output+=["","¹ Linear scale at unchanged geometry and Poisson ratio. For a strictly",
             "positive remaining margin, the limiting modulus must be exceeded.",
             "Both tab and web include the cut. Both together is the heaviest option.",
             "Only the selected reinforcement has the complete assembly check.","",
             "The final pair passes the 0.025 mm and 10% displacement tests in",
             f"{sum(t['change'] for t in change if t['new_mm']==.58)} of 30 comparisons. A coarse pair can mislead. The local",
             "support mask depends on the actual mesh nodes. On the tab the",
             f"finest two local masks contain {tab[-2]['n_fixed']} and {tab[-1]['n_fixed']} nodes, respectively.",
             "This is a change test, with no estimate of error at zero mesh pitch.","",
             "## Where the movement occurs","",
             "Under the 155 mm load with local fastener restraints, the cut",
             f"moves the drive {1000*t['drive_mm']:.2f} µm. Applying a drive-only virtual load gives",
             f"{sample[0]['drive_um']:.2f}, {sample[1]['drive_um']:.2f}, {sample[2]['drive_um']:.2f} and {sample[3]['drive_um']:.2f} µm from rack, bridge, web and stem.",
             f"These regions carry {', '.join(format(z['energy_pct'],'.1f')+'%' for z in sample)} of working strain energy.",
             "Regions are X bands, so added web material beyond 121.4 mm counts",
             "in the stem band. This diagnostic motivated changing both surfaces.","",
             f"For the selected tab, drive movement of {a['drive_mm']:.5f} mm accompanies an",
             f"equivalent {a['equiv_mm']:.5f} mm at the extended load. The actual seat patch",
             f"moves {a['shoe_mm']:.5f} mm in the weighted mean. The extrapolation requires",
             f"{a['working_positive_N']:.1f} and {a['working_negative_N']:.1f} N signed nodal totals on the patch to impose the",
             "moment. A joint would have to transmit tension. Screw preload, slip,",
             "contact opening and a flexible pad could change this result substantially.",
             "The two restraint assumptions do not bound those effects.","",
             f"The selected peak stress rises from {tab[-2]['von_mises_MPa']:.1f} to {a['von_mises_MPa']:.1f} MPa over the",
             f"final pair for this load. Volume-weighted p99 is {a['vm99_MPa']:.2f} MPa overall and",
             f"{a['neck99_MPa']:.2f} MPa in the neck. Largest strain component reaches",
             f"{percent(a['max_strain_component'])}. Singular clamps and the small-strain assumption limit",
             "interpretation. No material strength, durability or wet rating follows.","",
             "## Numerical checks and resource cost","",
             f"{len(rows)} load cases on 24 primary meshes plus 24 checks on four",
             f"reordered meshes. Worst primary balance errors are {max(r['unbalanced_N'] for r in rows):.2g} N,",
             f"{max(r['unbalanced_Nmm'] for r in rows):.2g} N mm and {max(r['energy_error'] for r in rows):.2g} relative work error.",
             "The reordered direct solve uses nested dissection. Each repeat has",
             "the same geometry, force and support hashes. Timings include concurrent",
             "jobs and show one slower repeat. One interrupted 0.58 mm original",
             "solve was resumed from the same inputs. Times cover completed solves.","",
             "| Case | Direct s | Ordered s | Direct MiB | Ordered MiB | Max Δ mm |",
             "|---|---:|---:|---:|---:|---:|"]
    for row in pairs:
        output.append(f"| {row['case']} | {row['direct_s']:.2f} | {row['ordered_s']:.2f} | "
                      f"{row['direct_peak_kib']/1024:.0f} | {row['ordered_peak_kib']/1024:.0f} | "
                      f"{row['max_difference_mm']:.2g} |")
    archives=sum(r["bytes"] for r in rows if r["load"]=="working" and r["restraint"]=="holes")
    archives+=sum(t["ordered_bytes"] for t in pairs)
    output+=["",f"Local compressed meshes and fields for these comparisons total {archives/2**20:.1f} MiB.",
             "[Load cases](elastic.csv) · [Adjacent meshes](tab_change.csv) · [Work](tab_work.csv) ·",
             "[Solver repeats](tab_order.csv) · [Compact fields summary](../hardware/fea/results.json) ·",
             "[Assembly checks](../hardware/cad/backed.json) · [Rebuild and bench plan](../hardware/fea/README.md)",""]
    return "\n".join(output)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        tables=results()
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        (E/"elastic.md").write_text(report(tables))
        plot(tables)
