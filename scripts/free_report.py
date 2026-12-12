"""Bare-table acquisition, transport and final state, including failed releases."""
import json

import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,save,write_table,perf,device_report,E,style,plt,COLORS
from scripts.fold_views import compare

INPUTS="barehalf barecpu barefeed barefilm"


def promote(r):
    m=r["metrics"]
    return not r["events"] and m["useful_alignment"] and m["descent_m_s"]<=.12 and m["pair_speed_m_s"]<=.04


def values(r):
    c,m=r["initial"],r["metrics"]
    fields=("fold_mm p90_mm stationary_mm hem_mm across above projection raster useful_alignment "
            "mass_fraction first_all_s last_touch_s end_force_N retreat_mm ridge_mm edge_strain "
            "end_speed95_m_s peak_jaw_N peak_down_N peak_torque_Nm pressure_kPa finger_gap_mm "
            "jaw_indent_mm travel_mm pair_speed_m_s descent_m_s direct_plane_N closest_mm lift_drive_N")
    return dict(id=r["id"],outcome=r["outcome"],flags=" ".join(r["events"]),device=c["device"],
                method=c["gripper"],length_mm=1000*c["size"][0],inset_mm=c["inset"]*1000,
                feed_mm=1000*c.get("feed",0.),opening_mm=1000*c.get("release_gap",.048),
                height_mm=1000*c.get("release_height",.018),short_mm=-1000*c.get("exit_offset",0.),
                lower_hold_mm=min(m["hold_min_mm"]),worst_hold=min(m["hold_fraction"]),
                worst_transport=min(m["carry_fraction"]),gap_ms=max(m["longest_gap_ms"]),
                drift_mm=max(m["tracking_mm"]),transport_mm=max(m["carry_motion_mm"]),
                stricter=promote(r),**{k:m.get(k) for k in fields.split()},**perf(r))


def plot(stem,g):
    from matplotlib.patches import Circle
    fig,ax=plt.subplots(2,2,figsize=(12.,8),height_ratios=[1.,1.])
    fig.subplots_adjust(left=.07,right=.974,bottom=.12,top=.84,wspace=.22,hspace=.48)
    fig.text(.035,.938,"Two empty hands, one free edge",weight="bold",fontsize=19)
    fig.text(.035,.889,"Guided simulation   /   240 × 320 mm sheet   /   identical 18 mm locked rollers   /   10 mm material pitch")
    for i,label in enumerate(("Lift vertically","Lift and feed 56 mm")):
        r=g["barefeed"][i]
        m=r["metrics"]
        trace=np.asarray(m["curve"])
        far=np.asarray(m["far_curve"])
        a=ax[0,i]
        a.plot(trace[:,0],trace[:,3],lw=2.1,label="Moved end",color=COLORS[0])
        a.plot(far[:,0],far[:,1],lw=2.1,label="Far end",color=COLORS[1])
        a.plot(trace[:,0],trace[:,1],lw=1.25,label="Palm",color=COLORS[2],ls="--")
        a.axvspan(7.56,8.86,color="#f2ede2",zorder=-3)
        a.set(title=f"{label}    ·    {m['fold_mm']:.1f} mm median error",xlim=(0,11),ylim=(-150,200),
              ylabel="Position along table (mm)",xlabel="Time (s)")
        a.legend(frameon=False,ncols=3,fontsize=8,loc="lower right")
        a.grid(axis="y",alpha=.2)
        b=ax[1,i]
        for j,idx in enumerate((4,6,8)):
            section=m["sections"][idx]
            points=np.asarray(section["material_mm"])
            x,z=points[:,0],points[:,2]
            shade=COLORS[j+2]
            b.plot(x,z,lw=1.65,color=shade,label=("%.2f s"%section["t"]))
            b.scatter(x[0],z[0],color=shade,s=36,zorder=5)
            if not j:
                for p in section["tips_mm"]:
                    b.add_patch(Circle((p[0],p[2]),9,color="#7588a1",alpha=.35,lw=0.))
        b.axhline(0,lw=1,c="#7b756d")
        b.set(title="Material under one hand",xlim=(-75,195),ylim=(-4,55),
              xlabel="Position along table (mm)",ylabel="Height (mm)")
        b.legend(frameon=False,ncols=3,loc="upper left",fontsize=8)
    fig.text(.03,.027,"Shading marks opening. Lower panels use different x and z scales. Dots mark the free end. Tip profiles show the 7.40 s pose.",fontsize=9)
    save(fig,stem)


def report(g):
    film=json.loads((E/"barefilm.json").read_text())
    edge=json.loads((E/"edgefilm.json").read_text())
    a,b=g["barehalf"],g["barefeed"]
    f=b[1]["metrics"]
    d=a[5]["metrics"]
    r=b[9]["metrics"]
    assert not any(promote(x) for x in a+b)
    assert [x["case"] for x in a if not x["events"]]==[]
    assert [x["case"] for x in b if not x["events"]]==[1]
    names=["Vertical lift","Feed during lift","Also release at 14 mm","Also land 24 mm short"]
    out=["# Two empty hands to a free half-fold","",
         "**F24a–b • Known geometry, finite guided fingers, dry level plane.**",
         "Of 12 original and 16 follow-up settings, one passed the basic",
         "screen. None also met the alignment and loaded speed targets.",
         "These are selected development comparisons. A hit rate across",
         "different designs has no reliability interpretation.","",
         "![Measured near and far end positions and under-hand sections](figures/free.svg)","",
         "## How the stationary side moved","",
         "Both empty hands approach a flat, unmarked rectangle at the same time.",
         "The first comparison spans 240 × 320 and 360 × 480 mm.",
         "There is no constraint on the far edge. At 1 mm inset and no inward",
         "feed, the locked cylinders displaced the far half a median",
         f"{a[1]['metrics']['stationary_mm']:.1f} and {a[7]['metrics']['stationary_mm']:.1f} mm, respectively.",
         "The larger sheet also missed the basic fold and ordering gates.",
         f"At 32 mm inset, the smaller sheet with driven rollers looked aligned",
         f"from above ({d['fold_mm']:.1f} mm median). Both hands still held fabric.",
         f"Mean lifted edge height was {d['near_edge_mm'][2]:.1f} mm at the end, with",
         f"{d['end_force_N']:.3f} N peak remaining contact in the last half second.",
         "Projected coverage was only %.1f%%. Count it as trapped."%(d["projection"]*100),"",
         "## Lift and release on the smaller sheet","",
         "Each group starts from the same flush edge. Change one motion per",
         "row. Feed 56 mm toward the other end during the 68 mm lift,",
         "then narrow the final opening from 48 to 14 mm, then shorten",
         "the landing. Errors, drift and gap are in mm. Speed is the actual",
         "peak relative to the center of each closing pair in mm/s.",
         "All rows including numerical failures are shown. Use the measurement",
         "file for contact loads, dwell, carry, slip and retreat.","",
         "| Tip | Change | Median | p90 | Far drift | Across | Above | Speed | Flags |",
         "|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for i,x in enumerate(b):
        m=x["metrics"]
        out.append(f'| {x["initial"]["gripper"]} | {names[i%4]} | {m["fold_mm"]:.2f} | {m["p90_mm"]:.2f} | '
                   f'{m["stationary_mm"]:.2f} | {m["across"]:.1%} | {m["above"]:.1%} | '
                   f'{1000*m["pair_speed_m_s"]:.1f} | {" · ".join(x["events"]) or "Basic pass"} |')
    out+=["",
          f"The locked 18 mm cylinder pass had {max(f['tracking_mm']):.3f} mm",
          "initial material patch motion against a 12 mm limit. The numerical",
          "margin is too small for a physical tolerance claim. Its",
          f"commanded peak closing rate was {1000*f['reference']['closure_m_s']:.2f} mm/s per jaw",
          f"and the actual peak was {1000*f['pair_speed_m_s']:.2f} against a 40 mm/s target.",
          "No row met both the 15/30/15 mm useful alignment and speed gates",
          "with a basic pass. A small projection error alone is insufficient.",
          "The apparent 5.7 mm result with flex tips includes penetration and slide.","",
          "The 104 mm wide R8 nose held its initial patch within 0.1 mm",
          "in the inward-feed trial with full opening. Under the near hand,",
          f"the edge rose from {r['sections'][6]['material_mm'][0][2]:.1f} mm to",
          f"{r['sections'][7]['material_mm'][0][2]:.1f} mm after nominal release.",
          f"The last contact occurred at {r['last_touch_s']:.2f} s, well after retraction",
          "began at 8.86 s. The hem moved past its target. Test reflected",
          "inertia, damping and a withdrawing palm that holds one jaw",
          "near its placement point during opening.","",
          "## CPU comparison and repeated recordings",""]
    cpu=g["barecpu"][0]
    gpu=a[0]
    for x in (cpu,gpu):
        p=x["performance"]
        m=x["metrics"]
        out.append(f"- {x['id']} on {x['initial']['device']} ran {m['duration_s']:.2f} s in "
                   f"{p['wall_s']:.2f} s plus {p['setup_s']:.2f} s setup. "
                   f"{p['steps_s']:.1f} steps/s, peak jaw speed {1000*m['pair_speed_m_s']:.3f} mm/s, "
                   f"minimum transport contact {min(m['carry_fraction']):.2%}, "
                   f"projection {m['projection']:.3%}, fold median {m['fold_mm']:.3f} mm, "
                   f"p90 {m['p90_mm']:.3f} mm. {' · '.join(x['events'])}.")
    delta=compare(cpu,gpu)
    out+=["",f"Matched 48 kHz broad-pad control. The GPU stepped "
          f"{gpu['performance']['steps_s']/cpu['performance']['steps_s']:.1f}× faster.",
          f"Fold median differed by {delta['fold_mm']:.5f} mm.",
          "The contact artifact on both devices prevents a mechanical conclusion.","",
          "Original real-time recordings from separate repeat attempts. Both",
          "the guide and the cloth continue to integrate during acquisition,",
          "transfer, opening, withdrawal and settling. The closer view follows",
          "one hand. Compare the [manifests](barefilm.json) before substituting footage.","",
          "| Repeat | Source | Same flags | Δ median mm | Δ area pp | Within all bounds |",
          "|---|---|---|---:|---:|---|"]
    for x in film:
        out.append(f"| {x['id']} | {x['repeat_of']} | {x['same_flags']} | "
                   f"{x['fold_mm']:.3f} | {x['projection_pp']:.3f} | {x['within']} |")
    out+=["",f"For the separate [Newton edge repeats](edgefilm.json), "
          f"{sum(x['same_flags'] for x in edge)}/6 event lists agreed.",
          f"{sum(x['within'] for x in edge)}/6 passed the numerical repeat screen. "
          f"The fixed cylinder's slide changed by {edge[0]['slide_mm']:.2f} mm.",
          f"The mixed drive's strain peak changed by {edge[2]['strain_pp']:.2f} percentage points.",
          "Keep the individual recordings and measurements separate.","",
          "## Scope and replay","",
          "Constant wrist attitude and ideal palm translation. The arm inverse",
          "and speed checks exclude some infeasible requests. They omit",
          "coupled link deflection, collision and base motion. The sheet uses",
          "10 mm triangles, 5 mm pressure sampling, assumed friction and bending,",
          "and a free edge in a known pose. A flat start cannot establish spreading",
          "or stacked handling. The two pressure faces also need a bench test.",
          "See [grip comparisons](grip.md) and [protocol](../paper/experiments.md).","",
          "Use the replay command in each source record in the [pinned environment](../accelerated/README.md).",
          "Rebuild this file, [full measurements](free.csv) and figure with",
          "`python -m scripts.free_report`.",""]
    return "\n".join(out+device_report(a+b+g["barefilm"])+sources(g))+"\n"


def main():
    g=groups(INPUTS+" edgefilm")
    style()
    plot("free",g)
    write_table(E/"free.csv",[values(r) for name in INPUTS.split() for r in g[name]])
    (E/"free.md").write_text(report(g))


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        main()
