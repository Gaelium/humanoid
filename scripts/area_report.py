"""F38s. Load sharing across wet plate contacts with the same fixed end."""
import numpy as np
from robot.storage import Budget
from scripts.common_nose import results,choose,SHAPES,CHOSEN,heel_report
from scripts.pad_mass import check
from scripts.drive_sample import high,low
from scripts.cloth_report import groups,style,E,save,write_table,plt,COLORS,sources

INPUTS="earlyrack nosearea"


def masses():
    return [dict(face=s,**check(*pair)) for s,pair in zip(SHAPES,((14,104),(14,44),(8.5,44),(14,64),(14,80)),strict=True)]


def plot(g):
    z=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.05,7.9))
    fig.subplots_adjust(left=.086,right=.976,top=.819,bottom=.114,hspace=.455,wspace=.219)
    fig.text(.035,.932,"A wider tip carries the load at the curved plate rim",weight="bold",fontsize=16.5)
    fig.text(.035,.872,"Assisted wet transfer    /    four loads and four unloads    /    projection × width in mm    /    paired 4 and 8 kHz commands",fontsize=10.,color="#455d6b")
    charts=(("slip_mm","A    Peak drift","Drift (mm)",8.),
            ("delta_mm","B    Difference between integration rates","Absolute change (mm)",1.),
            ("abs_path_mm","C    Load-weighted tangential path to peak","Travel (mm)",None),
            ("end_peak_share","D    Contact beyond the heel at peak","Share of normal force (%)",None))
    for ax,(key,title,axis,bound) in zip(axes.flat,charts,strict=True):
        ax.set_title(title,loc="left",fontsize=10.7)
        for i,label in enumerate(SHAPES):
            w=[r for r in z if r["face"]==label]
            for j,(u,v) in enumerate(zip(w[::2],w[1::2],strict=True)):
                x=i+.092*(j-3.5)
                if key=="delta_mm":
                    value=abs(u[key])
                    ax.scatter(x,value,s=22,c="#aa4539" if value>1. else "#376581",marker="o" if u["task"]=="Load" else "s")
                else:
                    heights=np.array([u[key],v[key]])*(100. if key=="end_peak_share" else 1.)
                    ax.plot([x-.012,x+.012],heights,lw=.83,color="#869ca2",zorder=1)
                    for k,val in enumerate(heights):
                        ax.scatter(x+.024*(k-.5),val,c=COLORS[k],marker="oD"[k],s=18,zorder=2,label=f"{(4,8)[k]} kHz" if not (i+j) else None)
        if bound:
            ax.axhline(bound,lw=.9,color="#ac4938",ls="--")
        ax.axvspan(2.54,3.46,color="#e2f1ec",zorder=0)
        ax.set(xticks=range(len(SHAPES)),xticklabels=SHAPES,ylabel=axis,xlim=(-.52,4.52))
        ax.tick_params(axis="x",labelsize=8.8)
    axes[0,0].legend(frameon=False,loc="upper right",fontsize=8.8)
    fig.text(.086,.02,"Shading marks the selected 64 mm tip. In B, circles load and squares unload. For the full face, D counts the cylindrical end only.",fontsize=9.,color="#455d6b")
    save(fig,"nosearea")


def report(g):
    z=results(g)
    assert choose(z)==CHOSEN
    selected=[r for r in z if r["face"]=="14 × 64"]
    assert all(r["end_losses"]==r["absent"]==0 for r in z)
    assert all(r["end_active"]==r["carry_samples"] for r in selected)
    lines=["# F38s · transfer a wet plate through the same guide","",
        "![Matched widths](figures/nosearea.svg)","",
        "Advance the 14 × 64 mm end to the other chores. At the same",
        "28 mm offset the tip now reaches 4 mm below the nominal plate",
        "tangent. The original 44 mm end stopped 6 mm short. Across",
        "the eight paired M routes, the worst wet drift falls from",
        "10.919 to 0.668 mm. Test the same hardware with cloth and tools",
        "before choosing it for fabrication.","",
        "## Motion and contact","",
        "Each shape uses two motors, two dish starts, both directions",
        "and two integration rates. Require original success, drive",
        "limits, 2 mm guide clearance, 8 mm drift and at most 1 mm",
        "change across the two rates. The full and 14 × 44 controls",
        "come from [the initial transfers](early.md). The new trials",
        "add 48 motions and preserve 39 interrupted attempts. No new",
        "scene, sensing or autonomy claim.","",
        *heel_report.table(z,SHAPES),"",
        "The 8.5 mm projection passes all 16 single runs. On route 110,",
        "cases 0 and 24 differ by 2.343 mm. This rules it out under the",
        "same agreement requirement as [the 10 and 12 mm tips](heelspan.md).",
        "Both wider 14 mm tips pass all pairs. Advance the narrower one.",
        "The full pad remains an eligible control.","",
        "| Pad | Max load drift (mm) | Max unload drift (mm) | Peak-path max (mm) | Tangential Z at peak (mm) | End active / samples | Impulse share |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for name in SHAPES:
        w=[r for r in z if r["face"]==name]
        u,v=(max(r["slip_mm"] for r in w if r["task"]==k) for k in ("Load","Unload"))
        lines.append(f'| {name} | {u:.3f} | {v:.3f} | {high(w,"abs_path_mm"):.3f} | '
            f'{low(w,"tangent_z_mm"):.3f} to {high(w,"tangent_z_mm"):.3f} | '
            f'{sum(r["end_active"] for r in w)} / {sum(r["carry_samples"] for r in w)} | '
            f'{low(w,"end_impulse_share"):.1%}–{high(w,"end_impulse_share"):.1%} |')
    lines+=["","Tangential path integrates the load-weighted magnitude of",
        "relative tangential velocity up to peak drift. Z is the signed",
        "integral along the local vertical. End share counts the short",
        "strip and round cylinder across both jaws. On the full face",
        "it counts the cylinder only. No sampled end drops below the",
        "0.05 N threshold after becoming active. Neither 44 mm end",
        "became active. The 100 ms contact samples cannot exclude",
        "shorter losses. The impulse sums use the finer observer.",
        f'For the 64 mm tip the maximum spring load is {high(selected,"spring_N"):.3f} N,',
        f'only {36.-high(selected,"spring_N"):.3f} N below the modeled limit.',"",
        "## Does 65 g fit the envelope?","",
        "Use the exact half-cylinder and boxes, counting no overlap.",
        "Assume a 1 mm covering on both long faces and the R8 arc,",
        "leaving the axial ends and step edges bare. Assume 4 g per",
        "finger at −14 mm for mounting. For an illustrative mass",
        "check use [Smooth-Sil 940](https://www.smooth-on.com/products/smooth-sil-940/)",
        "at 1.18 g/cm³ and [PolyLite PETG](https://wiki.polymaker.com/polymaker-products/more-about-our-products/documents/technical-data-sheets/petg-pet/polylite-tm-petg)",
        "at 1.25 g/cm³. Manufacturer data consulted 2026-12-13.",
        "No adhesion, friction, compliance or food-contact claim.","",
        "| End | Flat side (mm²) | Envelope (cm³) | Wrap (g) | PETG (g) | Solid fraction | Center shift (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for d in masses():
        lines.append(f'| {d["face"]} | {d["flat_face_mm2"]:.0f} | {d["exterior_cc"]:.2f} | '
            f'{d["silicone_g"]:.2f} | {d["polymer_g"]:.2f} | {d["solid_fraction"]:.1%} | {d["shift_mm"]:.3f} |')
    lines+=["","Solid fraction includes external walls, ribs and fastener",
        "bosses. Slicer infill alone cannot set it. Flat side is the",
        "available planar face before curvature, not realized contact.",
        "Full uses a bookkeeping split at 14 mm without a physical",
        "seam. Negative shift means toward the palm compared with the",
        "uniform-density model used above. Retest this shift and the",
        "mass distribution. Verify actual force, slip, compression,",
        "wear, fastener retention and cleaning before any load trial.","",
        "[Motion data](nosearea.csv) · [Mass assumptions](nosemass.csv) ·",
        "[Geometry](../scripts/pad_mass.py) · [Tests](../tests/test_pad_mass.py).",
        "Rebuild with `python -m scripts.area_report`.","",
        *sources({"nosearea":g["nosearea"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"nosearea.csv",results(g))
        write_table(E/"nosemass.csv",masses())
        style()
        plot(g)
        (E/"nosearea.md").write_text(report(g))
