"""Contact, grip and speed on a continuous surface, deterministic coupled comparisons."""
import json
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import groups,sources,save,write_table,perf,device_report,E,style,plt,NUMERICAL
from scripts.grasp_trials import CONFIGURATIONS
from scripts.inspect_grips import difference

INPUTS="pinchgrid pinchedge pinchfilm catchgrid catchcpu catchtight catchrepeat singulate"
TITLE=("Rigid flat","Compliant flat","Narrow pinch","Taper","Locked roller","Powered roller","Taper + roller","Taper + pinch")


def within(r):
    m=r["metrics"]
    return m["jaw_m_s"]<=.040 and m["descent_m_s"]<=.120 and m["peak_jaw_N"]<36.


def cell(r):
    if NUMERICAL.intersection(r["events"]):
        return "Invalid"
    if "lift" in r["events"]:
        return "Miss"
    if r["events"]==["slide"]:
        return "Moved"
    if r["events"]:
        return "Other"
    return "Pass" if within(r) else "Speed"


def columns(g):
    return [g["pinchgrid"],g["pinchedge"][:8],g["catchtight"][:8],g["catchtight"][8:],
            g["singulate"][:8],g["singulate"][8:]]


def figure(g):
    from matplotlib.patches import Rectangle
    cols=columns(g)
    assert all(tuple(r["initial"]["gripper"] for r in rows)==CONFIGURATIONS for rows in cols)
    colors=dict(Invalid="#dbb6c8",Miss="#e3e9ec",Moved="#f6c98a",Pass="#1b716c",Speed="#a0d4cc")
    fig,(a,b)=plt.subplots(1,2,figsize=(12.5,6.5),gridspec_kw=dict(width_ratios=[1.6,1]))
    fig.subplots_adjust(left=.118,right=.97,top=.76,bottom=.25,wspace=.24)
    fig.text(.024,.941,"Picking up unmarked cloth on a continuous table",size=18,weight="bold")
    fig.text(.024,.88,"Guided contact simulation    /    240 × 180 mm free pieces    /    10 mm material pitch    /    5.6 s each",size=11)
    for j,col in enumerate(cols):
        for i,r in enumerate(col):
            k=cell(r)
            a.add_patch(Rectangle((j-.48,i-.47),.96,.94,color=colors[k],lw=0))
            a.text(j,i,k,color="white" if k=="Pass" else "#102a35",ha="center",va="center",fontsize=10)
    for j,label in enumerate(("Newton VBD","Shell","Shell, two layers")):
        a.text(j*2+.5,-.94,label,weight="bold",ha="center")
    a.set(xticks=range(6),xticklabels=["Interior","Edge"]*3,yticks=range(8),yticklabels=TITLE,
          xlim=(-.5,5.5),ylim=(7.5,-.55))
    a.tick_params(length=0,pad=6)
    for spine in a.spines.values():
        spine.set_visible(False)
    for j in (1.5,3.5):
        a.axvline(j,c="#344d5a",lw=.7)
    for i in (0,1,4,5):
        r=g["singulate"][9 if i==1 else i]
        trace=np.asarray(r["metrics"]["curve"])
        b.plot(trace[:,0],trace[:,1],lw=1.9,label=TITLE[i]+(" · edge" if i==1 else ""))
    b.axvspan(3.05,3.35,color="#e4e9eb",zorder=-3)
    b.axhline(40,color="#7a4751",lw=1,ls="--")
    b.set(title="Two layers   /   sustained lift",xlabel="Time (s)",ylabel="Top rise (mm)",ylim=(-4,127),xlim=(0,5.6))
    b.grid(axis="y",alpha=.18)
    b.legend(ncol=2,loc="upper center",bbox_to_anchor=(.48,-.18),frameon=False,fontsize=8.4)
    fig.text(.022,.127,"Miss    Insufficient lift       Moved    Patch drift over 12 mm",fontsize=9.7)
    fig.text(.022,.087,"Invalid    Numerical fault       Speed    Grip passed, jaw over 40 mm/s",fontsize=9.7)
    fig.text(.022,.047,"Pass    Grip and speed screen only       Shaded interval    Hold",fontsize=9.7)
    save(fig,"grip")


def row(r):
    c,m=r["initial"],r["metrics"]
    fields=("held_fraction hold_min_mm mass_fraction slide_mm patch_size peak_mm peak_jaw_N "
            "peak_down_N peak_torque_Nm roller_Nm roller_rad_s motor_abs_J jaw_m_s descent_m_s "
            "release_mm peak_both_N gap_min_mm top_contact_ms axial_mm vertical_mm fingers_mm table_mm "
            "closest_mm strain pressure_kPa jaw_indent_mm plane_entry_mm box_inset_mm travel_mm "
            "end_speed95_m_s lower_contact lower_dwell_N upper_clearance_mm wrinkle_mm")
    return dict(id=r["id"],outcome=r["outcome"],flags=" ".join(r["events"]),speed_effort_ok=within(r),
                gripper=c["gripper"],device=c["device"],layers=c["layers"],x_mm=1000*c.get("center",[0,0])[0],
                y_mm=1000*c.get("center",[0,0])[1],hz=round(1/c["dt"]),mesh_nx=c["mesh"][0],
                iterations=c.get("iterations"),refit=c.get("refit"),preload=c.get("preload",1.8),
                friction=c["friction"],slack=c.get("slack",0.),lower_rise_mm=m["lower_mm"][0],
                lower_drift_mm=m["lower_mm"][1],left_N=m["top_force_max_N"][0],right_N=m["top_force_max_N"][1],
                **{k:m.get(k) for k in fields.split()},**perf(r))


def main():
    g=groups(INPUTS)
    rows=[r for v in g.values() for r in v]
    write_table(E/"grip.csv",list(map(row,rows)))
    style()
    figure(g)
    notes=["# A raised edge can still fail the grasp","",
        "No bare-table architecture passed both independent nominal models.",
        "The 18 mm cylinder held the upper layer at the interior in the shell",
        "both locked and driven. Power bought 19 mm more rise on that pair.",
        "Both missed the aligned two-layer edge. A compliant 104 mm flat",
        "shoe cleared that edge. Retain a wide flat gripping face while",
        "testing compliance and a rounded, fixed leading surface before",
        "adding wheel motors. Keep slots and folding leaves as [assisted",
        "controls](thirds.md). [Design notes](../design/gripper.md).","",
        "![Common starts](figures/grip.svg)","",
        "Each cell is one deterministic mechanical attempt. 'Speed' is a",
        "successful pickup that fails a separate drive screen. Force-limited",
        "carriages can exceed the commanded jaw rate under spring unloading.",
        "The 100 Hz patch score follows nearby material points from 2.08 s.",
        "That motion includes bending. It is not pure interfacial sliding.",
        "The trace shows the highest point of the upper cloth every 0.2 s",
        "on the four two-layer acquisition passes. Only the compliant shoe",
        "uses the edge there. Force, clearance, patch retention, lower layer",
        "and release are scored separately. [All attempts](grip.csv).","",
        "## Location and layer selection","",
        "| Single start per method | Grip | Grip and speed | Numerical faults |",
        "|---|---:|---:|---:|"]
    for name,items in zip(("VBD interior","VBD edge","Shell interior","Shell edge","Two layers interior","Two layers edge"),columns(g)):
        notes.append(f"| {name} | {sum(not r['events'] for r in items)}/8 | {sum(cell(r)=='Pass' for r in items)}/8 | "
                     f"{sum(cell(r)=='Invalid' for r in items)}/8 |")
    notes+=["","The first independent shell runs refreshed broad-phase candidates every",
        "20 steps. Nine exceeded the stale-list displacement limit. Refreshing",
        "every five steps removed those flags. Eight of the sixteen still",
        "had excessive intersection. A triangle can cross a thin toe despite",
        "positive clearance at the sampled points. No such pickup counts.","",
        "| Two-layer pass | Hold mm | Patch mm | Lower lift mm | Lower drift mm | Lower N | Peak jaw mm/s | Drive N |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in g["singulate"]:
        if r["events"]:
            continue
        m=r["metrics"]
        notes.append(f"| {r['case']} · {TITLE[r['case']%8]} | {m['hold_min_mm']:.2f} | {m['slide_mm']:.3f} | "
                     f"{m['lower_mm'][0]:.3f} | {m['lower_mm'][1]:.3f} | {m['lower_contact']:.3f} | "
                     f"{1000*m['jaw_m_s']:.1f} | {m['peak_jaw_N']:.2f} |")
    notes+=["","The locked wheel had less than 0.01 mm margin to the patch limit.",
        "F23b/c checked [layer friction](layer.md) against analytical controls.",
        "The two gripped pieces here move only under gravity, air, elasticity,",
        "damping, friction and contact. The tests start flat with known layer",
        "count. They do not establish handling of a pile or a finished fold.","",
        "## Numerical discrimination","",
        "The center VBD result flipped with a joint change from 1,200 to",
        "2,400 Hz and 12 to 24 iterations. All four selected configurations",
        "lifted at the higher settings. Only the taper passed. The narrow",
        "pad missed by 0.51 mm of patch motion. At 1,200 Hz, offset, lower",
        "table friction, finer mesh and initial corrugation each gave 0/4.",
        "The independent shell rejected the interior taper on geometry and",
        "release. No winner is stable under those solver differences.","",
        "| VBD acquisition pass | Location | Rise mm | Patch mm | Actual speed mm/s |",
        "|---|---|---:|---:|---:|"]
    for r in g["pinchedge"]:
        if r["events"]:
            continue
        m=r["metrics"]
        notes.append(f"| {r['case']} · {r['initial']['gripper']} | {'Edge' if 'center' in r['initial'] else 'Interior'} | "
                     f"{m['hold_min_mm']:.2f} | {m['slide_mm']:.3f} | {m['jaw_m_s']*1000:.1f} |")
    notes+=["","### Same locked wheel at the free edge","",
        "| Refit steps | Device | Held mm | Patch mm | Tip clearance mm | Max side N | Loop s | Worker MiB | Flags |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---|"]
    for interval,one,many in ((20,"catchcpu","catchgrid"),(5,"catchrepeat","catchtight")):
        a,b=g[one][0],g[many][12]
        assert dict(a["initial"],device="cuda:0")==b["initial"]
        for r in (a,b):
            m=r["metrics"]
            notes.append(f"| {interval} | {r['initial']['device']} | {m['hold_min_mm']:.2f} | {m['slide_mm']:.2f} | "
                         f"{m['fingers_mm']:.2f} | {max(m['top_force_max_N']):.2f} | "
                         f"{r['performance']['wall_s']:.1f} | {r['worker_peak_kib']/1024:.1f} | "
                         f"{', '.join(r['events']) or 'none'} |")
    items=json.loads((E/"pinchfilm.json").read_text())
    for a,item in zip(g["pinchfilm"],items,strict=True):
        b=next(v for v in rows if v["id"]==item["repeat_of"])
        assert all(item[k]==v for k,v in difference(a,b).items())
    notes+=["","Tip clearance here is sampled at vertices. The independent full-face",
        "test rejected both GPU results for this wheel. The CPU result is",
        "insufficient for a device-independent pass. Next halve the shell step,",
        "isolate contact sampling density and repeat at 5 mm material pitch.","",
        "## Reproduction","",
        "Use the [GPU environment](../accelerated/README.md). For example,","",
        "```sh",g["singulate"][9]["replay"],g["catchrepeat"][0]["replay"],
        "python -m scripts.grip_report","```","",
        "The four [interior recordings](pinchfilm.json) preserve all four misses.",
        f"Flags agreed on {sum(m['same_flags'] for m in items)}/4 pairs. {sum(m['exact'] for m in items)}/4 had identical metrics.",
        f"Maximum rise difference was {max(m['rise_mm'] for m in items):.4f} mm and peak",
        f"side-force difference was {max(m['force_N'] for m in items):.4f} N. Recorded",
        "repeats and timing controls are separate from method counts. Original",
        "video and synchronized traces remain local. Inputs below include",
        "every unsuccessful attempt and the original code revision.",""]
    (E/"grip.md").write_text("\n".join(notes+device_report(rows)+sources(g))+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        main()
