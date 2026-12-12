"""F13. Keep held-out outcomes, hand screening, replay and injected faults separate."""
from collections import Counter
import numpy as np

from robot.storage import Budget
from scripts.assessment import Group,summary,failure_list,MODES
from scripts.cloth_report import groups,sources,write_table,E,style,save,plt,COLORS


INPUTS="touchwait stillcycle stillfault stillseat guideloss floatseat floatcycle floatfault"


def measure(r):
    c,m=r["initial"],r["metrics"]
    k=c.get("center_guides",{}).get("b",{}).get("spring",0.)
    a=m.get("guides",{}).get("b",{})
    hit=m.get("touch_counts") or [[None,None]]
    force=np.asarray(m.get("probe_detail",[]))
    def value(i,j):
        return float(force[i,j]+force[i,j+1]) if len(force) else None
    return dict(id=r["id"],mode=r["mode"],seed=r["seed"],outcome=r["outcome"],events=" ".join(r["events"]),
                spring=k,drag_N=c.get("slide_friction",.28),probe_N=c["probe_force"],wait_s=c["probe_s"],
                fault=c.get("strip_fault","offset" if c["button_offset"]>.09 else ""),retries=r["retries"],
                left=hit[0][0],right=hit[0][1],last_right=hit[-1][1],extra=m.get("touch_retries",0),
                first_l_N=value(0,3),first_r_N=value(0,5),last_l_N=value(-1,3),last_r_N=value(-1,5),
                jaw_l_mm=force[0,1] if len(force) else None,jaw_r_mm=force[0,2] if len(force) else None,
                peak_mm=a.get("peak_mm",0.),stop_ms=a.get("stop_ms",0.),spring_N=a.get("spring_N",0.),
                guide_m_s=a.get("speed_m_s",0.),**{key:m.get(key) for key in
                ("early_fast_mm","late_fast_mm","compress_mm","trigger_end_mm","park_mm","tip_mm",
                 "slip_mm","wrist_Nm","active_duty","duration_s","duty_ratio")})


def rate(rows):
    return f"{sum(x['outcome']=='pass' for x in rows)}/{len(rows)}"


def parts(rows,keys=("spring","drag_N","probe_N","wait_s")):
    d={}
    for x in rows:
        d.setdefault(tuple(x[k] for k in keys),[]).append(x)
    return d


def hand(k):
    return str(int(k)) if k else "Fixed"


def screen(rows):
    table=["| Spring N/m | Probe N | Jaw loss N | Wait s | Cleared | Retries | Max early mm | Max slide mm | Max stop ms |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for (k,d,f,t),g in parts(rows).items():
        peak=lambda key:max(x[key] for x in g)
        table.append(f"| {hand(k)} | {f:.2f} | {d:.2f} | {t:.2f} | {rate(g)} | {sum(x['extra'] for x in g)} | "
                     f"{peak('early_fast_mm'):.4f} | {peak('peak_mm'):.3f} | {peak('stop_ms'):.0f} |")
    return table


def faults(rows):
    out=["| Guide N/m | Fault | Completed | Extra windows | Inhibitions | Correct decisions |",
         "|---|---|---:|---:|---:|---:|"]
    for (k,f),g in parts(rows,("spring","fault")).items():
        expected=dict(once="",repeated="preload_abort",absent="preload_abort",offset="trigger_abort")[f]
        extra=int(f in ("once","repeated"))
        ok=sum(x["events"]==expected and x["extra"]==extra for x in g)
        stops=sum(x["events"] in ("preload_abort","trigger_abort") for x in g)
        out.append(f"| {hand(k)} | {f} | {rate(g)} | {sum(x['extra'] for x in g)} | {stops} | {ok}/{len(g)} |")
        assert len(g)==10 and ok==10
    return out


def figure(g):
    fig,axes=plt.subplots(1,3,figsize=(12.5,4.55))
    fig.subplots_adjust(left=.067,right=.98,top=.75,bottom=.21,wspace=.36)
    fig.text(.015,.92,"Can both jaws seat without starting the vacuum?",fontsize=17,weight="bold")
    fig.text(.015,.85,"Stationary grip tests at 2.50 s    /    0.28 N slide loss    /    rectangular jaws    /    simulated contact")
    a,b,d=axes
    by_k={}
    for r in g["guideloss"]+g["floatseat"]:
        x=measure(r)
        if x["drag_N"]!=.28 or x["probe_N"]!=1.07:
            continue
        k=x["spring"]
        by_k.setdefault(k,[]).append(x)
        if x["seed"]==41066 and x["mode"]=="A":
            data=np.array(r["metrics"]["probe_detail"])[:20]
            a.plot((data[:,0]-data[0,0])*1000,data[:,5]+data[:,6],color=COLORS[[0,260,680].index(k)],label=hand(k))
    a.set(title="41066 camera start",xlabel="First window (ms)",ylabel="Second pad load (N)")
    a.legend(frameon=False,title="Spring N/m",fontsize=8)
    for i,(k,rows) in enumerate(sorted(by_k.items())):
        assert len(rows)==24
        b.bar(i,sum(x["outcome"]=="pass" for x in rows),color=COLORS[i],width=.63)
        b.text(i,.8,rate(rows),ha="center",color="white",weight="bold")
        d.scatter([i+(j-11.5)*.019 for j in range(24)],[r["early_fast_mm"] for r in rows],c=COLORS[i],s=12)
    b.set(title="Same 24 cases per grip",ylabel="Accepted probes",ylim=(0,25),yticks=[0,6,12,18,24])
    d.axhline(1.8,color="#974526",ls="--")
    d.set(title="Activation margin",ylabel="Early travel (mm)",ylim=(0,1.92))
    for ax in (b,d):
        ax.set(xticks=[0,1,2],xticklabels=["Fixed","260","680"],xlabel="Centering spring (N/m)")
    for ax in axes:
        ax.set_axisbelow(True)
        ax.grid(axis="y",alpha=.2)
    fig.text(.017,.024,"All panels at 1.07 N probe force. The 1.80 mm line is the early travel limit. Only stationary trials enter the counts. The housing needs a separate clearance test.",fontsize=9)
    save(fig,"centering")


def report(g):
    a={k:[measure(r) for r in v] for k,v in g.items()}
    write_table(E/"centering.csv",[x for rows in a.values() for x in rows])
    figure(g)
    hold=Group("stillseat","2.50 s hold")
    out=["# Let the linked jaws shift together","",
         "The fixed palm with a longer wait still missed two camera starts.",
         "At a lower command the passive guide seated both pads on the",
         "same eight difficult starts in all three modes. End-stop contact",
         "then appeared under load. These are historical mechanism tests",
         "on the original forearm. A separate housing check now blocks",
         "that assembly. The rail, heel stop, switch and room are synthetic.","",
         "![Matched switch and seating study](figures/centering.svg)","",
         "## Dwell and jaw friction · stationary F13r","",
         *screen(a["touchwait"]),"",
         "Repeat the same three starts in mechanical M, delayed and noisy E",
         "and single-camera A. Lower loss increases button travel. The 70 mN",
         "guide failed the 1.80 mm early gate on 18047 E. Hold for 2.50 s",
         "on the original guides. The subsequent F13s full return completed",
         f"{rate(a['stillcycle'])} with {sum(x['retries'] for x in a['stillcycle'])} retries. Fault controls are below.","",
         "## Fixed-palm evaluation · F13t","",*summary([hold]),"",*failure_list([hold]),"",
         "| Mode | First window accepted | Extra windows | Max early mm | Max slip mm on returns | Slowest return s |",
         "|---|---:|---:|---:|---:|---:|"]
    for mode in MODES:
        rows=[r for r in a["stillseat"] if r["mode"]==mode]
        passed=[r for r in rows if r["outcome"]=="pass"]
        out.append(f"| {mode} | {sum(not x['extra'] for x in passed)}/100 | {sum(x['extra'] for x in rows)} | "
                   f"{max(x['early_fast_mm'] for x in rows):.5f} | {max(x['slip_mm'] for x in passed):.3f} | "
                   f"{max(x['duration_s'] for x in passed):.2f} |")
    out+=["","41043 E advanced from 17/20 to 18/20 in one extra window.",
          "41066 A had 4/20 and stopped. 41095 A had 16/20 twice and stopped.",
          "Both passed in M and E. The smallest displacement allowance",
          "was 0.00729 mm on 41023 A. No mechanism should depend on this",
          "resolution. The controller only observes contact strips and aperture.",
          "Force histories in the development rows are scoring channels.","",
          "## Fixed and floating probes · F13u and v","",
          *screen(a["guideloss"]+a["floatseat"]),"",
          "Same eight selected starts, each with M, E and A. Both linked",
          "jaws move on one transverse slide on the upper hand. Nominal",
          "stroke ±3 mm, viscous loss 8 N s/m, static loss 80 mN. The slide",
          "takes 120 g from the wrist budget. No added sensor. Under the",
          "0.28 N loss prior the 260 N/m spring gives the most margin at",
          "1.07 N. The 680 N/m spring avoids stop contact during probing.","",
          "## Loaded transfers · F13w","",
          "| N/m | Completed | Retries | Stop cases | Longest stop ms | Max mm | Peak m/s | Peak N m | Park mm | Released mm |",
          "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for (k,),rows in parts(a["floatcycle"],("spring",)).items():
        out.append(f"| {int(k)} | {rate(rows)} | {sum(r['retries'] for r in rows)} | {sum(r['stop_ms']>0 for r in rows)} | "
                   +" | ".join(f"{max(x[key] for x in rows):.4f}" for key in
                              ("stop_ms","peak_mm","guide_m_s","wrist_Nm","park_mm","trigger_end_mm"))+" |")
    out+=["","Stop time totals all samples at or beyond nominal travel within a",
          "cycle. Released travel is measured at the switch. Require impact",
          "and wear measurements before trusting the stop. The two guide",
          "groups used the same 1.07 N command, 0.28 N jaw loss and 2.50 s dwell.","",
          "## Injected faults · F13s and w","",*faults(a["stillfault"]+a["floatfault"]),"",
          "Five delayed and five camera trials per cell. Offset places the",
          "button out of reach. A missing contact signal inhibits departure.",
          "Only one retry is allowed for a borderline count. A correct stop",
          "still leaves the task unfinished. These inputs test branches and",
          "carry no estimate of field prevalence.","",
          "F13r and s here refer to the later dwell protocols, distinct from",
          "the integer-window tests in [the earlier evaluation](press.md).",
          "See [inputs and outputs](centering.csv) and [protocol](../paper/experiments.md).",
          "Rebuild with `python -m scripts.palm_report`.","",*sources(g)]
    (E/"centering.md").write_text("\n".join(out)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
