"""F25e and F28a–b. Arrayed wrist configurations and every route, including the invalid pilot."""
from collections import Counter
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,write_table,E,plt,style,save,COLORS
from scripts.palm_report import rate,hand


INPUTS="commonhand oldpalm downpalm highpalm clearfirst platefirst clearpalm"
ROUTES=("Stick","Mop level","Mop bevel","Scrub","Load","Unload","Wash")
NAMES={"commonhand":"Original, no audit","oldpalm":"Original","highpalm":"Raised","clearpalm":"Relieved",
       "downpalm":"Original, downward stow","clearfirst":"Pilot, wrong command","platefirst":"Pilot, corrected"}


def trial(r):
    c,m=r["initial"],r["metrics"]
    clearance=m.get("housing",{})
    at=min(clearance,key=lambda k:clearance[k]["mm"]) if clearance else None
    nearest=clearance.get(at,{})
    b=m.get("guides",{}).get("b",{})
    route=dict(tickseat="Stick",stillseat="Stick",levelseat="Mop level",bevelseat="Mop bevel",
               padcheck="Scrub",loadcheck="Load",unloadcheck="Unload",rimgate="Wash")[c["origin_batch"]]
    return dict(id=r["id"],batch=r["batch"],case=r["case"],mode=r["mode"],seed=r["seed"],
                spring=c["center_guides"].get("b",{}).get("spring",0.),route=route,
                outcome=r["outcome"],events=" ".join(r["events"]),closest=at,mm=nearest.get("mm"),at_s=nearest.get("t"),
                first_s=min(r["event_s"].values(),default=None),interference_pair=" ".join(m.get("interference") or []),
                retries=r["retries"],**{k:b.get(k) for k in
                    ("peak_mm","stop_s","stop_N","stop_ms","spring_N","impulse_Ns","speed_m_s")},
                **{k:m.get(k) for k in ("duty_ratio","active_duty","slip_mm","tip_mm","wheel_slip_mm",
                       "wrist_Nm","reach_min_mm","duration_s","reference_speed_ratio","early_fast_mm","park_mm")})


def check(g):
    def base(r):
        return {k:v for k,v in r["initial"].items() if k not in
                {"wrist_check","bridge","palm_relief","stow_down","center_guides"}}
    a=g["commonhand"][:60]
    for rows in g.values():
        if len(rows)>=60:
            assert len(rows)%60==0
            assert list(map(base,rows))==list(map(base,a))*(len(rows)//60)
    for i in range(120):
        before=g["highpalm"][i]
        revised=g["clearpalm"][i]
        assert revised["initial"]==dict(before["initial"],palm_relief=True)
    for j,q in enumerate(g["platefirst"]):
        i=(0,9,15,21,27,33,39)[j%7]+60*(j//7)
        m=g["clearpalm"][i]
        assert all(q[k]==m[k] for k in ("initial","metrics","events","assets_sha256"))
    assert all(r["outcome"]=="pass" for r in g["clearpalm"][:60])


def separate(rows):
    return [[x for x in rows if x["route"]==k] for k in ROUTES]


def figure(table):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.5,5.3))
    fig.subplots_adjust(left=.10,right=.965,wspace=.37,top=.77,bottom=.18)
    fig.text(.026,.91,"Where the forearm meets the hand",weight="bold",fontsize=19)
    fig.text(.026,.84,"Simulated R8 grip   /   floating upper wrist   /   60 matched commands per revision   /   closest working housing")
    row=np.arange(len(ROUTES))
    for j,batch in enumerate(("oldpalm","highpalm","clearpalm")):
        x=[min(q["mm"] for q in part) for part in separate(table[batch][:60])]
        a.scatter(x,row+.20*(j-1),label=NAMES[batch],s=33,marker=("x","s","o")[j],color=COLORS[(1,2,0)[j]])
    a.axvline(5,ls="--",c="#595959",lw=1.)
    a.set(yticks=row,yticklabels=ROUTES,xlabel="Minimum gap (mm)",xlim=(-35,25),ylim=(6.55,-1.45))
    a.legend(ncol=3,frameon=False,fontsize=8,loc="upper center")
    for i,g in enumerate(separate(table["clearpalm"][:60])):
        b.scatter([x['stop_N'] for x in g],np.linspace(i-.19,i+.19,len(g)),c=COLORS[0],s=14,alpha=.65)
    b.set(yticks=row,yticklabels=ROUTES,xlabel="Peak guide stop reaction (N)",ylim=(6.55,-1.45),xlim=(-1,28))
    b.text(.51,.944,"Relieved wrist",ha="center",transform=b.transAxes)
    for ax in (a,b):
        ax.set_axisbelow(True)
        ax.grid(alpha=.18)
    fig.text(.02,.035,"Left, signed distance with the 5 mm gate. A negative value rejects the run. Right, moving both fingers together introduces a new load at each travel limit.",fontsize=9)
    save(fig,"bridge")


def results(g):
    check(g)
    a={n:list(map(trial,rows)) for n,rows in g.items()}
    write_table(E/"bridge.csv",[x for rows in a.values() for x in rows])
    figure(a)
    out=["# Give the wrist room to tilt","",
         "The 680 N/m guide and relieved backplate cleared the 60 development",
         "routes on the 104 mm R8 pads. The rigid version stopped ten times",
         "on the same inputs. These are selected cases. Each M/E/A triplet",
         "reuses one physical start. No rate prediction for the home.","",
         "![Housing and limit reaction](figures/bridge.svg)","",
         "## What the original collision filter concealed","",
         "The transverse guide is on a separate link. It could hit the",
         "forearm during the mop and dishwasher motions. The parent-palm",
         "pair itself could overlap without a force response. F28a checks",
         "the working housing from 29 mm onward on the original design",
         "and includes direct contacts on the revised housing. Require 5 mm",
         "gap at 200 Hz. The first 29 or 40 mm of spindle shares the rotary",
         "joint envelope. Verify the axes, stops, gears and cables in CAD",
         "and hardware. This audit does not qualify the joint internals.","",
         "| Assembly | Spring N/m | Passed | Housing flags | Collisions | Inhibited | Min gap mm | Max stop N |",
         "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for k,rows in a.items():
        for spring in dict.fromkeys(r["spring"] for r in rows):
            sub=[r for r in rows if r["spring"]==spring]
            flags=Counter(e for x in sub for e in x["events"].split())
            gap=f"{min(x['mm'] for x in sub):.3f}" if sub[0]["mm"] is not None else "—"
            load=f"{max(x['stop_N'] for x in sub):.2f}" if spring else "—"
            out.append(f"| {NAMES[k]} | {hand(spring)} | {rate(sub)} | {flags['housing']} | {flags['collision']} | "
                       f"{flags['preload_abort']} | {gap} | {load} |")
    out+=["","The original unaudited counts reproduce F25e conditions. Do not",
          "promote them to feasibility evidence. The raised version places",
          "the beam 120 mm above its joints and lowers the spare arm in the",
          "kitchen. The stow-only controls still overlapped. On floor tools",
          "the 29 mm spindle let the rear upper corner run into the drop.",
          "On the first stick, the housing gate triggered at 7.695 s, contact",
          "at 8.235 s and drift followed. The relieved plate moves its back",
          "face to 40 mm and lowers its upper corner from 28 to 16 mm while",
          "preserving TCP, mass, slider stroke, paths and trigger settings.","",
          "## F28b · controls and corrected comparison","",
          "A boolean named relief also invoked one metre of floor compensation.",
          "The first 14 pilot rows remain visible as an invalid comparison.",
          "The fixed key palm_relief separates geometry from the floor.",
          "The corrected 14 are exact pilot duplicates of the larger set.",
          "Neither pilot enters the 60-command comparison. Stop counts include",
          "all interrupted chores due to missing preload. A trigger stop",
          "before the tilt cannot demonstrate later working clearance.","",
          "| Route | Fixed | Floating | Min mm | Stop ms | Stop N | Peak impulse N s | Max wrist N m | Max slip mm | Max duty | Min tip mm |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for name,full,fixed in zip(ROUTES,separate(a["clearpalm"][:60]),separate(a["clearpalm"][60:])):
        def vec(x):
            return (x["mm"],x["stop_ms"],x["stop_N"],x["impulse_Ns"],x["wrist_Nm"],x["slip_mm"],
                    max(x["active_duty"] or 0.,x["duty_ratio"]),x["tip_mm"])
        values=[f"{(min if j in (0,7) else max)(col):.3f}" for j,col in enumerate(zip(*map(vec,full)))]
        out.append(f"| {name} | {rate(fixed)} | {rate(full)} | "+" | ".join(values)+" |")
    worst=min(a["clearpalm"][:60],key=lambda x:x["mm"])
    peak=max(a["clearpalm"][:60],key=lambda x:x["stop_N"])
    out+=["","Extrema in the last table apply to the spring guide runs. Stop",
          "time sums all samples at nominal stroke or beyond. Impulse",
          "is the full-cycle integral of the absolute limit reaction.",
          "Wrist load is the norm at the cut, while duty is normalized",
          "per actuator including the active stroke on the floor routes.","",
          f"Smallest gap on {worst['id']} at {worst['at_s']:.3f} s on {worst['closest']}.",
          f"Highest modeled guide stop load on {peak['id']} at {peak['stop_s']:.3f} s.",
          "The opening axis points vertically at the start of both door",
          "motions. Gravity on the 338 g moving parts gives 3.32 N against",
          "2.04 N at full spring travel. Eight of twelve dishwasher runs",
          "reached peak stop load at 30 ms. Check gravity support and",
          "repeat with a second stage of passive springs and finer steps.","",
          "[Per-attempt metrics](bridge.csv) · [stationary probes](centering.md) ·",
          "[protocol](../paper/experiments.md). Rebuild with `python -m scripts.bridge_report`.","",*sources(g)]
    (E/"bridge.md").write_text("\n".join(out)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        results(groups(INPUTS))
