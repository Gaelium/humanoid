"""F28c. One physical case per seed, explicit modes, including every stopped attempt."""
import numpy as np

from robot.storage import Budget
from scripts.assessment import Group,summary,MODES
from scripts.bridge_report import ROUTES,trial
from scripts.cloth_report import E,style,plt,save,COLORS,sources,write_table,groups as load
from scripts.unified import ROUTES as NAMES,CONTROLS


INPUTS=" ".join("unified"+n for n in NAMES)


def entry(r):
    idx=NAMES.index(r["batch"][7:])
    # Antecedent names just supply the common route label. Never inherit a seed.
    u=trial(dict(r,initial=dict(r["initial"],origin_batch=CONTROLS[idx])))
    assert u["route"]==ROUTES[idx]
    notes=" ".join(k+"="+"+".join(v["faults"]) for k,v in r["metrics"].get("checks",{}).items()
                   if v.get("faults"))
    return dict(u,observations=notes,interventions=r["interventions"],
                complete_first=int(r["outcome"]=="pass" and not r["retries"]))


def plot(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.,5.35))
    fig.subplots_adjust(left=.11,right=.95,wspace=.34,top=.77,bottom=.215)
    fig.text(.04,.91,"Room at the wrist, load at the guide",weight="bold",fontsize=18)
    fig.text(.04,.841,"Earlier direct-force model   /   100 paired starts per route   /   assisted, calibrated settings   /   extrema include stops")
    y=np.arange(len(ROUTES))
    for j,(mode,label) in enumerate(zip(MODES,["M  reference","E  delayed","A  camera"])):
        sets=[[entry(r) for r in rows if r["mode"]==mode] for rows in g.values()]
        for axis,key,op in ((a,"mm",min),(b,"stop_N",max)):
            x=[op(z[key] for z in rows) for rows in sets]
            axis.scatter(x,y+(j-1)*.20,label=label,c=COLORS[j],marker=("o","s","^")[j],s=25)
    a.axvline(5.,c="#617389",linewidth=1.,linestyle="--")
    a.text(5.32,-.32,"5 mm",color="#456078",fontsize=9)
    a.set(xlabel="Smallest sampled housing gap (mm)",xlim=(0.,24.))
    b.set(xlabel="Largest guide end-stop reaction (N)",xlim=(-1.,29.))
    for ax in (a,b):
        ax.set(yticks=y,yticklabels=ROUTES,ylim=(6.55,-.74))
        ax.grid(alpha=.17)
        ax.set_axisbelow(True)
    fig.legend(*a.get_legend_handles_labels(),loc="lower left",bbox_to_anchor=(.085,.027),
               ncol=3,frameon=False,fontsize=9)
    fig.text(.542,.065,"No motor sizing credit. The newer drive changes these loads.",fontsize=9)
    save(fig,"unified")


def size_report(g):
    original={r["id"]:r for rows in g.values() for r in rows}
    new=load("sizesight")["sizesight"]
    assert len(new)==8
    out=["## F28d · replay the rejected frames","",
         "For each repeated observation run the same scene again with",
         "height recording enabled. Pair it with the next camera start.",
         "All eight diagnostics reproduced the original assets, scores,",
         "flags, retry counts and every pre-existing metric. The first",
         "row per seed is the original image for the affected stage.",
         "Truth is measured after the decision and unavailable to the controller.","",
         "| Seed | Stage | View | Top mm | True mm | Image bias mm | Shape bias mm | Margin mm | Check |",
         "|---:|---|---:|---:|---:|---:|---:|---:|---|"]
    items=[]
    for i,r in enumerate(new):
        old=original[r["initial"]["repeat_of"]]
        assert r["initial"]==dict(old["initial"],size_trace=True,repeat_of=old["id"])
        for k in ("assets_sha256","outcome","events","event_s","interventions","retries"):
            assert r.get(k)==old.get(k),(r["id"],k)
        m=dict(r["metrics"])
        frames=m.pop("size_trace")
        assert m==old["metrics"]
        if not i%2:
            stage=next(k for k,v in m["checks"].items() if v["faults"])
        for f in frames:
            if f["key"]==stage:
                out.append(f"| {r['seed']} | {stage} | {1+f['index']} | {f['top_mm']:.3f} | {f['true_mm']:.3f} | "
                           f"{f['image_bias_mm']:.3f} | {f['shape_bias_mm']:.3f} | {f['margin_mm']:.3f} | {f.get('fault','ok')} |")
                items.append(f)
    missed=[z for z in items if z.get("fault")]
    assert len(items)==12 and len(missed)==5
    n=sum(abs(z["image_bias_mm"])>abs(z["shape_bias_mm"]) for z in missed)
    out+=["","Top is the 99.3 percentile of accepted points above the surveyed base.",
          "True is the geometric top from the cylinder transform. Image bias",
          "subtracts true height from the estimate. Shape bias subtracts the",
          "template diameter from true height. Negative margins fail the ±7 mm",
          f"check. In {n}/{len(missed)} rejected views the absolute camera error exceeded",
          "the physical height error. Compare a direct silhouette fit with the",
          "height quantile in a new development set. Do not relax the veto on",
          "this evidence. These repeated runs add no independent trials.",""]
    g["sizesight"]=new
    return out


def report():
    groups=[Group(n,label) for n,label in zip(INPUTS.split(),ROUTES,strict=True)]
    g={x.name:x.rows for x in groups}
    for i,part in enumerate(groups):
        assert set(part.pairs)==set(range(61000+i*100,61100+i*100))
        for r in part.rows:
            c=r["initial"]
            assert c["shoe"]=="round_pair" and c["center_guides"]["b"]["spring"]==680
            assert c["design"]=="belt" and c["palm_relief"] and not c.get("jaw_drive")
    plot(g)
    tab=[entry(r) for x in groups for r in x.rows]
    write_table(E/"unified.csv",tab)
    failed=[r for x in groups for r in x.failures()]
    assert len(failed)==1
    veto=failed[0]
    assert veto["seed"]==61400 and veto["metrics"]["checks"]["rackout"]["faults"]==["size","size"]
    assert veto["mode"]=="A" and veto["events"]==["rackout_veto"]
    assert len(tab)==2100 and sum(u["complete_first"] for u in tab)==2096
    stop=max(tab,key=lambda z:z["stop_N"])
    least=min(tab,key=lambda z:z["mm"])
    long=max(tab,key=lambda z:z["stop_ms"])
    out=["""# One assisted hand across seven routes

F28c frozen evaluation of the **earlier** dual 365 mm arms, R8
backing, 680 N/m floating upper wrist and relieved plate. All 700
reference and 700 delayed commands passed. The camera mode passed
696 on its first observation sequence. Three additional starts
succeeded after a repeat image. One stopped with its rack open.
This was a held-out set of parameters within seven familiar,
surveyed scenes. Layouts, fixtures, primitives and cameras were
familiar. There is no unseen-home test in this set.

The direct-force hands omit motor speed, real switch response and
loaded release. The later [packaging tests](package.md) rejected
the jaw speeds. The [series drive](series.md) has its own results.
Do not transfer the rates below to that design. No cloth tasks,
real water, pickup effectiveness or physical safety outcomes.

![Extremes by route and evaluation mode](figures/unified.svg)

## Matched tests

M uses known state. E includes low-level feedback, disturbances
and communication delay. A also uses synthetic depth observations.
Each route starts with 100 different seeds. A failed observation
can trigger one extra image within the approach.

""".rstrip(),"",*summary(groups),"",
         "On these assumed distributions 100/100 has a Wilson lower limit",
         "above 95%. For 99/100 the lower limit is below 95%. No route",
         "has a 99% lower limit. All of these estimates condition on the",
         "assisted scenes. Do not pool the chores to claim household reliability.",
         "","## Extrema and stopping time","",
         "| Route | Mode | First / 100 | Gap mm | Guide N | On stop s | Slip mm | Wrist N m | Time s |",
         "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for label in ROUTES:
        for mode in MODES:
            rows=[u for u in tab if u["mode"]==mode and u["route"]==label]
            def largest(key):
                return max(u[key] for u in rows if u[key] is not None)
            out.append(f"| {label} | {mode} | {sum(z['complete_first'] for z in rows)} | "
                 f"{min(z['mm'] for z in rows):.2f} | {largest('stop_N'):.2f} | {largest('stop_ms')*.001:.3f} | "
                 f"{largest('slip_mm'):.2f} | {largest('wrist_Nm'):.2f} | {largest('duration_s'):.3f} |")
    out+=[f"""
First counts successes without an extra observation. Gap is the
minimum monitored housing separation. The remaining columns are
independent maxima, including any available measurements from
the abort. Missing measurements on the veto remain blank in
the [complete table](unified.csv). On stop is accumulated time
at or beyond 3 mm transverse travel, independent of whether a
reaction force was present at every sample. It is a wear warning.

The tightest housing sample was {least['mm']:.3f} mm on
`{least['id']}`, above the 5 mm gate. The largest end-stop
reaction reached {stop['stop_N']:.2f} N on `{stop['id']}`.
`{long['id']}` spent {long['stop_ms']*.001:.3f} s on the stop.
Use the [secondary spring comparison](float.md) to assess this
load. Zero mechanical flags leaves the wear question open.

## Repeated observations

| Attempt | Stage and missed check | Extra images | Outcome | Time s |
|---|---|---:|---|---:|"""]
    for u in tab:
        if u["retries"]:
            out.append(f"| `{u['id']}` | {u['observations']} | {u['retries']} | {u['outcome']} | {u['duration_s']:.3f} |")
    out+=["""
In the failed load the camera estimated 213.075 mm top height
at the tray, then 213.001 mm after the door opened. The small
plate template has a 220 mm nominal top and a 7 mm veto distance.
Both accepted observations are very close to that gate. Two size
checks failed after rack extension, at 35.465 s and before transfer.
Their rejected heights are absent from the historical log. Both
matched non-camera commands completed. Keep that stop in the
score. The new diagnostic below records the missing heights.

## Assists and replay

The floor tools use a passive rail and heel. The counter has
a calibrated work plane, cup and known free pad. The appliance
uses a manual sleeve, rack feature and V tray with one upright
disc. The wash uses two trays and an insert. Independently
qualify pickup from ordinary surfaces, hand-held tools, unfamiliar
kitchens and any transition between these operations.

Generate this report with `python -m scripts.unified_report`.
Repeat the stopped attempt with
`python -m robot.run replay unifiedload-0200-04bdd509`.
[Protocol](../paper/experiments.md) · [Development comparison](bridge.md).
""",*size_report(g),*sources(g)]
    (E/"unified.md").write_text("\n".join(out)+"\n")


if __name__=="__main__":
    style()
    with Budget().reserve(20_000_000):
        report()
