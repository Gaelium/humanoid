"""F38o. Use a single spring across the non-stick transfer suite."""
import numpy as np
from robot.storage import Budget
from scripts import middle_report,early_transfer,creep_report
from scripts.drive_sample import reading,pair,high,low,traffic,count
from scripts.cloth_report import groups,style,save,plt,COLORS,E,write_table,sources
from scripts.loaded_report import TASKS

INPUTS=middle_report.INPUTS+" lastpress pressmargin "+" ".join(early_transfer.NAMES)
NAMES=TASKS[1:]


def rim(r):
    c,m=r["initial"],r["metrics"]
    d=m["rim"]
    a=creep_report.inspect(r)
    trace=np.array(d["motion"])
    assert trace.shape[1]==9 and np.allclose(np.diff(trace[:,0]),.1)
    first=trace[(trace[:,0]-a["start_s"]<=.5+1.e-8)]
    assert len(first)==5 and 0.<=first[0,0]-a["start_s"]<=.1+1.e-10
    assert 0.<=a["end_s"]-trace[-1,0]<=.1+1.e-10
    delta=np.array(d["displacement_mm"])
    # Compact fields and the scalar norm are independently rounded at 1 nm.
    assert abs(np.linalg.norm(delta)-m["slip_mm"])<=(np.sqrt(3.)+1.)*.5e-6
    assert abs(a["peak_s"]-d["peak_at_s"])<=1.e-6
    span=np.array(d["span_at_peak_mm"])
    assert abs(span[:,2].min()-a["peak_span_mm"])<=1.e-6
    peaks=np.array(d["normal_at_peak_N"])
    def parts(which,v):
        return {which+"_"+k+"_N":float(x) for k,x in zip(("pad","strip","nose"),v,strict=True)}
    return dict(**a,disc_mm=int(round(2.e3*c["radius"])),mu=c["mu"],first_s=first[0,0],
                first_span_mm=first[0,8],first_half_span_mm=first[:,8].mean(),
                first_half_min_mm=first[:,8].min(),first_half_s=first[-1,0],
                first_half_slip_mm=np.linalg.norm(first[-1,1:4]),
                peak_dx_mm=delta[0],peak_dy_mm=delta[1],peak_dz_mm=delta[2],
                last_sample_s=trace[-1,0],last_span_mm=trace[-1,8],
                last_slip_mm=np.linalg.norm(trace[-1,1:4]),
                **parts("first",trace[0,4:7]),**parts("first_half",first[:,4:7].mean(axis=0)),
                **parts("max_drift",peaks.sum(axis=0)),**parts("last",trace[-1,4:7]))


def matched(g):
    choice=early_transfer.choose(g)
    assert choice==("early",.024)
    expected=early_transfer.cohorts(choice)
    groups={}
    for name,arr in expected.items():
        assert [r["initial"] for r in g[name]]==arr
        for r in g[name]:
            c=r["initial"]
            key=c["dt"],c["matched_case"]
            assert key not in groups
            groups[key]=r
    for j,(standard,middle) in enumerate(middle_report.sets(g)):
        for i,s in standard.items():
            if s["initial"].get("tool")=="stick":
                continue
            m=middle[i]
            dt=s["initial"]["dt"]
            key=dt,i
            r=groups.pop(key)
            for old in (s,m):
                b=old["initial"]
                assert old["events"] or old["outcome"]=="pass"
                copy=dict(b,series=dict(b["series"],spring="early"))
                if b["model"]=="cycle":
                    copy.update(carry_ratio=8)
                assert r["initial"]==copy
            assert dt==(.00025,.000125)[j]
            yield i,s,m,r
    assert not groups


def results(g):
    rows,discs=[],[]
    old={}
    for i,standard,middle,r in matched(g):
        c=r["initial"]
        rate=round(.001/c["dt"])
        item=pair(r,middle)
        bus=traffic(r)
        assert bus["schedule"]=="three"
        line=dict(**item,**bus,index=i,rate_khz=rate)
        before=reading(standard)
        for k in ("id","events","passed","slip_mm","spring_N","shaft_mm_s","slider_mm_s","lower_mm"):
            line["base_"+k]=before[k]
        line.update(base_changed=standard["events"]!=r["events"],
                    spring_margin_N=36.-item["spring_N"],shaft_margin_mm_s=40.-item["shaft_mm_s"],
                    slider_margin_mm_s=40.-item["slider_mm_s"])
        a=old.get(i)
        if rate==8:
            assert a and c==dict(a["initial"],dt=.000125)
            b=traffic(a)
            assert all(b[k]==bus[k] for k in bus if k.endswith("_us") or k in ("order","schedule"))
        else:
            assert not a
            old[i]=r
        line.update(four_id=a["id"] if a else None,
                    clock_change=(a["events"]!=r["events"]) if a else None,
                    clock_delta_mm=(item["slip_mm"]-a["metrics"]["slip_mm"]) if a else None)
        row_ok=item["passed"] and (c["model"]!="cycle" or item["slip_mm"]<=8.)
        line["target"]=row_ok
        rows.append(line)
        if c["model"]=="cycle":
            discs.append(dict(id=r["id"],index=i,rate_khz=rate,face=item["face"],motor=item["motor"],
                        mode=r["mode"],task=item["task"],seed=r["seed"],passed=item["passed"],
                        slip_mm=item["slip_mm"],lower_mm=item["lower_mm"],target=row_ok,**rim(r)))
    assert len(rows)==192 and len(discs)==64
    return rows,discs

def plot(g):
    rows,d=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.,8.))
    fig.subplots_adjust(left=.080,right=.969,bottom=.108,top=.813,hspace=.57,wspace=.26)
    fig.text(.042,.938,"A spring change clears two failures, but one plate still slips",fontsize=17,weight="bold")
    fig.text(.043,.883,"192 assisted motions    /    same commands and motors    /    all modes at 4 kHz and mechanical references at 8 kHz",fontsize=10.5)
    a,b,p,q=axes.flat
    for jj,t in enumerate(NAMES):
        for h,rate in enumerate((4,8)):
            u=[r for r in rows if r["task"]==t and r["rate_khz"]==rate]
            x=jj+(.11 if h else -.11)
            for k,ax in (("delta_slip_mm",a),("spring_margin_N",b)):
                v=[r[k] for r in u]
                ax.plot([x,x],[min(v),max(v)],lw=1.,c=COLORS[h])
                ax.scatter(np.full(len(u),x),v,s=16,color=COLORS[h],alpha=.6,
                           label=f"{rate} kHz" if jj==0 else None)
    for ax in (a,b):
        ax.axhline(0,color="#83929b",lw=.9,ls="--")
        ax.set_xticks(range(len(NAMES)),NAMES,rotation=15)
    a.legend(frameon=False,ncols=2,loc="lower left",fontsize=8.5)
    a.set_title("A    Early minus Middle, by start",loc="left")
    b.set_title("B    Remaining load margin for Early",loc="left")
    a.set_ylabel("Change in peak drift (mm)")
    b.set_ylabel("36 N minus peak spring force (N)")
    b.set_ylim(bottom=-.10)
    for j,label in enumerate(("Full","Step")):
        v=[r for r in d if r["face"]==label]
        p.scatter([r["first_half_span_mm"] for r in v],[r["slip_mm"] for r in v],
                  marker="o^"[j],s=27,color=COLORS[j],alpha=.75,label=label)
    p.set_title("C    Contact span at the start of carry",loc="left")
    p.axhline(8.,color="#8a5f31",lw=.9,ls="--")
    p.legend(loc="upper right",frameon=False)
    p.set(xlabel="Mean of five smaller vertical spans (mm)",ylabel="Peak drift (mm)")
    for case,label,h in ((48,"Full at 8 kHz",0),(2,"Step at 4 kHz",2),(50,"Step at 8 kHz",1)):
        m=g["earlyrack"][case]["metrics"]
        tr=np.array(m["rim"]["motion"])
        t=tr[:,0]-m["creep"]["start_s"]
        q.plot(t,np.linalg.norm(tr[:,1:4],axis=1),label=label,color=COLORS[h],lw=1.75)
        q.scatter(m["creep"]["peak_s"]-m["creep"]["start_s"],m["slip_mm"],color=COLORS[h],s=22)
    q.set_title("D    Same 220 mm plate, M1 drive",loc="left")
    q.set(xlabel="Time since grasp (s)",ylabel="Drift (mm)")
    q.legend(loc="upper left",frameon=False,fontsize=8.4)
    q.axhline(8.,color="#8a5f31",lw=.9,ls="--")
    save(fig,"early")


def report(g):
    a,d=results(g)
    worst=max(d,key=lambda x:x["slip_mm"])
    assert worst["index"]==110 and worst["rate_khz"]==8
    base=[r for r in d if r["face"]=="Full"]
    z=[r for r in d if not r["target"]]
    assert {r["seed"] for r in z}=={23000}
    assert {r["face"] for r in z}=={"Step"}
    assert count(a)==191 and count(a,"target")==187
    lines=[
        "# One spring across six other motions","",
        "![Paired drift and load margin](figures/early.svg)","",
        "The release study chose Early for the stick tool. Here the other",
        "six assisted motions keep their 21 mm/s opening command.",
        "Changing only the spring from Middle to Early recovers two",
        "trials. One assisted rack load still slips above 10 mm. Four",
        "more miss the tighter 8 mm design target. All five start with",
        "the 220 mm plate in the same tray and the 14 mm stepped pad.","",
        "## Matched development set","",
        "| Motion | F38h | Middle | Early | Early + target | Peak drift (mm) | Spring margin (N) | Shaft margin (mm/s) | Slide margin (mm/s) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for t in NAMES:
        u=[r for r in a if r["task"]==t]
        assert len(u)==32
        lines.append(f'| {t} | {count(u,"base_passed")}/32 | {count(u,"previous")}/32 | {count(u)}/32 | '
                     f'{count(u,"target")}/32 | {high(u,"slip_mm"):.3f} | {low(u,"spring_margin_N"):.3f} | '
                     f'{low(u,"shaft_margin_mm_s"):.3f} | {low(u,"slider_margin_mm_s"):.3f} |')
    lines+=["","Margins use 36 N and 40 mm/s as limits. Counts include 24 starts",
        "per row at 4 kHz with M, E and A commands, plus the eight M repeats",
        "at 8 kHz. Mechanical checks assume a known world. E adds tracking",
        "and A uses the existing limited checks. The 8 mm target applies",
        "only to plate transfers. Hardware and starting aids are unchanged.",
        "Level and Bevel use the assumed Swiffer. Sink still uses a stationary",
        "washing implement. No end-to-end or held-out household trials here.","",
        "| Changed or failed record | F38h | Middle | Early | Clock (kHz) |",
        "|---|---|---|---|---:|"]
    for r in a:
        if r["changed"] or r["base_changed"] or not r["passed"]:
            names=[r[k] or "pass" for k in ("base_events","prior_flags","events")]
            lines.append(f'| {r["id"]} | {" | ".join(names)} | {r["rate_khz"]} |')
    t=worst
    u=next(r for r in d if r["index"]==t["index"] and r["rate_khz"]==4)
    lines+=["","## What changes under the plate","",
         f'The full pad peaks at {high(base,"slip_mm"):.3f} mm across {len(base)} transfers.',
         f'The nearest modeled guide bound over all plates is {low(d,"lower_mm"):.3f} mm.',
         f'In {t["id"]} the smaller vertical span starts at',
         f'{t["first_span_mm"]:.3f} mm and averages {t["first_half_span_mm"]:.3f} mm over the first five',
         f'samples. Drift is only {t["first_half_slip_mm"]:.3f} mm at {t["first_half_s"]:.3f} s.',
         f'It reaches {t["slip_mm"]:.3f} mm at {t["peak_s"]:.3f} s and the span shrinks to',
         f'{t["peak_span_mm"]:.3f} mm. Both sides together supply {t["max_drift_pad_N"]:.2f} N on the',
         f'pad, {t["max_drift_strip_N"]:.2f} N on the strip and {t["max_drift_nose_N"]:.2f} N on the nose.',
         f'The integrated relative contact path to peak is {t["abs_path_mm"]:.3f} mm.',
         'The measured motion is consistent with relative sliding even',
         'though the normal loads and initial span appear substantial.',
         f'The 4 kHz match reaches {u["slip_mm"]:.3f} mm. The peak changes by',
         f'{t["slip_mm"]-u["slip_mm"]:.3f} mm with the integration clock alone.',
         'This bounds what can be inferred from simulated pad contact.',
         'Test a larger supporting heel and repeat at both clocks. Withhold',
         'a common hand choice until it also passes free cloth work.',"",
         "Every span uses only contact sites above 0.05 N and takes the",
         "smaller side. The first five samples fall within 0.5 s of grasp",
         "on an absolute 100 ms grid. The marker in panel D is the actual",
         "sampled peak, which can occur between plotted timestamps. The",
         "relative path uses the independent 5 ms carry observer. It does",
         "not replace the full displacement test. Interrupted starts appear",
         "separately. The source comparison includes earlier calibration",
         "records for choosing the bus, valve and spring.","",
         "[192 matched rows](early.csv) include timer checks, all changed",
         "flags and both earlier IDs. [64 carries](early_rim.csv) include",
         "normal forces, travel and contact span at start, peak and end.","",
         "```sh",g["earlyrack"][50]["replay"],"python -m scripts.early_report","```","",
         *sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        motions,contacts=results(g)
        write_table(E/"early.csv",motions)
        write_table(E/"early_rim.csv",contacts)
        style()
        plot(g)
        (E/"early.md").write_text(report(g))
