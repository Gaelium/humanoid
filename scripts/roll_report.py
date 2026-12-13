"""F40g. Position of the plate before approach under unchanged rack commands."""
from itertools import combinations

import numpy as np
from robot.storage import Budget
from scripts import outbound_trials
from scripts.cloth_report import E,groups,sources,save,style,plt,COLORS,write_table

INPUTS="covercheck outbound"
TABLES=("outbound","rollpairs","rollrange")
LAWS=(None,0.,.1,.5)
LEGEND=("4D original","6D zero input","6D 0.10 mm","6D 0.50 mm")
REGIONS=("rack","wellstop-1","wellstop1")


def law(c):
    return c.get("outbound")


def hz(c):
    return round(1./c["dt"])


def match(c):
    return c["matched_case"],hz(c)


def observed(row,prior):
    c,m=row["initial"],row["metrics"]
    value=law(c)
    actual=.10 if value is None else max(value,.01)
    j=LAWS.index(value)
    assert not row["events"] and row["outcome"]=="pass"
    assert c["build_mass"]=="guard" and c["radius"]==.110
    assert m["check_s"]==m["trace"][-1][0] and abs(m["duration_s"]-m["check_s"]-.24)<.00001
    assert set(m["stages"])=={"dooropen","rackout"}
    assert all(q["acquired"] for q in m["stages"].values())
    assert all(k in REGIONS and d==(4 if j==0 else 6) and f==actual and count>0
               for k,d,f,count in m["contacts"])
    assert set(q[0] for q in m["contacts"])==set(REGIONS)
    if not j:
        a=prior["metrics"]
        assert row["assets_sha256"]==prior["assets_sha256"]
        assert prior["initial"]==dict({k:v for k,v in c.items() if k!="outbound"},cover_probe=True)
        for key in ("correction_mm","center_error_mm","reference_radius"):
            assert a[key]==m[key]
        assert {k:a["stages"][k] for k in m["stages"]}==m["stages"]
        assert m["checked_frame"]==a.get("checks",{}).get("rackout",{}).get("frame_sha256")
    assert bool(m["checked_frame"])==(c["mode"]=="A")
    trace=np.array(m["trace"])
    np.testing.assert_allclose(np.diff(trace[:,0]),np.where(trace[:-1,0]<30.,.05,.01),atol=1.e-7,rtol=0.)
    np.testing.assert_allclose(trace[:,2],trace[:,1]+trace[:,3],rtol=0.,atol=.000002)
    np.testing.assert_allclose(trace[:,6]-trace[:,7],trace[:,8],rtol=0.,atol=.000002)
    np.testing.assert_allclose(trace[-1,1:4],[m[k] for k in ("rack_mm","plate_mm","relative_mm")])
    assert np.max(trace[:,9])<8
    delta=m["correction_mm"][0]-sum(m[k] for k in ("rack_mm","relative_mm","sensing_mm"))
    assert abs(delta)<=.01
    counts={k:n for k,_,_,n in m["contacts"]}
    first=m["first_contact_s"]
    start=trace[abs(trace[:,1]-trace[0,1])>=.10,0][0]
    mask=(abs(trace[:,6])>=1.)& (trace[:,9]==1)
    assert mask.any()
    return dict(id=row["id"],matched=prior["id"],law=LEGEND[j],mode=c["mode"],khz=hz(c)//1000,
                dimension=4 if j==0 else 6,rolling_input_mm=value,
                friction_slot_mm=actual,active_mm=actual if j else None,observations=len(trace),
                stage_s=m["duration_s"],check_s=m["check_s"],command_s=m["rackout"]["move_s"],motion_s=start,
                rack_mm=m["rack_mm"],dish_mm=m["plate_mm"],relative_mm=m["relative_mm"],
                sensing_mm=m["sensing_mm"],adjust_mm=m["correction_mm"][0],residual_mm=round(delta,6),
                relative_min_mm=m["relative_min_mm"],relative_max_mm=m["relative_max_mm"],
                first_left_s=first["wellstop-1"],first_right_s=first["wellstop1"],
                left_points=counts["wellstop-1"],right_points=counts["wellstop1"],deck_points=counts["rack"],
                peak_rack_mm_s=m["peak_rack_mm_s"],peak_relative_mm_s=max(abs(trace[:,6])),
                peak_radius_mm_s=max(abs(trace[:,7])),moving_deck=int(mask.sum()),
                median_abs_proxy_mm_s=np.median(abs(trace[mask,8])),peak_abs_proxy_mm_s=max(abs(trace[:,8])),
                identical_law=j==0,depth_sha256=m["checked_frame"])


def compare(row1,row2):
    a,b=(r["metrics"] for r in (row1,row2))
    x,y=(np.asarray(m["trace"]) for m in (a,b))
    np.testing.assert_array_equal(x[:,0],y[:,0])
    assert a["rackout"]==b["rackout"]
    t=x[:,0]
    z=abs(x[:,3]-y[:,3])
    prior=t<a["rackout"]["move_s"]
    k=np.flatnonzero(z>=1.)
    first=t[k[0]] if k.size else None
    move=min(q[abs(q[:,1]-q[0,1])>=.10,0][0] for q in (x,y))
    stop=min(m["first_contact_s"][s] for m in (a,b) for s in REGIONS[1:])
    c=row1["initial"]
    assert law(c)==law(row2["initial"]) and c["mode"]==row2["initial"]["mode"]
    delta=abs(a["plate_mm"]-b["plate_mm"])
    return dict(id=row1["id"],pair=row2["id"],mode=c["mode"],law=LEGEND[LAWS.index(law(c))],
                low_khz=hz(c)//1000,high_khz=hz(row2["initial"])//1000,
                early_mm=max(z[prior]),during_mm=max(z[~prior]),max_rack_mm=max(abs(x[:,1]-y[:,1])),
                first_s=first,after_move=None if first is None else bool(first>move),
                after_stop=None if first is None else bool(first>stop),max_time_s=t[z.argmax()],
                final_mm=delta,relative_mm=z[-1],observed_mm=abs(a["correction_mm"][0]-b["correction_mm"][0]),
                within_mm=delta<=1.)


def results(g):
    priors={match(r["initial"]):r for r in g["covercheck"] if r["initial"]["build_mass"]=="guard"}
    trials=g["outbound"]
    assert [r["initial"] for r in trials]==list(outbound_trials.cases())
    rows=[observed(r,priors[match(r["initial"])]) for r in trials]
    pairs=[]
    for j in range(0,len(rows),3):
        for a,b in combinations(trials[j:j+3],2):
            pairs.append(compare(a,b))
    for j in range(0,len(rows),6):
        for k in (j,j+1,j+2):
            a,b=trials[k],trials[k+3]
            assert a["metrics"]["trace"]==b["metrics"]["trace"]
            assert a["metrics"]["contacts"]==b["metrics"]["contacts"]
    spans=[]
    for key,labels in (("law",LEGEND),("khz",(4,8,16))):
        for v in labels:
            for mode in ("E","A"):
                group=[t for t in rows if t[key]==v and t["mode"]==mode]
                assert len(group)==(3 if key=="law" else 4)
                a={f:float(np.ptp([r[f] for r in group]))
                   for f in ("rack_mm","dish_mm","relative_mm","sensing_mm","adjust_mm")}
                spans.append(dict(constant=key,setting=v,mode=mode,**a,
                                  stable=a["dish_mm"]<=1. if key=="law" else None))
    return rows,pairs,spans

def plot(g,tables):
    rows,pairs,spans=tables
    style()
    fig,axs=plt.subplots(2,2,figsize=(12.4,7.6))
    fig.subplots_adjust(left=.081,right=.969,bottom=.101,top=.828,hspace=.49,wspace=.245)
    fig.suptitle("The plate rolls before the hand reaches it",fontsize=18,weight="bold",x=.04,y=.986,ha="left")
    fig.text(.04,.918,"Assisted lower rack  /  220 mm plate  /  24 simulated withdrawals  /  identical commands",size=11)
    a,b,c,d=axs.ravel()
    for ax,title in zip(axs.ravel(),("A   Original plate position relative to the rack",
                        "B   Spread between the three clocks",
                        "C   Plate position at the pickup observation",
                        "D   Plate velocity on the original 4 kHz path"),strict=True):
        ax.set_title(title,loc="left",pad=10,fontsize=11)
        ax.grid(axis="y",alpha=.2)
    for i in range(4):
        r=np.array([p["metrics"]["trace"] for p in g["outbound"][6*i:6*i+3]])
        if not i:
            for j,x in enumerate(r):
                a.plot(x[:,0],x[:,3],color=COLORS[j],label=f"{4*2**j} kHz",lw=1.45)
            a.axvline(rows[0]["first_right_s"],ls=":",color="#516679")
            a.text(35.33,-10.5,"First stop",fontsize=9)
            d.plot(r[0,:,0],r[0,:,6],c=COLORS[2],lw=1.65,label="Deck relative")
            d.plot(r[0,:,0],r[0,:,7],c="#d58b23",lw=1.15,ls="--",label="Radius × pitch rate")
            d.plot(r[0,:,0],r[0,:,8],c=COLORS[0],lw=1.,label="Difference")
        b.plot(r[0,:,0],np.ptp(r[:,:,3],axis=0),lw=1.35,color=COLORS[i],label=LEGEND[i])
        for j in range(3):
            t=rows[i*6+j]
            c.scatter(t["dish_mm"],i+(j-1)*.20,c=COLORS[j],s=39,marker="o")
    a.set(ylabel="Relative X (mm)",ylim=(-16.,16.))
    b.axhline(1.,lw=1.,color="#445766",ls="--")
    b.legend(loc="upper left",frameon=False,ncol=2,fontsize=8.5)
    b.set(ylabel="Range in relative X (mm)",ylim=(-1.,33.))
    d.legend(fontsize=8.5,loc="lower right",ncol=2,frameon=False)
    d.set(ylabel="X speed or proxy (mm/s)",ylim=(-74.,51.))
    c.axvline(0.,lw=.7,color="#657582")
    c.set(yticks=range(4),yticklabels=("4D","6D zero","6D 0.10","6D 0.50"),
          ylim=(3.5,-.5),xlim=(-16,18),xlabel="Underlying X error at 43.28 s (mm)")
    for ax in (a,b,d):
        ax.set(xlabel="Time in cycle (s)",xlim=(34.,43.32))
    fig.legend(*a.get_legend_handles_labels(),loc="upper left",bbox_to_anchor=(.034,.906),
               frameon=False,ncol=3,fontsize=9)
    save(fig,"outbound")


def report(g,tables):
    rows,pairs,spans=tables
    before=max(r["early_mm"] for r in pairs)
    first=[r["first_s"] for r in pairs if r["first_s"] is not None]
    assert all(q["after_stop"] and q["after_move"] for q in pairs if q["first_s"])
    assert all(q["motion_s"]==34.55 and q["command_s"]==34.22 for q in rows)
    assert all(q["check_s"]==43.28 and q["stage_s"]==43.52 for q in rows)
    out=["# Where did the rack pickup move?","",
         "F40g · A moving lower rack, one supported 220 mm plate, the full",
         "robot and the existing door and bar aids. These 24 prefixes stop",
         "before pickup. All finish both stages. None counts as a transfer.","",
         "The original plate moves from −8.74 to +15.74 mm in X at the",
         "observation as the clock changes. The rack itself varies by",
         f"only {spans[0]['rack_mm']:.3f} mm. The simulated camera adds up to",
         f"{max(abs(t['sensing_mm']) for t in rows):.6f} mm of error in these starts.",
         "The largest rolling length is the only hypothesis meeting the",
         "1 mm position agreement check across all three rates. This",
         "observation gives no reason to assign it to a real dishwasher.","",
         "![Split between rack movement and plate motion](figures/outbound.svg)","",
         "## Decompose the adjustment","",
         "Use X relative to the nominal pickup origin. For tracking E and",
         "synthetic depth A the underlying state traces and contact counts",
         "are identical at all 12 matched conditions. The difference in the",
         "last column is from sensing. The camera only informs the next",
         "motion. For each record X adjustment equals rack error plus",
         "relative plate offset plus sensor error to within",
         f"{max(abs(t['residual_mm']) for t in rows):.6f} mm using the rounded fields.","",
         "| Law | kHz | Rack mm | Relative mm | True X mm | Depth error mm | Depth X mm |",
         "|---|---:|---:|---:|---:|---:|---:|"]
    for j in range(4):
        for k in range(3):
            a,b=rows[6*j+k],rows[6*j+k+3]
            out.append(f"| {a['law']} | {a['khz']} | {a['rack_mm']:.3f} | {a['relative_mm']:.3f} | "
                       f"{a['dish_mm']:.3f} | {b['sensing_mm']:.3f} | {b['adjust_mm']:.3f} |")
    out+=["","## Clock and contact sensitivity","",
          "Each prefix matches the original start, mass and controller.",
          "The six original-law cases also reproduce the complete asset hash,",
          "adjustment, both stage results and any depth frame hash from F40c.",
          "The repeated laws keep tangential and torsional friction fixed.",
          "All sampled active deck and stop contacts have the requested",
          "[MuJoCo dimension](https://mujoco.readthedocs.io/en/3.3.7/computation/index.html).",
          "In 4D the stored 0.10 mm rolling slot is inactive. In 6D, entering",
          "zero gives 0.010 mm in active contacts. The other two lengths",
          "appear unchanged. Zero input is a joint test of the added contact",
          "directions and coefficient floor.","",
          "| Contact | True X range mm | Relative range mm | Rack range mm | First 1 mm split | Within 1 mm at check |",
          "|---|---:|---:|---:|---:|---|"]
    for q in spans:
        if q["constant"]=="law" and q["mode"]=="E":
            times=[r["first_s"] for r in pairs if r["law"]==q["setting"] and r["first_s"] is not None]
            timing=f"{min(times):.2f} s" if times else "None"
            out.append(f"| {q['setting']} | {q['dish_mm']:.3f} | {q['relative_mm']:.3f} | {q['rack_mm']:.3f} | "
                       f"{timing} | {'Yes' if q['stable'] else 'No'} |")
    by=[q for q in spans if q["constant"]=="khz" and q["mode"]=="E"]
    out+=["","Across laws the true position spans "+", ".join(f"{r['dish_mm']:.3f}" for r in by)+" mm",
          "at 4, 8 and 16 kHz respectively. All times use the recorded 50 ms",
          "grid before 30 s and 10 ms thereafter. The motion command starts",
          "at 34.22 s. Rack movement first exceeds 0.10 mm at 34.55 s.",
          f"Before the command all compared relative positions differ by ≤{before+.000001:.6f} mm.",
          f"The first 1 mm differences at {min(first):.2f}–{max(first):.2f} s are all after first",
          "stop contact. This sequence alone cannot attribute the split to",
          "a particular impact, collision law or perturbation.","",
          "On sampled deck-only contacts moving at least 1 mm/s relative to",
          "the rack, the largest per-run median absolute difference between",
          f"relative X speed and radius times pitch rate is {max(q['median_abs_proxy_mm_s'] for q in rows):.4f} mm/s.",
          "That proxy is consistent with substantial rolling. Tilt and contact",
          "point changes can bias it. The peak difference includes the stops.",
          "Counts describe active contact points at the sampled times, not",
          "the number of impacts.","",
          "## Next discriminating measurement","",
          "Keep the earlier return decisions. Compare different slide and",
          "rolling laws on the same prescribed rack history. A real test",
          "should track a marked unbreakable plate and its rack separately",
          "during an ordinary manual withdrawal. Include free roll before",
          "contact and direction reversal after the first stop. Measure",
          "repeat variation and the actual supports. Do not select the",
          "simulator coefficient by whether pickup succeeds.","",
          "```bash",g["outbound"][0]["replay"],g["outbound"][20]["replay"],
          "python -m scripts.roll_report","```","",
          "[Each observation](outbound.csv) · [All rate pairs](rollpairs.csv) ·",
          "[Sensitivity ranges](rollrange.csv) · [Observer](../robot/rack_observation.py)","",
          *sources(g),""]
    return "\n".join(out)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        tables=results(g)
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        (E/"outbound.md").write_text(report(g,tables))
        plot(g,tables)
