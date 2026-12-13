"""F35b. Reconstruct the first contacted triangle separately from pressure samples."""
import numpy as np

from robot.storage import Budget
from robot.section_depth import slack
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources,perf,device_report
from scripts.face_bounds import bounds,spread
from scripts.face_trials import cases
from scripts.repeat_report import complete,START_LABELS,STARTS

INPUTS="sumrepeat faceaudit"
SETTINGS=("Original","Faster search","Order 4","Fine mesh")


def results(g):
    data=g["faceaudit"]
    assert [r["initial"] for r in data]==list(cases())
    rows=[]
    checks=[]
    for i,r in enumerate(data):
        c,m=r["initial"],r["metrics"]
        base=g["sumrepeat"][c["matched_case"]]
        equal=base["metrics"]["state_sha256"]==m["state_sha256"]
        if i<4:
            assert r["assets_sha256"]==base["assets_sha256"]
            assert {k:v for k,v in m.items() if k!="crossings"}==base["metrics"]
            assert r["events"]==base["events"] and equal
        if 4<=i<8:
            assert equal and data[i-4]["metrics"]["crossings"]==m["crossings"]
        detail=spread(r)
        assert detail["complete"]==complete(m)
        rows.append(dict(**detail,variant=SETTINGS[i//4],start=STARTS[i%4],source=base["id"],
                         same_states=equal,**perf(r)))
        checks.extend(bounds(r))
    return rows,checks


def plot(g):
    rows,hits=results(g)
    fig,axes=plt.subplots(2,3,figsize=(14.6,8.1))
    fig.subplots_adjust(left=.069,right=.978,bottom=.116,top=.823,hspace=.505,wspace=.235)
    fig.suptitle("Where a pressure sample misses the edge",x=.027,y=.973,ha="left",size=18,weight="bold")
    fig.text(.028,.895,"Loose cloth   /   No fixtures   /   Guided hands   /   16 runs   /   R8 face or locked 18 mm drum   /   RTX 4070 Laptop")
    for a,key,label,limit in zip(axes.flat[:4],("drift_mm","faces","pressure_kPa","travel_mm"),
                                    ("Pickup drift   ·   mm","Triangle and tip pairs","Peak pressure   ·   kPa","Travel between searches   ·   mm"),
                                    (12.,None,None,.9)):
        a.set_title(label,loc="left",pad=9)
        if limit:
            a.axhline(limit,ls="--",lw=.9,color="#913342")
        for i,r in enumerate(rows):
            x=i%4+(i//4-1.5)*.165
            if r["complete"]:
                a.scatter(x,r[key],color=COLORS[i//4],marker="os^D"[i//4],s=30)
            else:
                a.text(x,.86,"stop",transform=a.get_xaxis_transform(),ha="center",color=COLORS[i//4],fontsize=9)
        a.set_xticks(range(4),["R8 wide","R8 narrow","Lock 5","Lock 1"])
        a.set_xlim(-.46,3.46)
        if key=="drift_mm":
            a.set_yscale("log")
            a.set_yticks([8,12,20,40,80],["8","12","20","40","80"])
            a.minorticks_off()
        if key=="faces":
            a.set_yticks(range(5))
    a=axes[1,1]
    a.set_title("First face   ·   inward slack, mm",loc="left",pad=9)
    events=[e for e in hits if e["faces"]]
    for i,e in enumerate(events):
        a.plot([e["sampled_mm"],e["upper_mm"]],[i,i],lw=1.4,c="#98a5b0")
        a.scatter(e["sampled_mm"],i,facecolors="white",edgecolors=COLORS[2],s=30)
        a.scatter(e["lower_mm"],i,color=COLORS[0],s=30)
        a.plot([e["lower_mm"],e["upper_mm"]],[i,i],lw=2,color=COLORS[0])
    a.set_yticks(range(len(events)),[str(e["case"]) for e in events])
    a.set_ylabel("Case")
    a.invert_yaxis()
    a.axvline(.5,ls="--",color="#913342",lw=.9,zorder=0)
    a.axvline(0,color="#a4bbc3",lw=.65,zorder=0)
    a.set_xlim(-1.43,.65)
    # The limiting edge joins the last two vertices in the saved triangle.
    a=axes[1,2]
    e=g["faceaudit"][1]["metrics"]["crossings"][2]
    assert e["barycentric"][0]==0.
    tri=np.array(e["triangle_mm"])
    t=np.linspace(0.,.54,1000)
    x=tri[1]+t[:,None]*(tri[2]-tri[1])
    a.set_title("Case 1   ·   edge of first triangle",loc="left",pad=9)
    a.axhline(.5,ls="--",color="#913342",lw=.9)
    a.axhline(0,color="#a4bbc3",lw=.65)
    a.plot(t,slack(x,e["half_mm"],e["kind"]),color=COLORS[0],lw=2)
    a.scatter([0.,.5],slack(np.stack([tri[1],(tri[1]+tri[2])*.5]),e["half_mm"],e["kind"]),
              edgecolors=COLORS[2],facecolors="white",s=35,zorder=4)
    a.scatter(e["barycentric"][2],e["lower_mm"],color=COLORS[0],s=40,zorder=3)
    a.set_xlabel("Fraction along edge")
    a.set_ylim(top=.94)
    fig.text(.5,.049,"Original ●    /    Faster search ■    /    Denser pressure ▲    /    Finer mesh ◆    /    Lock 5 and Lock 1 identify drops",
             ha="center",size=9)
    fig.text(.5,.02,"Last two panels   ·   Hollow points are pressure samples, filled points are lower bounds. The depth intervals are smaller than the markers.",
             ha="center",size=9)
    save(fig,"intrusion")


def report(g):
    z,detail=results(g)
    contacts=[e for e in detail if e["faces"]]
    early=[e for e in contacts if e["case"]<4]
    assert len(early)==3 and all(e["tip"]==2 and e["sampled_mm"]<0 for e in early)
    assert "solver" in z[12]["events"] and "input" in z[13]["events"]
    passed=sum(r["passed"] for r in z)
    done=sum(r["complete"] for r in z)
    hits=sum(r["decision"]=="inside" for r in contacts)
    table=[]
    def fmt(x,precision=2):
        return "—" if x is None else f"{x:.{precision}f}"
    for i,r in enumerate(z):
        table.append(f"| {i} | {r['variant']} | {START_LABELS[i%4].split(' ')[0]} {r['start']} | "
                     f"{fmt(r['drift_mm'])} | {fmt(r['retention'])} | {fmt(r['pressure_kPa'],1)} | "
                     f"{fmt(r['travel_mm'],3)} | {fmt(r['faces'],0)} | {r['events'] or 'pass'} |")
    checks=[]
    for a in contacts:
        checks.append(f"| {a['case']} | {a['tip']} | {a['face']} | {a['cross_ms']:.4f} | "
                      f"{a['y_mm']:.6f} | {a['lower_mm']:.6f} | {a['upper_mm']:.6f} | "
                      f"{a['sampled_mm']:.6f} | {fmt(a['pressure_ms'],4)} | {a['decision']} |")
    text=f"""# Spreading and contact at the end of a finger

![Contact audit](figures/intrusion.svg)

**{passed} of {len(z)}** passed all criteria. **{done}** finished.
At the original settings three trials had a cloth triangle
cross the fingertip surface between pressure samples. Two locked rollers cleared the
geometry test with denser contact. Both still exceeded the
12 mm pickup drift limit. This does not qualify a roller.

## F35b · four preserved loose drops

The first four instrumented starts reproduced every previous
metric, state digest, event and asset hash. Moving from a
neighbor search every five steps to every two left all four
sampled states unchanged throughout, including the first
crossing observations. It reduced travel during a search
interval in case 2 from {z[2]['travel_mm']:.3f} to
{z[6]['travel_mm']:.3f} mm, clearing the 0.9 mm gate. The
excess jaw speed and the penetration remained.

The original and faster search use 10 mm spacing, 48 kHz
and order two pressure quadrature. Order four keeps the faster
search and adds contact sites. Fine mesh uses 5 mm, 96 kHz
and order two with that search period in steps. It changes
both time and spatial resolution. This last pair of grids
has nominal pressure spacing 2.5 mm. All use two guided hands
and signed force sums, free cloth and a bare table.

| Case | Change | Hand and original start | Drift mm | Carry fraction | kPa | Search mm | Pairs | Flags |
|---|---|---|---:|---:|---:|---:|---:|---|
{chr(10).join(table)}

R8 on start 2 is 104 mm wide. Start 3 uses a 44 mm R8.
Locked starts 10 and 4 are 44 mm wide and use drops 5 and 1.
Drift is the higher peak 90th percentile of the two hands' patch motion
during pickup through hold. The carry fraction is the smaller
of the two hands' contact fractions during transfer. The [run table](intrusion.csv)
separates later patch motion, end forces, coverage and retreat.
Case 9 lost one grip. In case 12 the solver guard stopped the
fine run by {z[12]["stop_s"]:.2f} s. Its old generic flag can also
indicate excess speed. It has no late scores or complete face
audit. Cases 13 and 15 share the same 95th percentile speed
{z[13]['start_speed']:.5f} m/s at 2 s, above 0.05 m/s.
Case 15 stayed at {z[15]["drift_mm"]:.3f} mm drift and passed
all gates except the unsettled input. Repeat with one more
second in free settling. Preserve the same speed limit.

## A face can enter even when each measured pressure is admissible

At every step test the entire cloth triangle against the
finger eroded by 0.5 mm. Independently bound the greatest
inward slack on the first offending triangle per tip in
double precision, using the saved local coordinates. Evaluate
a point on that triangle for the lower bound. Enclose the
convex body with planes and use a weighted sum of their
slacks for the upper bound. Add tangents until their
difference is at most 0.000011 mm. Allow another 0.0000015 mm
at classification for coordinate and result rounding. These
are mathematical bounds on the saved input. They do not give
the accuracy of the contact law or physical surface.

| Case | Tip | Face | First ms | Local y mm | Lower mm | Upper mm | Sample mm | Point ms | Check |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
{chr(10).join(checks)}

{hits} of {len(contacts)} recorded first entries are confirmed
beyond 0.5 mm by the independent lower bound. Negative slack
only means outside. Sample is the greatest inward slack at
the pressure quadrature sites on the same triangle at that
step, regardless of whether any force was active there.
Point ms marks the first time any sample crossed the threshold
on that tip, including other faces. The first three entries
were near the axial cap at 21.5 mm. In case 8 order four gives
a new entry at the wider cap. The first violating sample is
{z[8]['pressure_ms']-z[8]['first_ms']:.3f} ms later.

The [tip table](intrusion_tips.csv) includes clear tips.
The two order-four roller pickups drifted {z[10]['drift_mm']:.3f}
and {z[11]['drift_mm']:.3f} mm. Fine case 14 drifted
{z[14]['drift_mm']:.3f} mm despite {100*z[14]['coverage']:.2f}%
final coverage. Keep the flat end caps for comparison, round
their edges, and compare at restored and reduced contact
length. Diagnose the solver stop separately.

Rebuild with `python -m scripts.face_trials` and
`python -m scripts.intrusion_report`. Use the 16 scored
faceaudit rows. Sumrepeat supplies four controls.

"""
    return "\n".join([text,*device_report(g["faceaudit"]),"",*sources(g),""])


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        data=groups(INPUTS)
        style()
        rows,tips=results(data)
        write_table(E/"intrusion.csv",rows)
        write_table(E/"intrusion_tips.csv",tips)
        plot(data)
        (E/"intrusion.md").write_text(report(data))
