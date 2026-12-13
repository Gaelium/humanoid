"""F39a–b. Component calculations distinct from both simulation and bench data."""
from robot import hub_cell as cell,hub_calibration as cal
from robot.run import clean
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.hub_trials import cases,pick
from scripts.hub_refine import cases as next_cases,choose
import numpy as np

INPUTS="hubcell hubcal"
LOADS=("probe","light","work","limit")


def check(record,command,model):
    assert command==record["initial"]
    repeat={}
    model.solve(command,repeat)
    for k,v in clean(repeat).items():
        assert record[k]==v,(record["id"],k)


def results(g):
    normal,curves=[],[]
    for c,r in zip(cases(),g["hubcell"],strict=True):
        check(r,c,cell)
        m=r["metrics"]
        a,b=m["arm_mm"]
        row=dict(id=r["id"],ordinal=r["case"],first=c["first"],second=c["second"],wire=c["wire"],
                 method=c["method"],low_mm=a,high_mm=b,passed=not r["events"],events=" ".join(r["events"]),
                 corners=m["corners"],acceptable=m["acceptable"])
        for k in ("nominal","lower","upper","misses"):
            row.update({k+"_"+j:v for j,v in m[k].items()})
        normal.append(row)
    for c,r in zip(next_cases(g),g["hubcal"],strict=True):
        check(r,c,cal)
        base=normal[c["control"]]
        m=r["metrics"]
        assert m["control"]["passed"]==base["acceptable"]
        for label,d in zip(("control","ideal",*cal.ERRORS),[m["control"],m["ideal"],*m["bounds"]],strict=True):
            row=dict(id=r["id"],original=base["id"],ordinal=base["ordinal"],test=label,
                     passed=d["passed"],over=d["over"],geometry=m["bad_geometry"],table=m["bad_table"],
                     spacing_mm=m["spacing_mm"],smallest_um=m["smallest_um"],limiting_N=m["limiting_N"],
                     corner=m["corner"],signs=" ".join(map(str,m["signs"])))
            for i,key in enumerate(LOADS):
                for name in ("lo_N","hi_N","met"):
                    row[key+"_"+name]=d[name][i]
                row[key+"_capacity_um"]=m["capacity_um"][i]
            curves.append(row)
    return normal,curves


def selected(g):
    best=pick(g["hubcell"])
    winner=choose(g["hubcal"])
    assert best["case"]==winner["initial"]["control"]==22
    return best,winner


def plot(g):
    r,s=selected(g)
    m,b=r["metrics"],s["metrics"]
    fig,axs=plt.subplots(2,2,figsize=(11.4,8.4))
    fig.subplots_adjust(left=.089,right=.973,bottom=.13,top=.837,hspace=.56,wspace=.3)
    fig.suptitle("A spring that fits still needs calibration",x=.049,ha="left",y=.973,fontsize=18,weight="bold")
    fig.text(.049,.897,"Static calculation   /   10 mm pitch radius   /   36 layouts   /   128 tolerance and friction combinations per layout",fontsize=10.5)
    ax=axs[0,0]
    x,y,lo,hi=np.array(m["curve"]).T
    keep=x<=2.9
    ax.fill_between(x[keep],lo[keep],hi[keep],color="#cde9e3",label="Corners")
    ax.plot(x[keep],y[keep],color=COLORS[0],lw=2,label="Stock")
    f=np.linspace(0,40,256)
    ax.plot([cell.extension(v) for v in f],f,color=COLORS[1],ls="--",label="Ideal")
    ax.set_xlabel("Equivalent travel (mm)")
    ax.set_ylabel("Force per side (N)")
    ax.set_title("A    Two springs on one rotating disk",loc="left")
    ax.legend(frameon=False,loc="upper left",fontsize=9)
    top=ax.secondary_xaxis("top",functions=(lambda v:v*18/np.pi,lambda v:v*np.pi/18))
    top.set_xticks([0,4,8,12,16])
    top.tick_params(labelsize=8)
    top.xaxis.set_major_formatter(lambda x,p:f"{x:g}°")
    ax.title.set_position((0.,1.15))
    ax=axs[0,1]
    for p,idx in enumerate((False,True)):
        subset=[q["metrics"] for q in g["hubcell"] if (not q["events"])==idx]
        ax.scatter([j["nominal"]["outer_mm"] for j in subset],[j["nominal"]["extension_mm"] for j in subset],
                   s=40,alpha=.85,c=COLORS[1-p],marker=("x","o")[p],label=("Miss","Pass")[p])
    ax.axvline(cell.RADIUS,ls=":",c="#627b93")
    ax.axhline(2.90,ls=":",c="#627b93")
    ax.scatter([m["nominal"]["outer_mm"]],[m["nominal"]["extension_mm"]],marker="o",
               edgecolor="#102a39",facecolor="none",s=110,label="Selected")
    ax.set(xlabel="Swept radius (mm)",ylabel="Travel at 36 N (mm)")
    ax.set_title("B    Nominal fit and stroke",loc="left")
    ax.legend(frameon=False,ncol=1,loc="center left",bbox_to_anchor=(0,.66),fontsize=8)
    ax=axs[1,0]
    y=np.arange(4)
    for i,name in enumerate(("Original","Calibrated","Plus 25 µm")):
        d=[b["control"],b["bounds"][0],b["bounds"][2]][i]
        a,q=[100.*(np.array(d[k])/cell.STOPS-1.) for k in ("lo_N","hi_N")]
        ax.hlines(y+.19*(i-1),a,q,color=COLORS[(1,0,2)[i]],lw=3,label=name)
    ax.scatter(100*np.array(cell.TOL),y,marker="|",s=400,color="#233744")
    ax.scatter(-100*np.array(cell.TOL),y,marker="|",s=400,color="#233744")
    ax.set_yticks(y,[f"{n:g} N" for n in cell.STOPS])
    ax.set_xlabel("Deviation from requested force (%)")
    ax.set_title("C    Each bar spans all corners",loc="left")
    ax.legend(frameon=False,loc="upper center",bbox_to_anchor=(.5,-.22),ncol=3,fontsize=8)
    ax=axs[1,1]
    ax.barh(y,b["capacity_um"],height=.5,color=[COLORS[1],COLORS[4],COLORS[4],COLORS[4]])
    ax.set_yticks(y,[f"{n:g} N" for n in cell.STOPS])
    ax.set(xlabel="Additional travel error (µm)",xlim=(0,138))
    ax.set_title("D    Accuracy remaining after calibration",loc="left")
    for j,t in enumerate(b["capacity_um"]):
        ax.text(t+2.,j,f"{t:.1f}",va="center")
    fig.text(.048,.018,"The black ticks mark the force limits. Geometry and tolerance checks exclude bearing friction, wear, jaw dynamics and sensing lag.",fontsize=9)
    save(fig,"hub")

def report(g):
    r,s=selected(g)
    m,b=r["metrics"],s["metrics"]
    a=m["nominal"]
    c=m["upper"]
    note=["# Can a pair of stock springs reproduce the grip curve?","",
          "![Nominal response and calibration sensitivity](figures/hub.svg)","",
          "## F39a · static layout","",
          "Eight of 36 nominal combinations pass. None passes every",
          "uncalibrated tolerance case. The closest uses two opposing",
          "LCM055B 05 M springs at 14.55 mm and two LCM080B 02 M",
          "springs at 17.90 mm, with only one from each pair active",
          "per direction. The letter M specifies plated music wire.",
          "The catalog rates for this geometry are 2.24 and 18.38 N/mm.",
          "Keep water away from the assembly. Neither life nor corrosion",
          "resistance has been established.","",
          "A pin follows the angle of the input disk relative to the",
          "output disk. Each pin pushes against a flat follower.",
          "At pitch radius R, relative travel x gives θ = x/R. In each",
          "channel, pin radius r gives compression equal to the positive",
          "part of r sin θ minus the tangential gap. Multiply by spring",
          "rate and the arm r(cos θ ± μ sin θ), sum both torques and",
          "divide by 2R to obtain the equivalent reaction per jaw.",
          "The two plungers act on opposite sides. Their torques add",
          "and their side forces oppose. Relative rotation is symmetric.",
          "Nominal μ is zero. The sign changes with sliding direction.",
          "Linear radii come from the small-angle rates. Matched radii",
          "fit the [ideal profile](knee.md) at 2.3 and 36 N, then round",
          "to 0.05 mm before evaluating the same nonlinear law.","",
          "The outside radius includes a 4.90 mm channel, 1.5 mm pin",
          "radius, 1 mm follower and 1 mm enclosing web. Free lengths",
          "are 12.50 and 8.00 mm. Use 30 µm equivalent play after",
          "adjustment and 1.545 mm secondary engagement. At each",
          "nominal layout check 128 combinations of ±10% spring rates,",
          "±0.05 mm pin radii, ±15 µm equivalent play error, ±25 µm",
          "secondary setting error and both signs of μ = 0.10. Only",
          "one sign is independent per stroke. Eight nominal passes",
          "are shown below. The [full table](hub.csv) includes both",
          "metals, all misses and all tolerance extrema. A passing row",
          "in the run ledger is a nominal result only.","",
          "| Case | Method | LCM055B / 080B | Arms mm | Radius mm | Stroke at 36 N | Max compression % | Corners / 128 |",
          "|---|---|---|---|---:|---:|---:|---:|"]
    for row in g["hubcell"]:
        if row["events"]:
            continue
        config,obs=row["initial"],row["metrics"]
        d=obs["nominal"]
        note.append(f"| {row['case']} | {config['method']} | {config['first'][-2:]} / {config['second'][-2:]} | "
                    f"{obs['arm_mm'][0]:.2f} / {obs['arm_mm'][1]:.2f} | {d['outer_mm']:.3f} | "
                    f"{d['extension_mm']:.3f} | {100*d['compression']:.1f} | {obs['acceptable']} |")
    note+=["",f"Case 22 ({r['id']}) reaches 36 N in {a['extension_mm']:.3f} mm",
           f"nominally and up to {c['extension_mm']:.3f} mm at the tested corners. Maximum",
           f"compression reaches {100*c['compression']:.1f}% of the free-to-solid interval.",
           f"At the 3 mm stop there is at least {m['lower']['bind_mm']:.3f} mm before solid.",
           "The largest individual pin force, net side load and near",
           f"bearing reaction through 36 N are {c['pin_N']:.1f}, {c['radial_N']:.1f} and {c['bearing_N']:.1f} N.",
           f"Using a {cell.CONTACT_X} mm load plane and bearing centers at",
           f"{cell.BRG_X[0]} and {cell.BRG_X[1]} mm gives a large overhang multiplier.",
           "For an initial screen compare with half the static rating",
           f"({.5*cell.STATIC_N:.1f} N). A shielded bearing does not waterproof a hand.",
           f"Worst radius {c['outer_mm']:.3f} mm leaves only {25.4-c['outer_mm']:.3f} mm",
           "to the provisional radial limit. Verify the swept housing,",
           "mounting plates, spring retention and protruding fasteners.",
           "The calculation omits rack imbalance, rolling friction, impact,",
           "servo bearing capacity, backlash outside the joint and fatigue.","",
           "## F39b · calibration of the same cartridges","",
           "On each assembly, sweep rising and falling equivalent loads",
           "of 0.8, 1.6, 2.7, 3.1, 6, 14, 24, 30 and 32 N. Use the mean",
           "travel at each point and interpolate to the four other loads.",
           "A measured calibration is represented here by bounded inputs",
           "of ±0.10 N and ±0.015 mm. The response is monotone on each",
           "stroke, and the interpolation weights are nonnegative.",
           "Evaluate both extremes at each score point, including a",
           "further travel error of both signs. Only two cartridges",
           "clear every package and calibrated static check before adding",
           "execution error. The other six still lack stroke or compression",
           "margin at one or more corners. The [calibration table](hub_calibration.csv)",
           "gives geometry misses, all four force ranges and counts.","",
           "| Case | Prior | Ideal | Bounded | ±12.5 µm | ±25 µm | ±50 µm | Travel allowance µm |",
           "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for row in g["hubcal"]:
        obs=row["metrics"]
        counts=" | ".join(str(d["passed"]) for d in [obs["control"],obs["ideal"],*obs["bounds"]])
        note.append(f"| {row['initial']['control']} | {counts} | {obs['smallest_um']:.2f} |")
    note+=["","All counts are out of 128. Bounded includes gauge error.",
           "Travel allowance only concerns force and excludes any",
           "additional drive, shift or play errors. The selected candidate",
           f"is case 22 ({s['id']}). No corners breach 36 N at the",
           "31.5 N request after calibration even with ±50 µm travel",
           "error. At that uncertainty every corner misses the 1.07",
           "and 20 N precision limits.","",
           "| Request | Original N | Calibrated N | ±25 µm N | ±50 µm N | Allowed error µm |",
           "|---|---|---|---|---|---:|"]
    for j,load in enumerate(cell.STOPS):
        bars=" | ".join(f"{d['lo_N'][j]:.2f}–{d['hi_N'][j]:.2f}" for d in
                        (b["control"],b["bounds"][0],b["bounds"][2],b["bounds"][3]))
        note.append(f"| {load:g} N | {bars} | {b['capacity_um'][j]:.2f} |")
    note+=["","The force gates use ±20% at 1.07 and 2.3 N, ±10% at 20",
           "and 31.5 N, plus the 36 N cap. A 100 µm encoder rounding",
           "error can already reach ±50 µm. The motor's 4,096 positions",
           "per turn contribute another 15.34 µm increment at 10 mm",
           "radius. These errors need a dynamic experiment with actual",
           "feedback and independent loads. The tolerance count is a",
           "stress test with assumed bounds, without a probability model.",
           "A static calculation cannot qualify tools or cloth.","",
           "## Sources and reproduction","",
           "See the Lee Spring [primary](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=128)",
           "and [secondary tables](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=129)",
           "and the [SMB bearing sheet](https://www.smbbearings.com/firebrick/ckeditor/plugins/upload/Uploads/Documents/bearingpdfs/MR126ZZ-miniature-bearing-6x12x4mm.pdf).",
           "Catalog parameters were transcribed for these six parts.",
           "The stainless comparison uses the catalog's 5/6 rate factor.",
           "The provisional 80% compression screen is a project choice.",
           "No catalog life or delivery claim is inferred. The Lee PDF",
           f"digest is `{cell.ORIGIN}`.","",
           "Run `python -m scripts.hub_trials`, then the hubcell batch.",
           "Follow with `python -m scripts.hub_refine`, the hubcal batch",
           "and `python -m scripts.hub_report`. Both use the default",
           "environment. Each table build recalculates the static inputs.",""]
    return "\n".join(note+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        g=groups(INPUTS)
        a,b=results(g)
        write_table(E/"hub.csv",a)
        write_table(E/"hub_calibration.csv",b)
        plot(g)
        (E/"hub.md").write_text(report(g))
