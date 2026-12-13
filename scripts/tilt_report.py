"""F39y. A ruler-based falsification experiment for a free slide."""
import numpy as np
from robot.storage import Budget
from scripts import slide_cases,rail_release
from scripts.cloth_report import groups,E,sources,style,plt,save,COLORS,write_table

INPUTS="tiltthree tiltfour"


def results(g):
    z=[]
    for a,b,c in zip(g["tiltthree"],g["tiltfour"],slide_cases.cases(),strict=True):
        assert a["initial"]==b["initial"]==dict(slide_cases.COMMON,mode="M",seed=0,**c)
        assert a["assets_sha256"]==b["assets_sha256"]
        for r,version in ((a,"3.3.7"),(b,"4.1.0")):
            assert "MuJoCo-"+version in r["environment"] and not r["events"]
            m=r["metrics"]
            assert m["time_s"]==2.25 and m["peak_error_um"]<10 and m["drag_peak_N"]<.28
            t=np.array(m["samples"])
            assert t.shape==(9,5) and np.array_equal(t[:,0],np.arange(1,10)/4)
            for j,k in enumerate(("native_mm","soft_mm","hard_mm","exact_mm")):
                assert abs(m[k]-(t[-1,j+1]-t[0,j+1]))<1.6e-6
            assert m["hard_mm"]==0. and abs(m["native_mm"]-m["exact_mm"])<=.01
            lo,hi=rail_release.envelope(c["mass_g"],1.,c["angle_deg"],.1,.25,2.25,.02)
            assert lo<m["native_mm"]<hi
            z.append(dict(id=r["id"],case=r["case"],mujoco=version,**c,
                          **{k:v for k,v in m.items() if k!="samples"},min_mm=lo,max_mm=hi))
    return z


def plot(g):
    z=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(11.5,5.2),gridspec_kw=dict(width_ratios=(1,1.48)))
    fig.subplots_adjust(left=.034,right=.96,top=.77,bottom=.196,wspace=.21)
    fig.text(.034,.926,"Would a free carriage remain at rest?",fontsize=15.9,weight="bold")
    fig.text(.034,.864,"Predictions only    /    unpowered guide    /    nominal dry friction 0.28 N    /    110.68 g moving mass",
             fontsize=9.7,color="#435d6d")
    x=np.array([0.,100.])
    h=np.tan(np.radians(10.))*100
    y=20.-h*x/100
    a.plot(x,y,c="#334d5a",lw=5.)
    a.plot([0,0,100],[20,20-h,20-h],c="#819297",lw=1.2,ls="--")
    a.fill_between([24,55],20-h*np.array([.24,.55]),20-h*np.array([.24,.55])+8,color=COLORS[2])
    a.annotate("Gravity",(39,1.),xytext=(39,-11.),ha="center",fontsize=9,color="#344955")
    a.annotate("",(39,-7.),(39,17.),arrowprops=dict(arrowstyle="-|>",lw=1.6,color="#293f52"))
    a.annotate("",(88,15.-h*.0),(58,20.3),arrowprops=dict(arrowstyle="-|>",lw=1.6,color=COLORS[0]))
    a.text(72,24,"Positive travel",fontsize=9,color=COLORS[0],ha="center")
    a.text(6,6.7,"10°",fontsize=11)
    a.set(xlim=(-3,102),ylim=(-25,46),aspect="equal")
    a.set_axis_off()
    a.set_title("A    Incline in both directions",loc="left",fontsize=11)
    b.set_title("B    Motion with the two friction laws",loc="left",fontsize=11)
    for i,deg in enumerate((0,5,10)):
        r=g["tiltfour"][7+2*i]
        q=z[2*(7+2*i)+1]
        assert r["initial"]["angle_deg"]==deg and q["id"]==r["id"]
        table=np.array(r["metrics"]["samples"])
        x=np.r_[0,table[:,0]]
        y=np.r_[0,table[:,1]]
        color=COLORS[(2,0,1)[i]]
        b.plot(x,y,c=color,lw=2,marker="o",ms=3.4)
        label=f'{deg}°   {q["native_mm"]:.2f} mm' if deg else "Level or hard law"
        b.text(2.31,y[-1],label,c=color,fontsize=8.8,va="center")
    for t in (.25,2.25):
        b.axvline(t,c="#5e737e",ls=":",lw=1)
    b.set(xlim=(-.045,3.04),ylim=(-.18,3.83),xlabel="Time from release (s)",ylabel="Position (mm)",
          xticks=[0,.25,.75,1.25,1.75,2.25],yticks=range(4))
    fig.text(.034,.049,"Read displacement between dotted lines. Labels give the difference over two seconds. Reverse the inclination for the opposite direction.",fontsize=8.9,color="#435d6d")
    save(fig,"tilt")


def report(g):
    z=results(g)
    assert all(a["native_mm"]==b["native_mm"] for a,b in zip(z[::2],z[1::2],strict=True))
    lines=["# F39y · a passive check for slide creep","",
        "![Predicted slide travel](figures/tilt.svg)","",
        "At 5° of inclination the hard law predicts zero travel.",
        "Finite impedance gives more than 1.5 mm even on the",
        "lighter assembly. A passive, captive carriage filmed beside",
        "a stationary scale could distinguish those predictions.",
        "No physical trial was performed.","",
        "## Signed travel from 0.25 to 2.25 s","",
        "Positive direction only below. Reverse the slope to test",
        "the opposite direction. Both pinned MuJoCo versions and",
        "both integration rates (8 and 48 kHz) give the same net",
        "motion to the precision shown. Level controls repeat at",
        "each orientation. The last column includes an illustrative",
        "±1 g moving mass, ±0.1° angle and ±20 ms at each reading.",
        "It excludes image measurement error and variation of the",
        "friction parameters.","",
        "| Moving mass (g) | Angle | Gravity along guide (N) | Hard (mm) | Soft (mm) | Soft range (mm) |",
        "|---:|---:|---:|---:|---:|---|"]
    for i in (7,9,11,19,21,23):
        r=z[2*i+1]
        assert all(abs(q["native_mm"]-r["native_mm"])<1.e-6 for q in z[2*i-2:2*i+2])
        lines.append(f'| {r["mass_g"]:.3f} | {r["angle_deg"]}° | {r["force_N"]:.5f} | 0 | '+
                     f'{r["native_mm"]:.5f} | {r["min_mm"]:.3f} to {r["max_mm"]:.3f} |')
    lines+=["",
        "The guide is unpowered and unconstrained along one axis",
        "apart from damping and dry friction. Use the masses inferred",
        "from [the proposed assembly](end64.md). Under the hard law,",
        "the static threshold exceeds the applied load. Under the",
        "alternative law and below saturation the scalar equation is",
        "m dv/dt = 0.1 m g sin θ − (1.8 + 0.9 m b) v, with",
        "b = 2 / (0.95 × 0.020 s). Integrate from rest, keeping",
        "the initial transient. Compare a second scalar update with",
        "native positions on every step and both with the continuous",
        "limit for the two-second displacement. Across all 48 runs",
        f'the worst native versus scalar position discrepancy is',
        f'{max(r["peak_error_um"] for r in z):.6f} µm. Computed agreement cannot bound true friction.',
        "Small angle errors, seal drag, a release impulse or",
        "unmodeled preloading could invalidate both predictions.","",
        "[Passive protocol and private worksheet](../hardware/slide.md) ·",
        "[48 simulations](tilt.csv) · [Why force matters](pinport.md).",
        "Rebuild with `python -m scripts.tilt_report`.","",
        *sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        data=groups(INPUTS)
        write_table(E/"tilt.csv",results(data))
        style()
        plot(data)
        (E/"tilt.md").write_text(report(data))
