"""F39n. A static shoulder fit does not determine force onset."""
import numpy as np

from robot.storage import Budget
from robot.seat_slack import STOPS,TOL,FITS,REQUESTS
from scripts import seat_trials
from scripts.cloth_report import groups,style,save,plt,COLORS,E,write_table,sources

INPUTS="cellscale seats"


def results(g):
    old=seat_trials.pick(g["cellscale"])
    data=g["seats"]
    assert [r["initial"] for r in data]==list(seat_trials.cases()) and old["case"]==7
    assert seat_trials.preferred(data)=="clear45"
    ref=old["metrics"]
    repeat=data[0]["metrics"]
    for k in ("bearing_N","coil_mm","travel_mm","stop_N","compression","slack_um"):
        assert ref[k]==repeat[k]
    assert ref["ramp"]["envelope_N"]==repeat["envelope_N"]
    out=[]
    for r in data:
        c=r["initial"]
        m=r["metrics"]
        k=c["fit"]
        lo,hi=np.array(m["envelope_N"]).T
        f=np.maximum(REQUESTS-lo,hi-REQUESTS)
        miss=(f>np.interp(REQUESTS,STOPS,TOL)*REQUESTS)|(hi>36.)
        assert miss.sum()==m["ramp_missed"]
        assert abs(f.max()-m["worst_error_N"])<=1.e-6
        assert m["corners"]==2048 and bool(m["ramp_missed"])==("ramp" in r["events"])
        assert (m["four"]==2048)==(set(r["events"])<= {"ramp"})
        a=dict(id=r["id"],case=r["case"],fit=k,free_um=c["free_um"],min_gap_um=m["seat_um"][0],
            max_gap_um=m["seat_um"][1],events=" ".join(r["events"]),first_miss_N=min(REQUESTS[miss]),
            last_miss_N=max(REQUESTS[miss]))
        a.update({key:m[key] for key in ("four","ramp_missed","worst_error_N","request_N","peak_N",
                "travel_mm","stroke_reserve_mm","coil_mm","stop_N","compression","bearing_N",
                "spacing_um","slack_um","limiting_N")})
        a.update({"fail_"+k:v for k,v in m["misses"].items()})
        for j,t in enumerate(("primary","secondary")):
            a.update({t+"_"+key:m[key][j] for key in ("jump_N","delay_um","pin_N")})
            a.update({t+"_onset_"+which+"_mm":m["onset_mm"][v][j] for v,which in enumerate(("min","max"))})
        for j,t in enumerate(STOPS):
            a.update({key+"_"+str(t):m[key][j] for key in ("test_lo_N","test_hi_N","miss_load")})
        out.append(a)
    return out


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(1,3,figsize=(12.2,5.1))
    fig.subplots_adjust(left=.119,right=.972,bottom=.202,top=.736,wspace=.34)
    fig.text(.042,.919,"Sorting the spring seat helps four test loads",fontsize=17,weight="bold")
    fig.text(.043,.843,"Measured gap in µm    /    2,048 error combinations per fit    /    negative gap means preload    /    Early, wide calibration",fontsize=10)
    for i,(ax,key,label,unit) in enumerate(zip(axes,("four","secondary_jump_N","ramp_missed"),
        ("A    Four-load passes","B    Secondary load jump","C    Failed ramp requests"),
        ("Corners out of 2,048","Worst jump per jaw (N)","Requests out of 610"),strict=True)):
        for j,e in enumerate((0,50,100)):
            keep=[r for r in rows if r["free_um"]==e]
            y=np.arange(8)+.18*(j-1)
            x=[r[key] for r in keep]
            ax.scatter(x,y,color=COLORS[j],s=22,label=f"±{e} µm" if e else "Nominal length")
        labels=[f"{int(lo):+d} to {int(hi):+d}".replace("+0","0") if k!="bare" else "As made" for k,(lo,hi) in FITS.items()]
        labels[0]="Matched zero"
        ax.set_yticks(range(8),labels if i==0 else [])
        ax.set_ylim(7.6,-.6)
        ax.set_title(label,loc="left",pad=10)
        ax.set_xlabel(unit)
        ax.axhspan(.5,1.5,color="#efecdf",zorder=-2)
        ax.set_axisbelow(True)
        ax.grid(axis="y",lw=.55,color="#c8d6dd")
    axes[0].legend(fontsize=8.6,frameon=False,loc="lower left")
    axes[2].set_xlim(170.,184.)
    fig.text(.043,.046,"Colors mark free-length error. The shaded row keeps fixed seats. Other rows assume the gap can be adjusted to match the actual spring.",size=9.)
    save(fig,"seats")


def report(g):
    rows=results(g)
    bad=rows[5]
    selected=rows[23]
    lines=[
        "# The gap at the coil changes first contact","",
        "![Preload and free travel against four loads and the full ramp](figures/seats.svg)","",
        "With nominal coils and an unmeasured ±45 µm cavity error,",
        "the force table loses guaranteed ordering in 128 of 2,048",
        "sign combinations. The secondary pin can encounter a",
        "0.82 N equivalent load step per jaw. A fitted gap of 0–45 µm",
        "removes this step in the calculation. All four prescribed",
        "loads then pass. The ramp still misses 173 of 610 requests.","",
        "## How the fit changes the force","",
        "The tooth and pin lever arms, rates and reference uncertainties",
        "are unchanged from [the wide calibration](cell.md). When the",
        "cavity exceeds the coil length the block can travel before it",
        "transmits force. With preload the shoulder holds the spring",
        "until pin contact. At that point the force interval includes",
        "both one-sided limits. The inverse treats loads in this interval",
        "as occurring at one position. No damping or inertia is included.","",
        "The first three bare cases combine independent cavity and coil",
        "errors. All remaining fits assume a residual gap after matching.",
        "The comparison uses the same 128 signed F39h rate, friction,",
        "pin radius and take-up combinations crossed with sixteen length",
        "and seating signs. Duplicate signs remain when a range is zero.",
        "The matched-zero record reproduces every F39h case 7 ramp",
        "endpoint and its four-load reserve.","",
        "| Fit or residual (µm) | Free length (±µm) | Four loads / 2,048 | Extra travel P/S (µm) | Jump P/S (N) | Spacing (µm) | Ramp misses / 610 |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        k=r["fit"]
        if r["free_um"]!=100 and k not in ("bare","matched"):
            continue
        label="As made" if k=="bare" else " to ".join(str(int(x)) for x in FITS[k])
        lines.append(f'| {label} | {r["free_um"]} | {r["four"]} | {r["primary_delay_um"]:.2f} / '
                     f'{r["secondary_delay_um"]:.2f} | {abs(r["primary_jump_N"]):.3f} / '
                     f'{abs(r["secondary_jump_N"]):.3f} | {r["spacing_um"]:.2f} | {r["ramp_missed"]} |')
    lines+=["","P and S are the primary and secondary pins. Spacing includes",
        "the end stops of the reading table. Negative spacing indicates",
        "overlap between the calibration intervals. The largest force",
        f'jump without matching is {bad["secondary_jump_N"]:.3f} N for the ±100 µm length',
        f'sensitivity. In that group {bad["fail_stroke"]} corners miss the travel margin,',
        f'{bad["fail_calibration"]} lose ordering and {bad["fail_force"]} miss a test load. Counts can overlap.',"",
        "## Decision","",
        "Use 0–45 µm as the widest nonnegative range tested that preserves",
        "the four force checks. That leaves as little as",
        f'{selected["slack_um"]-25.:.2f} µm of position reserve after the assumed ±25 µm error',
        f'in use. The latest primary onset reaches {selected["primary_onset_max_mm"]:.3f} mm on the',
        "nominal 0.030 mm take-up. A fitted length cannot substitute",
        "for contact sensing. A real seat must also fit within the wall,",
        "retain the coil, avoid binding and survive cycling. Calibrate",
        "in both directions and test an alternative way to control low",
        "force before building the whole hand. The length ranges are",
        "assumptions. No claim of vendor tolerance or process yield.","",
        "[24 diagnostic rows](seats.csv) include both onsets, each",
        "calibrated load range and reserves. The full request intervals",
        "are in each record. Cases 0, 3–5 and 21–23 are the control,",
        "bare fits and proposed passive checks. All 24 fail the ramp.","",
        "```sh",g["seats"][5]["replay"],g["seats"][23]["replay"],"python -m scripts.seat_slack_report","```","",
        *sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        g=groups(INPUTS)
        write_table(E/"seats.csv",results(g))
        style()
        plot(g)
        (E/"seats.md").write_text(report(g))
