"""F39t. Signed boundaries on two independent spring and pin tracks."""
import numpy as np
from robot.pin_law import configuration
from robot.ledger import canonical
from robot.storage import Budget
from scripts import pin_match,pin_report,pin_window,pin_phase,pin_bins
from scripts.cloth_report import groups,E,write_table,style,save,sources,plt,COLORS

INPUTS="pinmatch pinwindow"
PULSES=pin_report.PULSES
CODES=("− / −","− / +","+ / −","+ / +")


def results(g):
    prior={canonical(r["initial"]):r for r in g["pinmatch"][66:]}
    rows=[]
    training=g["pinwindow"]
    chosen={r["id"] for r in pin_phase.select(training)}
    assert len(chosen)==16
    for i,(r,base) in enumerate(zip(training,pin_window.cases(),strict=True)):
        c=r["initial"]
        assert c==dict(pin_bins.COMMON,seed=0,mode="M",**base)
        v=pin_report.observe(r)
        key=v["fit"]
        code=int(key[2:],2)
        assert code==i//8
        previous=None
        if code in (12,243):
            pair=pin_match.PAIRS["Matched"][int(code==243)]
            other=prior[canonical(dict(c,series=dict(c["series"],cartridge=pair),count_trace=True))]
            assert r["assets_sha256"]==other["assets_sha256"] and r["events"]==other["events"]
            assert r["metrics"]=={k:v for k,v in other["metrics"].items() if k!="count_trace"}
            previous=other["id"]
        a,k,mu,radius,touch=configuration(key)
        params={}
        for j,name in enumerate(("primary","secondary")):
            for col,x in (("gap_um",a[j]),("rate_ratio",k[j]),("radius_mm",1000*radius[j]),
                          ("shoulder_um",1.e6*touch[j])):
                params[name+"_"+col]=round(x,5)
        rows.append({k:v[k] for k in ("id","case","fit","motor","N","passed","events","target_room_N",
            "pct","limit_pct","seat_N","seat_sd_N","peak_N","peak_spring_N","travel_mm","first_ms","last_ms",
            "passive_error_nN","codes_100um","observations")}|dict(**params,rate_pair=code//64,source=previous,
            sensitivity=r["id"] in chosen))
    assert sum(bool(r["source"]) for r in rows)==16
    return rows


def plot(g):
    z=results(g)
    fig,axes=plt.subplots(2,2,figsize=(11.9,7.5))
    fig.subplots_adjust(left=.08,right=.98,top=.821,bottom=.15,hspace=.4,wspace=.185)
    fig.text(.035,.923,"Independent variation fits the force bands at one stop",weight="bold",fontsize=16)
    fig.text(.035,.865,"Simulated jaw    /    256 assembly corners    /    one circle or diamond per reaction    /    rate changes of ±5% on each track",fontsize=9.8,color="#455d6b")
    for j,(ax,t) in enumerate(zip(axes.flat,PULSES)):
        limit=20 if t<10 else 10
        ax.axhspan(-limit,limit,color="#ebf4f0")
        ax.axhline(0.,color="#7f919d",lw=.7)
        for v in (-limit,limit):
            ax.axhline(v,ls="--",color="#b65f47",lw=.85)
        for i in range(4):
            for h,m in enumerate(("M1","M6")):
                a=[r for r in z if r["rate_pair"]==i and r["motor"]==m and r["N"]==t]
                assert len(a)==64
                x=i+.4*(h-.5)+np.linspace(-.155,.155,64)
                ax.scatter(x,[r["pct"] for r in a],s=8,c=COLORS[h],alpha=.67,marker="oD"[h],label=m if not i else None)
        ax.set(xticks=range(4),xticklabels=CODES,xlim=(-.5,3.5),ylim=(-limit*1.21,limit*1.21))
        ax.set_title(f'{chr(65+j)}    {t:g} N',loc="left",fontsize=11.)
        if j%2==0:
            ax.set_ylabel("Mean error (%)")
        if not j:
            ax.legend(loc="upper right",bbox_to_anchor=(1.,.865),frameon=False,ncol=2,fontsize=9.)
    fig.text(.078,.04,"Primary / secondary rate sign. Within each group the remaining six signs vary in binary order. Dashed limits apply to the last 200 ms mean reaction.",fontsize=9.,color="#455d6b")
    save(fig,"pinwindow")


def report(g):
    rows=results(g)
    assert len(rows)==2048 and all(r["passed"] for r in rows)
    lines=["# F39t · two tracks with independent manufacturing errors","",
        "![Force bands at one stop](figures/pinwindow.svg)","",
        "All 2,048 centered stops meet the registered gates. This",
        "includes 16 repeats of the [exact fits](pinmatch.md). The",
        "least mean force margin is 0.080 N. This is conditional on",
        "achieving a narrow gap after measuring first contact.","",
        "## A passive rule","",
        "For the earlier shoulder leave 35–45 µm clearance. For the",
        "later one leave 0–10 µm. This assumes a ±5 µm achieved",
        "tolerance on each measured free length. The eight digits in",
        "each fit key identify primary then secondary signs within",
        "rate (±5%), radius (±50 µm), take-up (±15 and ±25 µm),",
        "then seat residual (±5 µm). One selects the positive end.",
        "All 256 combinations use 0.10 sliding friction, the same",
        "Early controller, a 100 µm scale, 8 kHz and read slot A.",
        "The controller has no access to the signs.","",
        "| Request (N) | Motor | Mean force range (N) | Worst room (N) | Peak stop / spring (N) | Travel (mm) | Critical fit |",
        "|---:|---|---:|---:|---:|---:|---|"]
    for n in PULSES:
        for motor in ("M1","M6"):
            z=[r for r in rows if r["N"]==n and r["motor"]==motor]
            a,b=(f(r["seat_N"] for r in z) for f in (min,max))
            worst=min(z,key=lambda r:r["target_room_N"])
            assert worst["sensitivity"]
            lines.append(f'| {n} | {motor} | {a:.4f}–{b:.4f} | {worst["target_room_N"]:.5f} | '
                f'{max(r["peak_N"] for r in z):.3f} / {max(r["peak_spring_N"] for r in z):.3f} | '
                f'{max(r["travel_mm"] for r in z):.3f} | {worst["fit"]} |')
    lines+=["","Each row summarizes 256 motions. The two light loads allow",
        "20% error, the two heavy loads 10%. Sixteen observations",
        "reproduce prior model hashes, measurements and events after",
        "omitting only the earlier count trace. The maximum absolute",
        f'passive force discrepancy is {max(r["passive_error_nN"] for r in rows)*1.e-9:.3g} N per slide.',
        "Keep the two mean force extremes of each table row for",
        "the timing and shifted-stop check. An intermediate spring",
        "or stop position could still be worse. Also test actual",
        "sliding and breakaway resistance. The fit intervals remain",
        "unverified and do not set a production tolerance.","",
        "[All motions](pinwindow.csv) · [Model](../robot/pin_law.py) ·",
        "[Protocol](../paper/experiments.md). Build with `python -m scripts.window_report`.","",
        *sources({"pinwindow":g["pinwindow"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(18_000_000):
        g=groups(INPUTS)
        write_table(E/"pinwindow.csv",results(g))
        style()
        plot(g)
        (E/"pinwindow.md").write_text(report(g))
