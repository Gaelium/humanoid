"""F39z. Apply the frozen three-level selections and compare the held-back builds."""
from robot.ledger import canonical
from robot.pin_law import RATES
from robot.storage import Budget
from scripts import rate_window as trial,gap_report as prior,match_report
from scripts.cloth_report import E,plt,groups,sources,write_table,style,save,COLORS
from scripts.drive_sample import low,high,count

INPUTS="pingap pinguide ratewindow"
LOADS=trial.trial.LOADS
NAMES=dict(zip(trial.EARLIER,prior.NAMES,strict=True))


def results(g):
    old=trial.lookup(g)
    pool=old.copy()
    for c,r in zip(trial.cases(g),g["ratewindow"],strict=True):
        key=canonical(match_report.initial(c))
        assert key not in pool and r["initial"]==match_report.initial(c)
        pool[key]=r
    rows=[]
    for rule in NAMES:
        selected=[]
        picks=trial.bounds(rule)
        for j,c in enumerate(trial.controls(rule)):
            key=canonical(match_report.initial(c))
            item=prior.measure(pool[key],c)
            assert (item["fit"],item["N"])==picks[j%8]
            item.update(selection=("low","high")[j%2],reused=key in old)
            selected.append(item)
        assert len(selected)==432
        prior.clocks(selected)
        rows.append(selected)
    for a,b in zip(*rows,strict=True):
        prior.pair(a,b)
    test=[]
    for c in trial.fresh():
        key=canonical(match_report.initial(c))
        assert key not in old
        test.append(prior.measure(pool[key],c))
    for a,b in zip(test[::2],test[1::2],strict=True):
        prior.pair(a,b)
    result=rows[0]+rows[1]
    assert len({r["id"] for r in result+test})==1152
    assert count(result,"reused")==432 and len(test)==288
    return result,test


def bands():
    return [(a*.001,b*.001,.5*(a+b)*.001,.5*(b-a)*.001)
            for a,b in ((RATES[0],RATES[0]*1.05),(RATES[1]*.95,RATES[1]))]

def subset(rows,rule,t=None):
    return [r for r in rows if r["rule"]==rule and t in (None,r["N"])]


def magnitude(rows,name):
    return max(abs(r[name]) for r in rows)


def room(rows):
    """Absolute allowance at the nearest edge of the individual mean force gate."""
    return min(r["target_room_N"] for r in rows)


def plot(g):
    main,additional=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(11.9,5.1),gridspec_kw=dict(width_ratios=(.82,1.15)))
    fig.subplots_adjust(left=.082,right=.978,top=.765,bottom=.225,wspace=.245)
    fig.text(.03,.925,"A finite spring rate band clears four commands on the stop",fontsize=15.5,weight="bold")
    fig.text(.03,.86,"Two simulated drives   /   432 selected motions and 144 new stop checks per gap rule   /   dry symmetric grip",fontsize=9.8,color="#435d6d")
    a.fill_between((0,5),-5,0,facecolor="#c9ebe3",edgecolor="#57968d")
    a.plot([-5,5],[5,-5],"--",color="#7091a0",lw=1.1,label="Exact opposition")
    for j,rows in enumerate((additional,main)):
        pts=sorted(set((round((r["rates_1"]-1)*100,3),round((r["rates_2"]-1)*100,3)) for r in rows))
        x,y=zip(*pts)
        a.scatter(x,y,s=(104,29)[j],c=("white",COLORS[1])[j],marker="o^"[j],
                  edgecolors=(COLORS[0],COLORS[1])[j],zorder=3+j,label=("New stops","Extrema")[j])
    ticks=[-5,-2.5,0,2.5,5]
    a.set(xlim=(-5.6,5.6),ylim=(-5.6,5.6),xticks=ticks,yticks=ticks,
          xlabel="Primary rate change (%)",ylabel="Secondary rate change (%)")
    a.legend(loc="upper right",frameon=False,fontsize=8.35)
    a.set_title("A    The selected rate pairs",loc="left",fontsize=11)
    for i,(rule,tag) in enumerate(NAMES.items()):
        for j,data in enumerate((main,additional)):
            x=[h+.35*i+.12*j-.235 for h in range(4)]
            y=[room(subset(data,rule,t)) for t in LOADS]
            b.scatter(x,y,marker="^o"[j],facecolors=("none" if j else COLORS[i]),
                      edgecolors=COLORS[i],s=53,lw=1.4,label=tag+(" · extrema"," · new")[j])
            b.vlines(x,0,y,zorder=1,color=COLORS[i],lw=.8,alpha=.48)
    b.set(xticks=list(range(4)),xticklabels=list(map(str,LOADS)),xlim=(-.53,3.47),ylim=(-.04,1.44),
          ylabel="Smallest remaining allowance (N)",xlabel="Requested mean grip per jaw (N)")
    b.axhline(0.,color="#435d6d",lw=.9)
    b.legend(frameon=False,fontsize=8.5,loc="upper left",ncol=2)
    b.set_title("B    Margin to the nearer force limit",loc="left",fontsize=11)
    fig.text(.031,.04,"The free seat still requires a residual gap of 0 to 45 µm. The fitted seat narrows it according to the measured pin contact position.",
             fontsize=9.2,color="#435d6d")
    save(fig,"ratewindow")

def report(g):
    selected,new=results(g)
    all_rows=selected+new
    old=count(selected,"reused")
    assert all(r["passed"] and r["static_pass"] for r in all_rows)
    adverse=min(all_rows,key=lambda x:x["target_room_N"]/(x["N"]*x["limit_pct"]))
    same={r["id"]:r for r in all_rows}
    assert adverse["N"]==20 and adverse["slot"]=="a" and adverse["rule"]=="t"
    lines=["# F39z · selecting each spring independently","",
        "![Rate bins and margin to the nearest limit](figures/ratewindow.svg)","",
        f'All {len(all_rows):,} selected stop motions pass. Of these, {old} are',
        f'exact [previous trials](pingap.md) and {len(all_rows)-old} are new.',
        "Keep the simpler free seat for the next challenge. It",
        "requires an accurate positive residual gap or exact fit.",
        "The narrower fitted seat retains more worst-case margin",
        "at each command across the combined sample. Retain it",
        "as a control until the mechanical errors are measured.","",
        "## What a pair of acceptable springs would mean","",
        "Use a primary from nominal to +5% and a secondary",
        "from −5% to nominal. Require the entire uncertainty",
        "interval for each measured rate to fit. The following",
        "maximum errors are allowed only at the bin midpoint.",
        "At either endpoint the allowable error is zero.","",
        "| Track | Band (N/mm) | Midpoint (N/mm) | Largest symmetric error (N/mm) |",
        "|---|---:|---:|---:|"]
    for name,(a,b,v,e) in zip(("Primary","Secondary"),bands(),strict=True):
        lines.append(f"| {name} | {a:.3f}–{b:.3f} | {v:.4f} | ±{e:.4f} |")
    lines+=["","In each direction control both installed gaps after",
        "accounting for spring length. Free allows 0 to 45 µm.",
        "Fitted uses 25–45, 12.5–32.5 and 0–20 µm at early,",
        "center and late pickup respectively. Never assume",
        "unsorted parts meet these bounds. The [assembly](early_fit.md)",
        "models a 22.5 µm allowance at nominal take-up.","",
        "Evaluate three values on each of eight inputs for 6,561",
        "static predictions per gap rule at each command. The",
        "dynamic selections use the lowest and highest predictions",
        "at that command. Only three of nine rate pairs appear",
        "among these extrema. Simulate two motors, nine offsets",
        "and read slot A at 8 and 48 kHz and B at 48 kHz.",
        "There are 216 reused matches per rule. The additional",
        "two balanced schedules per rule cover all nine rate pairs",
        "at 18 other assemblies, two motors and four commands.",
        "Use B at 48 kHz and new offsets of ±18.75 and ±43.75 µm.",
        "All runs here use native MuJoCo and dry pin friction 0.10.","",
        "## Comparison at the stop","",
        "Measure mean reaction in the last 200 ms of closure.",
        "The error allowance is 20% at 1.07 and 2.30 N and 10%",
        "at 20 and 31.5 N. The margin column reports the smallest",
        "distance to either mean limit. The last column tracks",
        "instantaneous internal force separately.","",
        "| Seat | Motion | Request (N) | Pass | Mean range (N) | Margin (N) | Peak spring (N) |",
        "|---|---|---:|---:|---:|---:|---:|"]
    pairs=[]
    for seq,kind in ((selected,"Extrema"),(new,"New stops")):
        for rule,tag in NAMES.items():
            for t in LOADS:
                group=subset(seq,rule,t)
                lines.append(f'| {tag} | {kind} | {t:.2f} | {count(group)}/{len(group)} | '
                             f'{low(group,"seat_N"):.4f}–{high(group,"seat_N"):.4f} | {room(group):.5f} | '
                             f'{high(group,"peak_spring_N"):.4f} |')
        a=subset(seq,"t")
        delta=[round(same[r["mate"]]["target_room_N"]-r["target_room_N"],6) for r in a]
        pairs.append(f'| {kind} | {sum(x>0 for x in delta)} | {sum(x<0 for x in delta)} | {delta.count(0.)} | '
                     f'{magnitude(a,"fitted_minus_free_N"):.5f} |')
    r=adverse
    lines+=["","The smallest fraction of the allowed mean error left",
        f'is {10000*r["target_room_N"]/(r["limit_pct"]*r["N"]):.2f}% on `{r["id"]}`, M1 at',
        f'+{r["shift_um"]:.0f} µm. This uses +5% primary and nominal secondary',
        "with both radii high, early take-up and zero seat gaps.",
        f'Static prediction is {r["estimate_N"]:.6f} N. Slot A gives',
        f'{same[r["a8"]]["seat_N"]:.6f} N at 8 kHz and {r["seat_N"]:.6f} N at 48 kHz.',
        f'The 48 kHz instantaneous contact peak is {r["peak_N"]:.6f} N,',
        "above the mean gate. Slot B at the same clock gives",
        f'{same[r["b48"]]["seat_N"]:.6f} N. Keep speed, clock and delay explicit.',"",
        "Match each free and fitted trial at equal geometry codes,",
        "rates, motor, shift and timing. Compare absolute mean",
        "errors to the nearest µN after changing just the seat.","",
        "| Comparison | Fitted improves | Worsens | Ties | Largest mean change (N) |",
        "|---|---:|---:|---:|---:|",*pairs,"",
        "The fitted seat is useful on the selected extremes but",
        "can worsen an individual grip. The selections do not",
        "bound dynamic extrema inside the rectangle. Challenge",
        "other offsets near code boundaries and compare the two",
        "[slide models](pinport.md). No yield, loaded reversal,",
        "wet friction, fatigue or overload claim follows.","",
        "[Extrema](ratewindow.csv) · [additional motions](ratecheck.csv) ·",
        "[selector](../scripts/rate_window.py) · `python -m scripts.rate_report`.","",
        "Source totals include the entire earlier batches for",
        "provenance. Count only the linked IDs above in this test.","",
        *sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        g=groups(INPUTS)
        for k,data in zip(("ratewindow","ratecheck"),results(g),strict=True):
            write_table(E/(k+".csv"),data)
        style()
        plot(g)
        (E/"ratewindow.md").write_text(report(g))
