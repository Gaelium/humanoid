"""G7. Frozen balanced transfer trial, including invalid resets and controller losses."""
from collections import Counter
from math import sqrt
import numpy as np

from scripts.transfer_set import inputs,NAMES
from scripts.cloth_report import groups,write_table,style,save,plt,E,sources
from scripts.twin_report import row
from scripts.home_report import label
from robot.home_layout import FULL
from robot.home_domain import CELLS
from robot.run import expand
from robot.storage import Budget

INPUTS=" ".join(NAMES)
STAGES=("invalid","robot_overlap","path","predicted","action","load","complete")
AXES=("lift","shoulder","elbow","yaw","pitch","roll")


def interval(x,n):
    if not 0<=x<=n or n<=0:
        raise ValueError("Expected a nonempty sample")
    z=1.959963984540054
    scale=1.+z*z/n
    center=(x/n+z*z/(2*n))/scale
    half=z*sqrt((x/n)*(1-x/n)/n+z*z/(4*n*n))/scale
    return [max(0.,100*(center-half)),min(100.,100*(center+half))]


def detail(r):
    c,m=r["initial"],r["metrics"]
    v=row(r)
    a=m["preflight"]
    assert v["executed"]==("path_sha256" in m)
    assert (v["executed"] and c["task"] in ("bowl","plate","spoon"))==("support_audit" in m)
    assert not r["retries"] and not r["interventions"]
    ran=v["executed"]
    overlap=bool(ran and v["screen_mm"]<0.)
    narrow=bool(ran and v["screen_mm"]<4.)
    conditions=(not a["valid"],a["robot_overlap_mm"]>0.,not ran,overlap,not v["passed"],not v["accepted"],True)
    stage=STAGES[conditions.index(True)]
    stopped=0 if not ran else m["stops"][m["selected"]]["mm"]
    if ran:
        assert stopped==v["stop_mm"]
    sensed=ran and r["mode"]=="E"
    peak=m.get("encoder_peak",[None]*6)
    rms=m.get("encoder_rms",[None]*6)
    assert not sensed or "encoder_peak" in m
    fields=("frames_sent frames_lost longest_gap_ms delay_ms limit_excess hard_stop_excess static_mm").split()
    return dict(**v,**a,stage=stage,predicted=int(overlap),under_four=int(narrow),
                credited=int(stage=="complete"),four=int(stage=="complete" and not narrow),
                eligible=int(not any(conditions[:3])),safe_start=int(not any(conditions[:4])),
                eligible_four=int(not any(conditions[:4]) and not narrow),
                **{k:m.get(k) for k in fields},**dict(zip(("peak_"+q for q in AXES),peak,strict=True)),
                **dict(zip(("rms_"+q for q in AXES),rms,strict=True)),
                trajectory=m.get("path_sha256"),cause=r["cause"])


def matches(g):
    scenes=set()
    seeds=set()
    pairs=[]
    for j,name in enumerate(NAMES):
        rows=g[name]
        assert len(rows)==600
        for i,(c,r) in enumerate(zip(expand(inputs(j)),rows,strict=True)):
            assert r["initial"]==c and r["case"]==i
        for a,b in zip(rows[:300],rows[300:],strict=True):
            assert a["mode"]=="M" and b["mode"]=="E"
            assert dict(a["initial"],mode="E")==b["initial"]
            x,y=a["metrics"],b["metrics"]
            for k in ("room_sha256","stops","executed","selected","time_s","path_sha256","preflight",
                      "initial_sha256"):
                assert x.get(k)==y.get(k),(a["id"],k)
            assert x["room_sha256"] not in scenes and a["seed"] not in seeds
            scenes.add(x["room_sha256"])
            seeds.add(a["seed"])
            pairs.append((a,b))
    assert len(scenes)==len(seeds)==1500
    return pairs


def selected(g):
    """Complete E originals, retaining failures and pairing with the reference in the tables."""
    records=[(a,b,detail(a),detail(b)) for a,b in matches(g)]
    chosen={}
    def take(test):
        for a,b,u,v in records:
            if v["executed"] and test(u,v):
                chosen.setdefault(b["id"],b)
                break
    for cell in ("item","room","both"):
        for credit in (1,0):
            take(lambda u,v:v["cell"]==cell and v["credited"]==credit)
    take(lambda u,v:u["credited"] and not v["credited"])
    take(lambda u,v:v["credited"] and not u["credited"])
    take(lambda u,v:v["task"]=="bin" and v["credited"])
    return list(chosen.values())


def extreme(sets,key):
    data=[v[key] for v in sets if v.get(key) is not None]
    if not data:
        return None
    return (min if key in ("reach_mm","tip_mm","static_mm","screen_mm") else max)(data)


def summary(rows,task,cell,mode,controls):
    assert rows and len(rows)==len(controls)
    def n(key):
        return sum(v[key] for v in rows)
    total=len(rows)
    credited=n("credited")
    pct=100.*credited/total
    a,b=interval(credited,total)
    only=sum(x["credited"] and not y["credited"] for x,y in zip(rows,controls,strict=True))
    lost=sum(y["credited"] and not x["credited"] for x,y in zip(rows,controls,strict=True))
    good=[v for v in rows if v["credited"]]
    valid=[v for v in rows if v["eligible"]]
    clocks=[r for r in rows if r["frames_sent"]]
    worst=("screen_mm reach_mm tip_mm wheel_slip_mm peak_hand_N wrist_Nm worst_duty "
           "ref_speed_ratio dock_mm drift_mm peak_N pressure_N hard_stop_excess "
           "limit_excess static_mm").split()
    return dict(task=task,cell=cell,mode=mode,scheduled=total,ran=n("executed"),
                valid_paths=len(valid),safe_start=n("safe_start"),safe_at_four=n("eligible_four"),
                negative_gap=n("predicted"),narrow=n("under_four"),raw=n("passed"),
                accepted=n("accepted"),eligible_pass=sum(v["accepted"] for v in valid),
                credited=credited,four=n("four"),rate=pct,wilson_lo=a,wilson_hi=b,
                conditional=100.*credited/n("safe_start") if n("safe_start") else None,
                only_here=only,lost=lost,gap=None,
                invalid_scenes=total-n("valid"),initial_hits=sum(v["robot_overlap_mm"]>0 for v in rows),
                overloads=sum((r["peak_N"] or 0)>10. for r in rows),
                **{"stage_"+k:sum(v["stage"]==k for v in rows) for k in STAGES},
                **{"all_"+k:extreme(rows,k) for k in worst},
                **{"pass_"+k:extreme(good,k) for k in worst},
                sent=sum(r["frames_sent"] for r in clocks),lost_frames=sum(r["frames_lost"] for r in clocks),
                **{k:extreme(clocks,k) for k in ("longest_gap_ms","delay_ms")},
                **{pre+k:extreme(clocks,pre+k) for k in AXES for pre in ("peak_","rms_")})


def summarize(pairs):
    totals=[]
    for task in (*FULL,"all"):
        small=[p for p in pairs if task=="all" or p[0]["task"]==task]
        ref={}
        for cell in (*CELLS,"all"):
            group=[p for p in small if cell=="all" or p[0]["cell"]==cell]
            if task!="all":
                assert len(group)==(100 if cell=="all" else 25)
            for index,mode in enumerate("ME"):
                data,others=zip(*(x if index==0 else x[::-1] for x in group),strict=True)
                record=summary(data,task,cell,mode,others)
                if cell=="same":
                    ref[mode]=record["rate"]
                if cell!="all":
                    record["gap"]=record["rate"]-ref[mode]
                totals.append(record)
    return totals


def results(g):
    matched=matches(g)
    pairs=[(detail(m),detail(e)) for m,e in matched]
    tables={name:[v for pair in pairs for v in pair if v["program"]==name] for name in NAMES}
    tables["unseen"]=summarize(pairs)
    return tables


def find(totals,mode,task="all",cell="all"):
    row,=[w for w in totals if (w["task"],w["cell"],w["mode"])==(task,cell,mode)]
    return row


def panel(totals):
    from matplotlib.colors import LinearSegmentedColormap
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(12.4,8.6),gridspec_kw={"width_ratios":[1.18,1.]})
    fig.subplots_adjust(top=.766,bottom=.143,left=.152,right=.936,wspace=.19)
    fig.text(.046,.92,"When the object, the room or both change",fontsize=18,weight="bold")
    fig.text(.046,.865,"Unseen test cases   /   Known scenes   /   25 per cell and action   /   1,500 paired requests   /   Simulation",fontsize=11)
    n=len(FULL)
    y=np.arange(n)
    col=np.array([[find(totals,"E",task,cell)["credited"] for cell in CELLS] for task in FULL])
    ramp=LinearSegmentedColormap.from_list("counts",["#f7ded0","#fcf8eb","#0a6663"])
    a.imshow(col,aspect="auto",interpolation="none",vmin=0,vmax=25,cmap=ramp)
    a.set_title("Completed under delayed feedback",loc="left",pad=34)
    a.set_xticks(range(4),("Familiar","Item","Room","Both"))
    a.set_yticks(y,map(label,FULL))
    a.tick_params(labeltop=True,labelbottom=False,length=0,pad=5)
    for j,c in enumerate(CELLS):
        a.text(j,n-.01,f"{find(totals,'E',cell=c)['credited']}/375",ha="center",va="center",size=10)
        for i in y:
            value=col[i,j]
            a.text(j,i,str(value),ha="center",va="center",color="white" if value>19 else "#123445",
                   weight="bold",fontsize=10.5)
        if j:
            a.axvline(j-.5,color="white",lw=2)
    for i in range(n-1):
        a.axhline(i+.5,color="white",lw=1.5)
    for spine in a.spines.values():
        spine.set_visible(False)
    for j,(mode,name,color) in enumerate([("M","Reference","#4f5195"),("E","Delayed","#0a6663")]):
        cells=[find(totals,mode,task) for task in FULL]
        x=np.array([v["rate"] for v in cells])
        lo=np.array([v["wilson_lo"] for v in cells])
        hi=np.array([v["wilson_hi"] for v in cells])
        err=np.maximum(np.stack((x-lo,hi-x)),0.)
        b.errorbar(x,y+(j-.5)*.33,xerr=err,color=color,fmt="o",ms=5.3,capsize=3,lw=1.4,label=name)
    b.set_title("Completion by action, %",loc="left",pad=34)
    b.set_xlim(-2,102)
    b.set_xticks(range(0,101,20))
    b.set_yticks([])
    b.set_ylim(n-.5,-.5)
    b.tick_params(axis="x",labeltop=True,labelbottom=False,bottom=False)
    for k in y[:-1]:
        b.axhline(k+.5,color="#e5e8e9",lw=.7)
    b.legend(loc="lower left",ncol=2,frameon=False,fontsize=10,bbox_to_anchor=(-.04,-.122))
    fig.text(.046,.043,"Whiskers give descriptive 95% Wilson intervals over 100 requests per action. Refusals, detected conflicts and load exclusions count as misses.",size=10)
    save(fig,"unseen")


def percent(v):
    return f"{v['rate']:.1f} [{v['wilson_lo']:.1f}, {v['wilson_hi']:.1f}]"


def access(records):
    """Post-score counts. A brief unpermitted touch need not set the sustained event."""
    for cell in CELLS:
        rows=[r for r in records if r["mode"]=="E" and r["cell"]==cell]
        running=[r for r in rows if r["executed"]]
        impacts=[r for r in running if "collision" in r["flags"].split()]
        missed=[r for r in impacts if not r["predicted"]]
        overhead=[r for r in impacts if r["contact"].endswith(" upper_unit")]
        yield dict(cell=cell,total=len(rows),credited=sum(r["credited"] for r in rows),
                   refused=len(rows)-len(running),predicted=sum(r["predicted"] for r in running),
                   collisions=len(impacts),missed=len(missed),
                   at_cap=sum(r["eligible_four"] for r in missed),
                   handoff=sum(r["task"]=="handoff" for r in missed),overhead=len(overhead),
                   brief=[r["run"] for r in running if r["contact"] and r["credited"]])


def access_report(records):
    cells=list(access(records))
    lines=["### Why room access comes first","",
           "Exploratory breakdown after scoring, E only. Each row has 375 requests. "
           "The first two exclusions are disjoint. The remaining columns describe events "
           "during motion and overlap those exclusions. An overhead case has an upper "
           "cabinet as the first observed interference and a collision event somewhere in "
           "the motion. The two observations can occur at different times.","",
           "| Stratum | No path | Negative gap | Collision event | Event with nonnegative gap | Overhead first |",
           "|---|---:|---:|---:|---:|---:|"]
    for row in cells:
        lines.append("| {cell} | {refused} | {predicted} | {collisions} | {missed} | {overhead} |".format(**row))
    def count(k,changed=None):
        return sum(r[k] for r in cells if changed is None or (r["cell"] in ("room","both"))==changed)
    brief=[name for r in cells for name in r["brief"]]
    ids=", ".join(f"`{name}`" for name in brief)
    lines+=["",f"Pooling the two original room strata gives {count('credited',False)}/750. With changed "
            f"rooms it is {count('credited',True)}/750. Of the {750-count('credited',True)} misses there, "
            f"{count('refused',True)+count('predicted',True)} were already excluded by command search or "
            f"predicted interference. Of {count('collisions',True)} motions with a collision event in those "
            f"rooms, {count('overhead',True)} first touched an overhead cabinet. The room shift changes "
            "several variables at once. Isolate parking, approach height and packaging on matched starts "
            "before blaming the arm length or changing the hand.","",
            "The [route screen](../robot/home_routes.py) checks selected pairs at phase boundaries and "
            "at most 75 ms apart. It caps clearance at 4 mm and omits robot-to-robot pairs. "
            f"Of {count('missed')} collision events on motions with nonnegative gaps, {count('at_cap')} "
            f"occurred even at the cap and {count('handoff')} were handoffs. A larger threshold alone "
            "cannot protect both arms. Check both sweeps including the return and the carried object.","",
            "The [monitor](../robot/monitor.py) records the first disallowed pair immediately but requires "
            f"20 ms to raise the collision event. {len(brief)} credited E motions recorded a brief contact "
            f"({ids}). Excluding every observed touch gives {count('credited')-len(brief)}/1,500. "
            "This is a sensitivity check. The original score and all collision flags remain unchanged. "
            "No result authorizes execution on hardware.",""]
    return lines


def report(g,tables):
    totals=tables["unseen"]
    records=[v for name in NAMES for v in tables[name]]
    M,Econtrol=[find(totals,mode) for mode in "ME"]
    fm,fe=(find(totals,mode,cell="same") for mode in "ME")
    joint=find(totals,"E",cell="both")
    out=["# G7 · Transfer to unfamiliar items and rooms","",
         f"**{Econtrol['credited']:,}/1,500 with delayed feedback and "
         f"{M['credited']:,}/1,500 with reference feedback.** On familiar draws the same "
         f"execution controller completed {fe['credited']}/375 requests. With both item and "
         f"room changed it completed {joint['credited']}/375, a shift of {joint['gap']:+.1f} points.",
         "","![Paired results and uncertainty](figures/unseen.svg)","",
         "All 1,500 scenes were held out from command tuning. These are synthetic individual "
         "requests from 15 known rigid task families with independent seeds. The mixture "
         "weights each task and each stratum equally. Each attempted robot is the G6 platform "
         "without the G8 camera. Both controllers receive exact geometry. The same mechanism, "
         "scene, planned knots, grip, duration and selected stops are checked inside each pair. "
         "All initial poses are checked, including those with no feasible motion. There are no "
         "human assists or retries. These results cannot establish autonomous operation, "
         "whole-chore success or performance on a real household distribution.","",
         "### What changed","",
         "Familiar means new draws within the development ranges. Item changes dimensions, "
         "yaw, friction and mass, with different wall slopes and facet counts on vessels "
         "or base stiffness on the brush. Room changes available space, support height, "
         "clutter and surrounding cabinetry. Both changes both sets of variables. The "
         "separate cells use independent samples. Only M and E within a request are paired. "
         "See the [frozen procedure](../paper/experiments.md) and [input order](../scripts/transfer_set.py).",
         "","| Stratum | Mode | Ran | Credited | Rate and 95% interval, % | Gap, pp | At 4 mm |",
         "|---|---|---:|---:|---|---:|---:|"]
    for cell in (*CELLS,"all"):
        for mode in "ME":
            a=find(totals,mode,cell=cell)
            gap="—" if a["gap"] is None else f"{a['gap']:+.1f}"
            out.append(f"| {cell} | {mode} | {a['ran']} | {a['credited']}/{a['scheduled']} | "
                       f"{percent(a)} | {gap} | {a['four']} |")
    out+=["","### All requests by action","",
          "Wilson intervals describe the selected draws and do not include model error. "
          "The first two columns use 100 starts per action. The four E columns each use "
          "25. Only M and only E count changes within a request. Conditional counts "
          "below require an available command, valid support and no modeled conflict.",
          "","| Action | M % and interval | E % and interval | Familiar | Item | Room | Both | Only M | Only E |",
          "|---|---|---|---:|---:|---:|---:|---:|---:|"]
    for k in FULL:
        a,b=[find(totals,q,task=k) for q in "ME"]
        counts=[find(totals,"E",k,cell)["credited"] for cell in CELLS]
        out.append(f"| {label(k)} | {percent(a)} | {percent(b)} | "+" | ".join(map(str,counts))+
                   f" | {a['only_here']} | {b['only_here']} |")
    out+=["","### Where credit was lost","",
          "Disjoint accounting in column order. Invalid includes a negative structural margin "
          "or more than 0.01 mm initial article overlap. Robot overlap uses any initial reported "
          "penetration except at floor support. A path failure means that the bounded search "
          "found no command. The negative predicted gap column includes some intentionally "
          "executed conflicts. Action records other dynamic failures. Load excludes remaining "
          "passes over the additional 10 N limit on plate, bowl or spoon. Keep these unsafe "
          "paths in simulation. A 4 mm sample cannot guarantee continuous clearance.","",
          "| Mode | Invalid | Robot | Path | Negative gap | Action | Load | Complete |",
          "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for v in (M,Econtrol):
        nums=[v["stage_"+a] for a in STAGES]
        assert sum(nums)==1500
        out.append(f"| {v['mode']} | "+" | ".join(map(str,nums))+" |")
    out+=["","| Mode | Dynamic passes | After load screen | Valid paths passing | With nonnegative gap | With 4 mm gap |",
          "|---|---:|---:|---:|---:|---:|"]
    for v in (M,Econtrol):
        out.append(f"| {v['mode']} | {v['raw']}/{v['ran']} | {v['accepted']}/{v['ran']} | "
                   f"{v['eligible_pass']}/{v['valid_paths']} | {v['credited']}/{v['safe_start']} | "
                   f"{v['four']}/{v['safe_at_four']} |")
    out+=["",f"{Econtrol['negative_gap']} requests had negative predicted gaps, "
          f"{Econtrol['narrow']} had less than 4 mm. The number of requests lost under "
          f"delayed control is {M['only_here']}. The opposite change occurred on "
          f"{Econtrol['only_here']}. This paired difference includes sensitivity to the "
          "specific contact trajectory. It does not prove a hardware or planning cause.",
          "",*access_report(records),"### Loads and control","",
          "Worst measurements over all motions and separately over credited motions. "
          "Hand load is at the wrist. Duty is the modeled demand divided by the modeled "
          "allowance. The support column covers the audited actions only. Loads are sampled. "
          "Deliberately conflicting trajectories can produce extreme reactions and wheel slip. "
          "These are failed simulated states and cannot be used as design loads.",
          "","| Mode | Scope | Reach, mm | Support margin, mm | Wheel slip, mm | Wrist, N | Wrist, N m | Duty | Dock, mm | Excess support, N |",
          "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for v in (M,Econtrol):
        for pre in ("all","pass"):
            vals=[v[pre+"_"+k] for k in ("reach_mm","tip_mm","wheel_slip_mm","peak_hand_N",
                                         "wrist_Nm","worst_duty","dock_mm","peak_N")]
            out.append(f"| {v['mode']} | {pre} | "+" | ".join("—" if x is None else f"{x:.3f}" for x in vals)+" |")
    e=Econtrol
    out+=["",f"In E, {e['lost_frames']:,} of {e['sent']:,} command frames were lost. "
          f"The greatest fixed delay was {e['delay_ms']:.1f} ms and the longest additional "
          f"interarrival gap was {e['longest_gap_ms']:.1f} ms. Tracking compares encoder "
          "readings with requested coordinates. The peak and largest per-run RMS over either "
          "arm appear below. Tracking error includes commanded motion and cannot measure encoder resolution.",
          "","| Axis | Units | Peak | Worst RMS |","|---|---|---:|---:|"]
    for k in AXES:
        scale,unit=(1000.,"mm") if k=="lift" else (180./np.pi,"°")
        out.append(f"| {k} | {unit} | {scale*e['peak_'+k]:.3f} | {scale*e['rms_'+k]:.3f} |")
    out+=["","### Recorded failure evidence","",
          "First observed action flags and first disallowed contact pairs among failed E requests. "
          "A first flag identifies an observed event. Attribution requires a matched control. The attempt records retain "
          "all flags, sampled locations, timestamps and replays.","",
          "| Flag or pair | Occurrences | Example |","|---|---:|---|"]
    failed=[v for v in records if v["mode"]=="E" and not v["credited"]]
    for key in ("first","contact"):
        for text,n in Counter(v[key] for v in failed if v[key]).most_common():
            item=next(v["run"] for v in failed if v[key]==text)
            out.append(f"| {text} | {n} | `{item}` |")
    out+=["","[Summary with all task-by-stratum intervals, margins, overlap and sensing](unseen.csv). "
          "Per-attempt files by block include explicit gap exclusions, initial geometry, "
          "command and state hashes, sensor maxima and cause codes. "+
          " · ".join(f"[{j+1}]({name}.csv)" for j,name in enumerate(NAMES))+".",""]
    if "unseenfilm" in g:
        clips=selected(g)
        frames=sum(r["graphics"]["samples"] for r in g["unseenfilm"])
        out+=[f"The [original recordings](unseenfilm.json) contain {len(clips)} selected "
              f"attempts, {frames:,} frames. Choose the first eligible E cases in frozen block "
              "order, including misses, paired differences when present and the first completed "
              f"bin move. Replay `python -m robot.run replay {clips[0]['id']}`.","",
              "### Uncut playback at 20 Hz","",
              "Each take begins at zero and includes its full motion. Use the credit column "
              "for G7. A clean raw action may still fail a clearance or support-load gate. "
              "The recording is an independent reproduction and contributes no extra request.","",
              "| Original | Source E | Action | Stratum | Seconds | Raw | G7 | First exclusion |",
              "|---|---|---|---|---:|---|---|---|"]
        for shot,src in zip(g["unseenfilm"],clips,strict=True):
            score=detail(src)
            assert src["mode"]=="E" and shot["initial"]==src["initial"] and score["executed"]
            seconds=shot["graphics"]["samples"]/20
            out.append(f"| `{shot['id']}` | `{src['id']}` | {label(score['task'])} | {score['cell']} | "
                       f"{seconds:.2f} | {src['outcome']} | {'pass' if score['credited'] else 'fail'} | "
                       f"{'—' if score['credited'] else score['stage']} |")
        out+=[""]
    out+=["Regenerate with `python -m scripts.held_report`. Source counts use the raw logger "
          "outcomes before the stricter filters above.","",*sources(g)]
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        cases=groups(INPUTS+(" unseenfilm" if (E/"unseenfilm.json").is_file() else ""))
        tables=results(cases)
        for name,rows in tables.items():
            write_table(E/(name+".csv"),rows)
        panel(tables["unseen"])
        (E/"unseen.md").write_text(report(cases,tables))
