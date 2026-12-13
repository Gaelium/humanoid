"""Free household implements, high-rate audit against the original command."""
from collections import defaultdict
import numpy as np

from scripts.cloth_report import E,groups,sources,style,save,plt,write_table,COLORS
from robot.storage import Budget


INPUTS="twinhome twinrooms twincontrol wipeload"
LABEL=("Rigid sponge","Spring pad · 0.6 mm","Spring pad · 1.8 mm","Handled brush")


def variant(c):
    if c["task"]=="palmbrush":
        return 3
    if "press_depth" in c:
        return 2
    return int(bool(c.get("sponge_k")))


def results(g):
    assert len(g["wipeload"])==40
    base={ (r["initial"]["task"],r["mode"],r["initial"]["cell"]):r
           for name in INPUTS.split()[:-1] for r in g[name]}
    by_scene=defaultdict(dict)
    rows=[]
    for r in g["wipeload"]:
        c,m=r["initial"],r["metrics"]
        mode,cell=r["mode"],c["cell"]
        orig=base[c["task"],mode,cell]
        j=variant(c)
        assert {k:v for k,v in c.items() if k not in ("sponge_k","press_depth","band")}==orig["initial"]
        assert not r["interventions"] and not r["retries"]
        assert m["executed"] and m["room_sha256"]==orig["metrics"]["room_sha256"]
        assert m["stops"]==orig["metrics"]["stops"]
        if j in (0,3):
            assert r["events"]==orig["events"] and r["assets_sha256"]==orig["assets_sha256"]
            assert {k:v for k,v in m.items() if k!="band"}==orig["metrics"]
        band=m["band"]
        assert c["band"] and band["n"]==12560 and band["hz"]==4000
        assert abs(band["high_ms"])<1e-6 or band["peak_N"]>=30
        ok=band["within_mm"]>=120 and band["peak_N"]<=30
        assert ("work" in r["events"])==(m["stroke_mm"]<120 or m["peak_scrub_N"]>30)
        z=dict(run=r["id"],reference=orig["id"],item=LABEL[j],mode=mode,cell=cell,seed=c["seed"],
               room=m["room_sha256"],passed=int(not r["events"]),full_work=int(ok),
               accepted=int(ok and not r["events"]),flags=" ".join(r["events"]),
               sampled_mm=m["stroke_mm"],sampled_peak_N=m["peak_scrub_N"],
               end_mm=m["end_mm"],drift_mm=m["drift_mm"],tip_mm=m["tip_mm"],**band)
        by_scene[mode,cell][j]=z
        rows.append(z)
    assert len(by_scene)==10 and all(set(v)==set(range(4)) for v in by_scene.values())
    return rows


def grouped(rows):
    return [[r for r in rows if r["item"]==name] for name in LABEL]


def panel(rows):
    style()
    f,(a,b)=plt.subplots(1,2,figsize=(11.8,5.4))
    f.subplots_adjust(left=.208,right=.96,top=.732,bottom=.228,wspace=.22)
    f.text(.047,.91,"Does the arm lose work contact?",fontsize=18,weight="bold")
    f.text(.047,.84,"Ten trials per model   /   Five known starts in M and E   /   Dry contact   /   Only the two middle rows use a spring pad",size=10.5)
    a.set_title("Travel under load, mm",loc="left")
    b.set_title("Fraction below 0.05 N, %",loc="left")
    a.axvline(120,lw=1.4,ls=":",color="#445568")
    offsets=np.linspace(-.23,.23,10)
    for i,sub in enumerate(grouped(rows)):
        for y,r in zip(i+offsets,sub,strict=True):
            for axis,v in ((a,r["within_mm"]),(b,100*r["off"])):
                if axis is a:
                    axis.plot([v,r["sampled_mm"]],[y,y],lw=1,color="#98a1a7")
                    axis.scatter(r["sampled_mm"],y,marker="|",s=34,c="#819099")
                axis.scatter(v,y,c=COLORS[0] if r["accepted"] else COLORS[1],
                             marker="o" if r["accepted"] else "x",s=22,lw=1.4)
    a.set_xlim(-7,232)
    a.set_xticks([0,60,120,180,220])
    b.set_xlim(-2,75)
    for axis in (a,b):
        axis.set_ylim(3.55,-.59)
        axis.set_yticks(range(4),LABEL if axis is a else [""]*4)
        axis.grid(axis="x",alpha=.16)
    f.text(.047,.093,"●  Pass      ×  Miss, including return      |  Earlier 200 Hz distance      ⋮  120 mm required",size=10)
    f.text(.047,.043,"Measurements at 4 kHz. No real foam or surface was measured. Same robot, initial pose and control gains across the three sponge cases.",size=9.5)
    save(f,"wipe")


def report(g,rows):
    trials=grouped(rows)
    assert [sum(v["accepted"] for v in s) for s in trials]==[0,10,10,8]
    assert all(not v["high_ms"] for v in rows)
    assert all(v["passed"]==v["accepted"] for v in rows)
    assert [sum(v["full_work"] for v in s) for s in trials]==[0,10,10,10]
    out=["# G6f · What a dry wipe can tell us","",
         "**The apparent workspace failure depends on the implement model.** "
         "With a free rigid sponge the robot never completes the work. "
         "A compliant pad with the same mass, envelope and 0.6 mm press meets the "
         "original and high-rate gates on all ten paired attempts. The decision "
         "survives increasing the press to 1.8 mm. Keep the [original score](twin.md) "
         "until actual implement compliance is known.","",
         "![Load continuity](figures/wipe.svg)","",
         "There are five starts per implement, each run with reference (M) and execution (E) "
         "feedback. Both original models reproduce their source events, scene assets, "
         "states and all prior metrics exactly with the additional observer active. "
         "All ten same-press comparisons keep the robot motion request. The free sponge "
         "response can change wrist feedback. Forces are dry, idealized contact normals. "
         "The work gate uses 2–18 N over at least 120 mm, without a peak above 30 N, "
         "plus the original acquisition, placement, clearance and drive checks.","",
         "| Model | M | E | 4 kHz work only | 200 Hz distance, mm | 4 kHz distance, mm | Time below 0.05 N, % | Peak, N |",
         "|---|---:|---:|---:|---:|---:|---:|---:|"]
    def span(s,key,scale=1):
        a=[r[key]*scale for r in s]
        return f"{min(a):.2f}–{max(a):.2f}"
    for s in trials:
        good=[sum(v["accepted"] for v in s if v["mode"]==mode) for mode in ("M","E")]
        out.append(f"| {s[0]['item']} | {good[0]}/5 | {good[1]}/5 | {sum(v['full_work'] for v in s)}/10 | "
                   f"{span(s,'sampled_mm')} | {span(s,'within_mm')} | {span(s,'off',100)} | {span(s,'peak_N')} |")
    out+=["","The rigid proxy remains in both jaws but regularly loses the counter. "
          "Travel requires consecutive samples in the force window with both pads touching. "
          "It cannot count interruptions as continuous contact. Across 12,560 samples per "
          "wipe the largest rigid distance is 28.73 mm. The 200 Hz gate and 4 kHz audit "
          "agree on every pass decision. The brush completes the work section on all ten. "
          "On the changed room start its return misses the 25 mm tolerance with 36.51 mm "
          "and 46.62 mm endpoint error. E also loses terminal stability.","",
          "Nine independent normal sliders carry 20% of the mass. They use an assumed "
          "combined 2.2 N/mm spring, damping ratio 0.6, a pad up to 12 mm thick, "
          "and travel limited to 60% of thickness. Maximum individual compression "
          f"ranges {span(trials[1],'compression_mm')} mm at the original setting and "
          f"{span(trials[2],'compression_mm')} mm at the deeper one. Even at the "
          "original setting a modeled spring can spend 138 ms outside the work window "
          "without losing contact. There is no lateral pad deformation or measured "
          "viscoelastic, wet or bristle response. The change also discretizes the "
          "contact patch, so it cannot isolate stiffness alone.","",
          "Use the [compression and rebound check](../hardware/dry-pad.md) before "
          "committing to a hand, control or wrist change. Favor a readily available "
          "handled implement provisionally. Repeat the comparison using a measured "
          "force curve and independently check visible bounce and tangential slip. "
          "These dry strokes cannot establish soil removal, finish protection or "
          "wet dish safety.","",
          "[Per-attempt data](wipe.csv). `python -m scripts.wipe_report` regenerates "
          "this comparison. The first spring replay is "
          f"`python -m robot.run replay {trials[1][0]['run']}`.","",*sources(g)]
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(18_000_000):
        batch=groups(INPUTS)
        rows=results(batch)
        write_table(E/"wipe.csv",rows)
        panel(rows)
        (E/"wipe.md").write_text(report(batch,rows))
