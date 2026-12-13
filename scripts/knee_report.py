"""F36j CPU and F36k. Does the shared clock deliver the requested squeeze?"""
import numpy as np
from robot.series import SPRINGS
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.jaw_slots import cases
from scripts.knee_trials import SPRING,SCALE,CONTROL,SHIFTS,sweep,choose,option,verify_cases
from scripts.shaft_report import bench

INPUTS="slotscpu kneeprobe kneefine"
METHOD=("native","warp")
PULSES=(2.3,20.)


def evaluate(r,c):
    m=r["metrics"]
    for k,v in c.items():
        assert r["initial"][k]==v
    a=bench(r)
    tag=c["jaw_tags"]
    shared=c["jaw_wire"]=="three"
    bus=[m[name+"_drive"]["bus"] for name in METHOD]
    for q in bus:
        assert (q["read_us"],q["apply_us"])==(250 if tag=="b" else 0,750 if shared else 0)
        assert q["reads"]==q["writes"]==2000 and 0.<=q["peak_norm"]<=.79
    u,v=(m[key] for key in METHOD)
    force=c["pulse"]
    err=max(abs(z["seat_N"]/force-1.) for z in (u,v))
    limit=.2 if force==2.3 else .1
    agreement=abs(u["seat_N"]-v["seat_N"])<=max(.25,.1*abs(u["seat_N"]))
    assert agreement==("seat_N" not in r["events"])
    a.update(slot=tag.upper() if shared else "Loop",reads=bus[0]["reads"],writes=bus[0]["writes"],
             read_us=bus[0]["read_us"],apply_us=bus[0]["apply_us"],native_pwm=bus[0]["peak_norm"],
             warp_pwm=bus[1]["peak_norm"],force_agreement=agreement,error=err,passed=r["outcome"]=="pass")
    for key in ("seat_N","touch_ms","last_ms","shaft_peak","slide_peak","final_mm"):
        a["diff_"+key]=v[key]-u[key]
    if "seat" in m:
        assert (err>limit)==("regulation" in r["events"])
        assert bool(m["native_flags"]+m["warp_flags"])==("drive_limit" in r["events"])
    return a


def slot_rows(rows):
    items=[]
    for r,c in zip(rows,cases(),strict=True):
        a=evaluate(r,c)
        control=rows[r["case"]%12]
        assert r["assets_sha256"]==control["assets_sha256"]
        a.update(loop_id=control["id"])
        for kind in METHOD:
            u=r["metrics"][kind]
            v=control["metrics"][kind]
            for key in ("seat_N","touch_ms","last_ms","shaft_peak","slide_peak","final_mm","close_mm"):
                a[kind+"_clock_"+key]=u[key]-v[key]
        items.append(a)
    return items


def results(g):
    slots=slot_rows(g["slotscpu"])
    choice=choose(g["kneeprobe"])
    assert choice==("middle",100)
    output=[]
    for name,seq in [("kneeprobe",sweep()),("kneefine",verify_cases(choice))]:
        for r,c in zip(g[name],seq,strict=True):
            a=evaluate(r,c)
            spring,scale=option(c)
            law=SPRINGS[spring]
            old=g["slotscpu"][c["slot_case"]]
            a.update(source=old["id"],spring=spring,scale_um=scale,shift_um=c["shift_um"],
                     stroke_mm=law.travel(36.)*1000,transition_N=law.k*law.dead,
                     knee_mm=1000*(law.play+law.dead))
            if option(c)==CONTROL and c["shift_um"]==0:
                pri=old["metrics"]
                assert r["assets_sha256"]==old["assets_sha256"]
                assert {k:v for k,v in r["metrics"].items() if k!="seat"}==pri
                assert [x for x in r["events"] if x not in ("regulation","drive_limit")]==old["events"]
            for kind in METHOD:
                d=r["metrics"]["seat"][kind]
                assert d["lo_N"]-1.e-6<=a[kind+"_seat_N"]<=d["hi_N"]+1.e-6
                assert d["changes"]<40 and (d["changes"]==0)==(len(d["registers"])==1)
                assert 0<=d["beyond"]<=1
                for k,v in d.items():
                    a[kind+"_"+k]=" ".join(map(str,v)) if k=="registers" else v
            output.append(a)
    return slots,output


def plot(g):
    _,rows=results(g)
    data=[r for r in rows if r["hz"]==48000]
    fig,axs=plt.subplots(2,2,figsize=(11,7.8))
    fig.subplots_adjust(left=.084,right=.965,top=.814,bottom=.114,wspace=.27,hspace=.53)
    fig.suptitle("A second spring engages too soon for a light grasp",x=.044,y=.97,
                 fontsize=17,ha="left",weight="bold")
    fig.text(.044,.90,"Symmetric stop   /   both motor models and read slots   /   48 kHz   /   100 µm slide scale",fontsize=11)
    for i,force in enumerate(PULSES):
        ax=axs[0,i]
        tol=(.2,.1)[i]*force
        ax.axhspan(force-tol,force+tol,color="#e6f3ec")
        ax.axhline(force,color="#627482",lw=1,ls="--")
        for j,key in enumerate(("staged","middle")):
            part=[r for r in data if r["spring"]==key and r["pulse_N"]==force]
            color=COLORS[1-j]
            for l,k in enumerate(METHOD):
                label=key.title()+" · "+("MuJoCo","Warp")[l]
                ax.scatter([r["shift_um"]+6*j+2.4*l-4.2 for r in part],[r[k+"_seat_N"] for r in part],
                           label=label,s=30,c=color,alpha=.82,marker=("o","x")[l])
        ax.set_ylabel("Mean normal force (N)")
        ax.set_xlabel("Stop shift per side (µm)")
        ax.set_title(f"{force:g} N request",loc="left")
        ax.set_xticks(sorted(SHIFTS))
        if i==1:
            fig.legend(*ax.get_legend_handles_labels(),loc="lower center",ncol=4,frameon=False,
                       bbox_to_anchor=(.51,.002),fontsize=9)
    subset=[r for r in data if r["pulse_N"]==PULSES[0] and r["shift_um"]==0]
    for j,key in enumerate(("staged","middle")):
        ax=axs[1,j]
        ax.axvline(2.85,color="#617989",ls="--",lw=1.1)
        ax.axvline(2.95,color="#617989",ls="--",lw=1.1)
        items=sorted([r for r in subset if r["spring"]==key],key=lambda r:(r["slot"],r["motor"]))
        for i,r in enumerate(items):
            for l,k in enumerate(METHOD):
                y=i+.13-.26*l
                x=r[k+"_mean_mm"]
                q=r[k+"_mean_read_mm"]
                color=COLORS[1-j]
                ax.plot([q,x],[y,y],alpha=.5,c=color,lw=1)
                ax.scatter(x,y,c=color,s=30,marker=("o","x")[l],zorder=3)
                ax.scatter(q,y,facecolors="white",edgecolors=color,marker="s",s=26)
        ax.set_yticks(range(4),[r["motor"]+" · "+r["slot"] for r in items])
        ax.set_ylim(3.45,-.45)
        ax.set_xlim(2.79,3.01)
        ax.set_xticks([2.8,2.85,2.90,2.95,3.0])
        ax.set_title(key.title()+"   /   2.3 N at zero shift",loc="left")
        ax.set_xlabel("Slide and mean register □ (mm)")
    save(fig,"knee")


def describe(values):
    return f"{min(values):.3f}–{max(values):.3f}"


def report(g):
    slots,rows=results(g)
    fine=[x for x in rows if x["hz"]==48000]
    trial=[x for x in rows if x["hz"]==8000]
    selected=[x for x in fine if x["spring"]=="middle"]
    pivot=[x for x in fine if x["slot"]=="A" and x["motor"]=="M1"
           and x["pulse_N"]==2.3 and x["shift_um"]==0]
    def stat(data,key):
        return [a[k+"_"+key] for a in data for k in METHOD]
    def count(data):
        return sum(r["passed"] for r in data)
    note=["# Can the same jaw regulate a light pinch and a tool grip?",
          "","![Two requested forces and the light-load slide readings](figures/knee.svg)","",
          "## F36j · shared jaw clock on CPU","",
          "Apply the 1 ms poll cycle and 5 ms reference to a free shaft",
          "driving both slides on a symmetric compliant stop. MuJoCo",
          "4.1.0 and Warp 1.20.1 on CPU each execute the same two-second",
          f"motion. {count(slots)}/36 pairs agree within the predeclared bounds.",
          "All nine differences concern seated reaction at 2.3 N.",
          "Each side has 2,000 reads and writes per drive model. The",
          "applied peak reaches 79% in both. The zero-delay control",
          "and two delayed slots share the same stop and slide mass.",
          "A reads at 0 µs, B at 250 µs. Both apply at 750 µs. The",
          "controller phase unit test compares held and pending effort",
          "under matched state inputs. Closed-loop motor motion differs.",
          "The original timing transfer fails until the force issue is",
          "resolved and the CUDA paths have been checked.","",
          "| Clock | Rate kHz | Agree | Δ seat N | Δ position mm | Δ first ms | Δ last ms | Flags on drive |",
          "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for slot in ("Loop","A","B"):
        for hz in (4000,8000,48000):
            part=[x for x in slots if x["slot"]==slot and x["hz"]==hz]
            def diff(k):
                return max(abs(x[k]) for x in part)
            flags=sum(bool(x["native_flags"] or x["warp_flags"]) for x in part)
            note.append(f"| {slot} | {hz//1000} | {count(part)}/4 | {diff('diff_seat_N'):.3f} | "
                        f"{diff('position_mm'):.3f} | {diff('diff_touch_ms'):.3f} | "
                        f"{diff('diff_last_ms'):.3f} | {flags} |")
    note+=["","Each difference column is the largest absolute difference",
           "between solvers. [All 36 pairs](knee_slots.csv) also include",
           "changes within each solver from removing the delay. The position",
           "comparison checks every step. Mean seated force agreement alone",
           "does not check whether either model delivers the requested force.",
           "","## F36k · change the low-force spring","",
           "Keep 45 µm of play, 30 N/mm after engagement and the same",
           "drive. Compute the force command with each profile's own",
           "static inverse. All eight original 8 kHz and eight nominal",
           "48 kHz controls reproduce every earlier metric and event",
           "after removing the extra seat summary and new checks.","",
           "| Profile | Scale µm | N/mm | Knee N | Travel at 36 N, mm | Passed / 8 | Max error % |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for scale in SCALE:
        for name in SPRING:
            part=[x for x in trial if x["spring"]==name and x["scale_um"]==scale]
            k=SPRINGS[name]
            note.append(f"| {name.title()} | {scale} | {k.k/1000:.1f} | {k.dead*k.k:.2f} | "
                        f"{k.travel(36.)*1000:.3f} | {count(part)} | {100*max(x['error'] for x in part):.2f} |")
    note+=["","Select Middle on the existing 100 µm increment by the",
           "registered rule. The finer sensor is a hypothetical alternative.",
           "Long fits within 2.90 mm and has the lowest worst error",
           "with the 25 µm model. It misses one coarser-scale check.",
           "The fine step comparison varies each stop position while",
           "keeping the encoder origin fixed.","",
           "| Profile | Shift µm | Passed | 2.3 N mean | 20 N mean | Worst error % | Peak deflection mm |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for name in ("staged","middle"):
        for shift in sorted(SHIFTS):
            part=[x for x in fine if x["spring"]==name and x["shift_um"]==shift]
            lo,hi=[describe(stat([x for x in part if x["pulse_N"]==v],"seat_N")) for v in PULSES]
            note.append(f"| {name.title()} | {shift:+} | {count(part)}/8 | {lo} | {hi} | "
                        f"{100*max(x['error'] for x in part):.2f} | {max(stat(part,'deflection_mm')):.3f} |")
    note+=["","At nominal M1 in A with 2.3 N requested, the original spring",
           f"settles at {pivot[0]['native_mean_mm']:.4f} and {pivot[0]['warp_mean_mm']:.4f} mm.",
           "The two means fall on opposite sides of 2.85 mm. They",
           "produce different counts and both spend the whole settled",
           "window beyond the 1.65 N transition. Increasing sensor",
           "resolution alone leaves large errors. The redesigned spring",
           f"remains below its knee for {100*(1.-max(stat([r for r in selected if r['pulse_N']==2.3],'beyond'))):.1f}% or more of every light-load",
           "window in this screen. Keep the current scale provisionally.",
           "The upper plot offsets series horizontally for legibility.",
           "The lower squares mark mean registers, with dashed boundaries",
           "between adjacent counts. Forces are means over 1.10–1.30 s.",
           "The shaded bands span ±20% at 2.3 N and ±10% at 20 N.","",
           "A static 36 N extension is a sizing check. The two grip",
           "requests use a symmetric 30 N/mm stop with 80 N s/m damping.",
           "This does not validate mounting clearance, fatigue, unknown",
           "object stiffness, cloth pickup or the actual controller.",
           "Recheck dish and tool transfer before selecting the spring.",
           "The asset digest covers the native model. Stop position is an",
           "external force parameter in the hashed configuration.","",
           "[All 144 spring trials](knee.csv). Regenerate via",
           "`python -m scripts.jaw_slots` and `python -m scripts.knee_trials`,",
           "run slotscpu and kneeprobe with the isolated environment,",
           "then `python -m scripts.knee_trials select`, run kneefine",
           "and use `python -m scripts.knee_report`.",""]
    return "\n".join(note+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        data=groups(INPUTS)
        a,b=results(data)
        write_table(E/"knee_slots.csv",a)
        write_table(E/"knee.csv",b)
        plot(data)
        (E/"knee.md").write_text(report(data))
