"""G8d. Paired comparison with the same category and range map, with or without side planes."""
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import E,groups,write_table,style,plt,save,sources
from scripts.home_report import label
from scripts.sight_report import by_scene,detail

INPUTS="sightmove sidescan"
KEYS=("run","executed","accepted","warning","primary","stop_mm","planned_gap_mm","trajectory",
      "contact","flags","peak_N","drift_mm","tip_mm","seconds","initial_state","final_state")
EDGES=("error_x_mm","error_y_mm","error_top_mm","unmodeled_mm")
SURFACE=("bounded","height","start","end","clear","points","sign")


def matched(g):
    basis=by_scene([r for r in g["sightmove"] if r["mode"]=="A"])
    controls=by_scene([r for r in g["sightmove"] if r["mode"]=="E"])
    changes=by_scene(g["sidescan"])
    assert len(basis)==len(changes)==len(controls)==75
    for scene,a in basis.items():
        b=changes[scene]
        m,n=a["metrics"],b["metrics"]
        assert b["initial"]==dict(a["initial"],sense_sides=True)
        assert a["assets_sha256"]==b["assets_sha256"]
        for key in ("room_sha256","initial_sha256","image_sha256","observation","error"):
            assert m[key]==n[key]
        est=n["estimate"].copy()
        panels=est.pop("observed_sides",[])
        assert len(panels)==n["walls"]["detected"]
        if panels:
            assert est["skirt"]==panels[0]["sign"]
            est["skirt"]=0
        assert m["estimate"]==est
        if not panels:
            assert m=={k:v for k,v in n.items() if k!="walls"}
        assert a["retries"]==b["retries"]==a["interventions"]==b["interventions"]==0
        yield a,b,controls[scene]


def side_hit(r):
    return bool("collision" in r["events"] and "side_return" in detail(r)["contact"])


def results(g):
    data=[]
    for a,b,e in matched(g):
        x,y,z=map(detail,(a,b,e))
        n=b["metrics"]
        walls=n["walls"]
        faces=walls["faces"]
        views=n["estimate"].get("observed_sides",[])
        # Development set. Do not reuse this single-wall table for an alcove.
        assert len(faces)<=1 and len(views)<=1
        face=faces[0] if faces else {}
        view=views[0] if views else {}
        found=face.get("found",False)
        assert walls["false"]+int(found)==len(views)
        kept=x["trajectory"]==y["trajectory"] and x["executed"] and y["executed"]
        if kept:
            assert x["final_state"]==y["final_state"] and x["accepted"]==y["accepted"]
        index=n.get("selected")
        selected=n["stops"][index] if index is not None else {}
        contact=" ".join(selected.get("screen",{}).get("pair",[]) or [])
        data.append(dict(task=x["task"],cell=x["cell"],room=x["room"],image=n["image_sha256"],
                         present=len(faces),wall_sign=face.get("sign"),found=int(found),spurious=walls["false"],
                         **{k:face.get(k) for k in EDGES},**{k:view.get(k) for k in SURFACE},
                         known=z["accepted"],reference=z["run"],before_wall=int(side_hit(a)),
                         after_wall=int(side_hit(b)),after_screen=contact,
                         different=int(x["trajectory"]!=y["trajectory"]),delta=y["accepted"]-x["accepted"],
                         **{p+k:v[k] for p,v in (("before_",x),("after_",y)) for k in KEYS}))
    return data


def selected(g):
    pairs=list(matched(g))
    choices={}
    for a,b,e in pairs:
        x,y=detail(a),detail(b)
        if side_hit(a):
            choices.setdefault("first",(a,b))
            if x["task"]=="cupboard":
                choices.setdefault("cupboard",(a,b))
        if x["task"]=="bin" and x["trajectory"]!=y["trajectory"]:
            choices.setdefault("bin",(a,b))
        if x["accepted"]>y["accepted"]:
            choices.setdefault("loss",(a,b))
    return list({r["id"]:r for pair in choices.values() for r in pair if r["metrics"]["executed"]}.values())


def panel(g,rows):
    """Depth, side bounds and consequences for the robot. Ground truth is only for scoring."""
    from robot.home_view import environment,initial,camera_frame
    from robot.ledger import digest
    style()
    f=plt.figure(figsize=(12,8.5))
    f.text(.055,.94,"What the depth camera could see beside the counter",size=18,weight="bold")
    f.text(.055,.894,"One simulated range frame    /    Same category and target fit    /    Side inference changes the approach",size=11)
    cm=plt.get_cmap("viridis").copy()
    cm.set_bad("#081d2b")
    for j,task in enumerate(("plate","mug","spoon")):
        q=next(r for r in rows if r["task"]==task and r["cell"]=="room")
        b=next(r for r in g["sidescan"] if r["id"]==q["after_run"])
        c=b["initial"]
        d=environment(c)
        _,model,datum,_=initial(c,d)
        camera,_,im=camera_frame(c,model,datum)
        assert digest(im.astype("<u2").tobytes())==q["image"]
        left=.062+j*.309
        top=f.add_axes((left,.545,.26,.28))
        top.imshow(np.ma.masked_equal(im,0)*.001,interpolation="nearest",cmap=cm,vmin=.28,vmax=1.9)
        top.set_title(label(task)+"    /    "+("Side missed" if not q["found"] else
                      "Top visible" if q["bounded"] else "Top uncertain"),size=12,pad=8)
        top.axis("off")
        # A vertical slice on the true wall plane, shown only as a diagnostic.
        x,y,z=camera.cloud(im).T
        a,b=d["drive"]+d["front"]-.156,d["drive"]+d["wall"]-.35
        y0=d["skirt"]*(d["aisle"]*.5-.021)
        ix=(abs(y-y0)<.012)&(x>.1)&(x<1.65)&(z>.05)
        ax=f.add_axes((left,.253,.26,.235))
        ax.set_facecolor("#f6f8fa")
        if q["found"]:
            ax.fill_between([q["start"],q["end"]],q["height"],color="#cbebe5")
        ax.scatter(x[ix],z[ix],color="#0d6774",s=.5,alpha=.5,lw=0,rasterized=True)
        ax.plot([a,a,b,b],[0,1.09,1.09,0],color="#af4923",lw=1.6,ls="--")
        ax.set(xlim=(0,1.66),ylim=(0,1.73),yticks=[0,.5,1.,1.5],xticks=[0,.5,1.,1.5],xlabel="Forward, m")
        if j==0:
            ax.set_ylabel("Height, m")
        words=lambda w:"Pass" if q[w+"_accepted"] else "Miss" if q[w+"_executed"] else "Veto"
        f.text(left+.13,.146,f"Target only    {words('before')}      →      With sides    {words('after')}",
               size=10,ha="center",weight="bold")
    f.text(.055,.081,"Scoring view    /    Points within 12 mm of the true inner face    •    Teal fill is modeled occupancy    •    Dashed orange is the real simulated panel",size=10)
    f.text(.055,.036,"Top row shows optical depth from 0.28 to 1.90 m. Dark pixels have no return. The lower views are diagnostic slices and never enter planning.",size=10)
    save(f,"sides")


def report(g,rows,clips):
    menu=[]
    def add(line=""):
        menu.append(line)
    def t(vals,*keys):
        return " | ".join(str(sum(r[k] or 0 for r in vals)) for k in keys)
    changed=[r for r in rows if r["different"]]
    gains=[r for r in rows if r["delta"]==1]
    losses=[r for r in rows if r["delta"]==-1]
    rescued=[r for r in gains if r["before_wall"]]
    veto=[r for r in changed if not r["after_executed"]]
    keep=[r for r in changed if r["before_executed"] and r["after_executed"]]
    assert len(rows)==75 and len(changed)==15 and len(gains)==7 and len(losses)==1
    assert len(rescued)==5 and len(veto)==6 and len(keep)==8
    assert all(r["after_accepted"]<=r["known"] for r in rows)
    add("# G8d · Reaching around the room the camera sees")
    add()
    add("**60/75 complete actions with side planes, 54/75 without.** "
        "All five wrist strikes became passes. Another two gains came from the bowl and rack. "
        "One previously successful mug motion was refused. These are the same development scenes "
        "used to construct the side detector. Both trials use the same robot, camera, target "
        "estimates and feedback. No retries or intervention.")
    add()
    add("![Visible and missing sides](figures/sides.svg)")
    add()
    add("The controller uses a single range frame taken at rest. It identifies near vertical "
        "surfaces, inflates them and selects an existing arm, base stop and deployment path. "
        "It can decline a request before moving. The lower plots above use known geometry for "
        "scoring only. The rear partitions beyond the dashed near panel can be taller.")
    add()
    add("| Starts | N | Ran before | Pass before | Ran after | Pass after | Known E | First strike before | After | Grip alerts before | After |")
    add("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for k in ("nominal","same","item","room","both","total"):
        data=[r for r in rows if k=="total" or r["cell"]==k]
        add(f"| {k.title()} | {len(data)} | "+t(data,"before_executed","before_accepted","after_executed",
            "after_accepted","known","before_wall","after_wall","before_warning","after_warning")+" |")
    add()
    add("Keep every refusal in the denominator. Each pass includes the original contact, "
        "retention, motion, release, withdrawal, stability and task gates including the 10 N "
        "excess load screen where applicable. A strike counts first recorded interference with "
        "a side panel. The 20 ms delay applies to motor commands. Grip and carry alerts use "
        "local values and remain passive. See [all 75 pairs](sides.csv).")
    add()
    found=[r for r in rows if r["found"]]
    present=[r for r in rows if r["present"]]
    bounded=[r for r in found if r["bounded"]]
    assert len(found)==28 and len(present)==30 and len(bounded)==18
    add("## When to believe the plane")
    add()
    add(f"Found {len(found)} of {len(present)} near returns and {t(rows,'spurious')} spurious faces. "
        "All 45 open scenes kept their original motion. Both misses concern the spoon, where "
        "clipping leaves only a small patch. Both motions passed despite the missing surface.")
    add()
    add("| Fitted surfaces | N | Raw front error, mm | Raw inner distance error, mm | Raw top error, mm | Largest uncovered inward extent, mm |")
    add("|---|---:|---:|---:|---:|---:|")
    for k,f in (("Top bounded",bounded),("Top unknown",[r for r in found if not r["bounded"]]),("All detections",found)):
        span=lambda key:f"{min(v[key] for v in f):+.2f} to {max(v[key] for v in f):+.2f}"
        add(f"| {k} | {len(f)} | {span('error_x_mm')} | {span('error_y_mm')} | {span('error_top_mm')} "
            f"| {max(v['unmodeled_mm'] for v in f):.2f} |")
    add()
    add("Positive front error means detection starts too far from the robot. "
        "Positive inner error means a larger aisle. Positive top error means taller. "
        "The final column checks front, inner, rear and top bounds after inflation, from the "
        "inside of the workspace only. It excludes missed faces. Unknown tops are extended "
        "to 1.65 m. The full room, hidden surfaces, thickness, arbitrary oblique walls and "
        "objects outside the field of view are still unverified.")
    add()
    add("## Every changed command or decision")
    add()
    add("| Action | Scene | Before | After | Effect | Overlap veto or first contact | Source |")
    add("|---|---|---|---|---|---|---|")
    for r in changed:
        def decision(p):
            if not r[p+"_executed"]:
                return "Refused"
            credit="Pass" if r[p+"_accepted"] else "Miss"
            return f"{credit}, {r[p+'_primary'].upper()} at {r[p+'_stop_mm']:+.0f} mm"
        gain={1:"Gain",0:"Unchanged",-1:"Loss"}[r["delta"]]
        contact=r["before_contact"] or "—"
        if not r["after_executed"]:
            contact=f"{r['after_screen']} {r['after_planned_gap_mm']:.2f} mm"
        add(f"| {label(r['task'])} | {r['cell']} | {decision('before')} | {decision('after')} | {gain} "
            f"| {contact} | `{r['after_run']}` |")
    add()
    bowl=next(r for r in gains if r["task"]=="bowl")
    add(f"Eight executing pairs changed paths. Cupboards switched hands, both drawers changed "
        f"stop by 167 mm and the bowl's excess load changed from {bowl['before_peak_N']:.2f} to "
        f"{bowl['after_peak_N']:.2f} N. A rack motion became available. Six motions became "
        "refusals, one on a previously successful start. A two-hand action lists the primary "
        "hand. In the known-geometry reference the two mug scenes and one brush request also pass.")
    add()
    add(f"Replay the mug refusal with `python -m robot.run replay {losses[0]['after_run']}`. "
        "A second viewpoint can test whether the upper arm would really hit the side. "
        "The earlier loaded mug still slipped on one of the starts. Recovering a command "
        "does not guarantee grasp quality. Test these separately under changed layouts.")
    add()
    add("## Footage")
    add()
    add(f"[{len(clips)} uncut originals](sidefilm.json) cover the first changed loss, the "
        "first side strike, a cupboard and the first changed bin. The mug veto has no "
        "physical motion to show. Inspect each pair before and after in `sidefilm` order "
        "using the recorded source IDs. Rebuild the figure and report with "
        "`python -m scripts.side_report`. The motion columns below include all modes "
        "in each source and precede any extra load exclusions.")
    return "\n".join([*menu,"",*sources(g)])+"\n"


if __name__=="__main__":
    import argparse
    from scripts.home_film import inspect
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records-only",action="store_true",
                        help="Verify the tracked manifest without opening the original local films")
    args=parser.parse_args()
    with Budget().reserve(24_000_000):
        g=groups(INPUTS+" sidefilm")
        clips=inspect("sidefilm",g,not args.records_only)
        rows=results(g)
        write_table(E/"sides.csv",rows)
        panel(g,rows)
        (E/"sides.md").write_text(report(g,rows,clips))
