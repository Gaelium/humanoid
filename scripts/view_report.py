"""Paired depth coverage from the mounted sensor, with scoring-only optical masks."""
import numpy as np

from scripts.cloth_report import E,groups,sources,style,save,plt,write_table
from scripts.home_report import label
from robot import home_view as h
from robot.storage import Budget
from robot.ledger import digest

INPUTS="onboard"


def results(g):
    rows=[]
    identity={}
    for r in g["onboard"]:
        c,m=r["initial"],r["metrics"]
        key=(c["task"],c["cell"])
        assert identity.setdefault(key,m["room_sha256"])==m["room_sha256"]
        assert r["mode"]=="A" and (r["outcome"]=="pass")==m["evidence"]
        assert c["camera_mount"]==m["view"]
        assert m["handle_px"]<=m["visible_px"]<=m["clear_px"]
        rows.append(dict(run=r["id"],task=c["task"],cell=c["cell"],seed=c["seed"],**m))
    assert len(rows)==225 and len(identity)==75
    assert len({(r["view"],r["task"],r["cell"]) for r in rows})==225
    return rows


def section(rows,view):
    return [v for v in rows if v["view"]==view]


def window(rows,view):
    sub=section(rows,view)
    x=[v["handle_px"] for v in sub]
    y=[v["blocked_fraction"] for v in sub if v["blocked_fraction"] is not None]
    return dict(count=sum(v["evidence"] for v in sub),minimum=min(x),q10=np.percentile(x,10),
                median=np.median(x),lost=sum(v["blocked_px"]>0 for v in sub),occlusion=np.median(y),
                maximum=max(y),mass=sub[0]["total_kg"])


def panel(g):
    style()
    tasks=[("spoon","same"),("sink","room")]
    f,axes=plt.subplots(2,3,figsize=(11.3,7.35))
    f.subplots_adjust(top=.76,bottom=.12,left=.051,right=.923,wspace=.04,hspace=.235)
    f.text(.05,.925,"Where the robot blocks its own view",size=18,weight="bold")
    f.text(.05,.87,"Simulated optical depth from stow   /   Fixed color scale   /   Dark pixels have no return",size=11)
    cm=plt.get_cmap("viridis").copy()
    cm.set_bad("#172832")
    for j,view in enumerate(h.EYES):
        for i,(name,cell) in enumerate(tasks):
            r=next(r for r in g["onboard"] if r["metrics"]["view"]==view and
                   r["initial"]["task"]==name and r["initial"]["cell"]==cell)
            c=r["initial"]
            _,m,v,_=h.initial(c,h.environment(c))
            camera,sensor,img=h.camera_frame(c,m,v)
            assert digest(img.tobytes())==r["metrics"]["image_sha256"]
            ax=axes[i,j]
            array=np.ma.masked_equal(img.astype(float),0)*.001
            im=ax.imshow(array,interpolation="nearest",cmap=cm,vmin=.28,vmax=1.63)
            # Mark the hidden projection on the score panel only. Never modify the input.
            ids=h.labels(m,v,sensor,True)
            expected=([m.geom("stem").id] if name=="spoon" else
                      [k for k in range(m.ngeom) if m.geom(k).name.startswith("wall")])
            iy,ix=np.nonzero(np.isin(ids,expected))
            for x,u in ((ix.min()-7,1),(ix.max()+7,-1)):
                for y,w in ((iy.min()-7,1),(iy.max()+7,-1)):
                    for color,lw in (("#172832",2.6),("white",1.2)):
                        ax.plot([x+7*u,x,x],[y,y,y+7*w],color=color,lw=lw)
            ax.axis("off")
            ax.set_title(f"{view.title()}    /    {r['metrics']['handle_px']} pixels",fontsize=10,pad=5)
        if j==0:
            for i,title in enumerate(("Spoon stem","Cup inside sink")):
                ax=axes[i,j]
                ax.text(-.13,.5,title,rotation=90,va="center",ha="center",
                        transform=ax.transAxes,weight="bold",fontsize=11)
    f.colorbar(im,cax=f.add_axes([.934,.12,.011,.64]),label="Range along optical axis, m")
    f.text(.05,.047,"White corners mark the target projection for scoring only. They use the same rays with the robot hidden.",size=10)
    save(f,"onboard")


def report(g,rows):
    assert [window(rows,q)["count"] for q in h.EYES]==[69,75,75]
    out=["# G8a · Where to put the depth camera","",
         "**Use the right post for the next motion trial.** On this development set "
         "the right and center views both meet the visibility floor in every case. "
         "The right post saves 265 g of modeled hardware. "
         "This is a stowed snapshot. It gives no grasp or recognition credit.","",
         "![Simulated depth](figures/onboard.svg)","",
         "Look from one of three alternative positions on the same outboard robot. "
         "These are separate models of one camera. Every view includes the actual "
         "robot surfaces, package, fixture and opaque first returns. Corresponding "
         "scenes share object, furniture, stow and noise seed. See the "
         "[mount sketch and allowances](../hardware/view.md).","",
         "| View | Pass | Fewest usable pixels | 10th percentile | Median | Any self-occlusion | Worst loss | Robot, kg |",
         "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for q in h.EYES:
        z=window(rows,q)
        out.append(f"| {q} | {z['count']}/75 | {z['minimum']} | {z['q10']:.1f} | {z['median']:.0f} | "
                   f"{z['lost']}/75 | {100*z['maximum']:.1f}% | {z['mass']:.3f} |")
    out+=["","Use at least 40 measured pixels on the named grasp region, spanning "
          "at least 4 pixels on the shorter image axis and 10 on the longer. "
          "The region is the vessel walls, utensil stem, jar body, drawer or cupboard bar, "
          "bin long sides, brush grip or whole target for other shapes. Span alone cannot "
          "ensure a reliable estimate. The right mount's weakest view is only 92 pixels. "
          "The scene distribution favors positive lateral target offsets. Include the "
          "other side and views during motion before finalizing a bracket.","",
          "### Every weak view","",
          "| Task | Cell | Position | Usable | Visible before dropout | Same rays without robot |",
          "|---|---|---|---:|---:|---:|"]
    for v in rows:
        if not v["evidence"]:
            out.append(f"| {label(v['task'])} | {v['cell']} | {v['view']} | {v['handle_px']} | "
                       f"{v['visible_px']} | {v['clear_px']} |")
    out+=["","The last column is a scoring counterfactual. All six occlusions "
          "are nearly complete before random sensor dropout. The assumed noise, "
          "reflectivity, calibration and camera envelope remain unmeasured. "
          "No observations have been collected on reflective or transparent real vessels.",
          "","Recreate the [paired values](onboard.csv) and figure with "
          "`python -m scripts.view_report`. Image regeneration checks the six displayed "
          "uint16 frames against the stored digests. "
          f"Replay a weak view with `python -m robot.run replay {next(v['run'] for v in rows if not v['evidence'])}`.",
          "",*sources(g)]
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(24_000_000):
        batch=groups(INPUTS)
        rows=results(batch)
        write_table(E/"onboard.csv",rows)
        panel(batch)
        (E/"onboard.md").write_text(report(batch,rows))
