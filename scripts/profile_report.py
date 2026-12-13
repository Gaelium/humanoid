"""F38z. Verify every compiled mass and shape before comparing paired plate transfers."""
from collections import defaultdict
from functools import lru_cache
import json

import mujoco as mj
import numpy as np

from robot import cycle,cad_load
from robot.ledger import digest,canonical
from robot.storage import Budget
from scripts import common_report,load_profile
from scripts.cloth_report import E,groups,sources,write_table,style,plt,save,COLORS
from scripts.drive_sample import low,high,count

INPUTS="nosearea loadprofile"
LEVELS=("estimate",*cad_load.LEVELS)
LABELS=("Estimate","Solid","Wrap","Assembly","Guard","Allowance")
TERMS=("lower_mm","slip_mm","spring_N","wrist_Nm","tip_mm","shaft_mm_s","slider_mm_s","duty_ratio")


def inertia(m,name,expected):
    """Recover the full inertia from the compiled principal axes."""
    g,x,j=expected
    body=m.body(name)
    a=np.zeros(9)
    mj.mju_quat2Mat(a,body.iquat)
    axes=a.reshape(3,3)
    tensor=axes@np.diag(body.inertia)@axes.T*1.e9
    assert abs(1000.*body.mass[0]-g)<1.e-6
    assert np.linalg.norm(1000.*body.ipos-x)<1.e-6
    error=np.linalg.norm(j-tensor)/np.linalg.norm(j)
    assert error<1.e-5
    return error


def compiled(case,prior,build=cycle.build):
    key=case["build_mass"]
    _,m,_,xml,*_=build(case)
    for name in ("actuator_gainprm","actuator_biasprm","actuator_ctrlrange","actuator_forcerange",
                 "jnt_range","dof_frictionloss","dof_damping","geom_friction","geom_quat",
                 "geom_contype","geom_conaffinity","geom_solref","geom_solimp","geom_bodyid",
                 "body_pos","body_quat","qpos0"):
        np.testing.assert_array_equal(getattr(m,name),getattr(prior,name))
    for name in ("geom_pos","geom_size"):
        changed=np.flatnonzero(np.any(getattr(m,name)!=getattr(prior,name),axis=1))
        assert {m.geom(int(i)).name for i in changed}==({"acarrier","bguide"} if key in ("guard","margin") else set())
    checks=[]
    moved=set()
    for tag in "ab":
        for j,side in enumerate("lr"):
            name=tag+side+"finger"
            moved.add(name)
            checks.append(inertia(m,name,cad_load.moving(key,j)))
        if key in ("solid","wrap"):
            continue
        name=tag+"wrist"
        ratio=(prior.body(name).mass[0]-(.115 if tag=="a" else 0.))/.365
        hand,drive=cad_load.stationary(key,ratio)
        moved.add(name)
        checks.append(inertia(m,name,cad_load.combine(hand if tag=="b" else hand+drive)))
        if tag=="b":
            moved.add("bsled")
            checks.append(inertia(m,"bsled",cad_load.combine(drive)))
        if key in ("guard","margin"):
            geom=m.geom("acarrier" if tag=="a" else "bguide")
            np.testing.assert_allclose(1000*np.array([geom.pos-geom.size,geom.pos+geom.size]),cad_load.BOUND)
    same=[i for i in range(m.nbody) if m.body(i).name not in moved]
    assert m.nbody==prior.nbody and len(same)==m.nbody-len(moved)
    for name in ("body_mass","body_inertia","body_ipos","body_iquat"):
        np.testing.assert_allclose(getattr(m,name)[same],getattr(prior,name)[same],atol=1.e-12,rtol=0.)
    return digest(xml.encode()),len(checks),max(checks)


@lru_cache(maxsize=64)
def builds(raw,models):
    c=json.loads(raw)
    _,m,_,xml,*_=cycle.build(c)
    result={"estimate":(digest(xml.encode()),0,0.)}
    for k in models[1:]:
        result[k]=compiled(dict(c,build_mass=k),m)
    return result


def paired(seq,levels=LEVELS):
    data=[]
    collection={}
    for r in seq:
        c=r["initial"]
        k=(c["matched_case"],round(.001/c["dt"]),c.get("build_mass","estimate"))
        assert k not in collection and c["model"]=="cycle"
        collection[k]=r
    for index,khz,key in sorted(collection):
        if key!="estimate":
            continue
        first=collection[index,khz,key]
        c=first["initial"]
        table=builds(canonical(c),levels)
        reference=last=None
        for level in levels:
            r=collection[index,khz,level]
            assert r["initial"]==(c if level=="estimate" else dict(c,build_mass=level))
            hash_,bodies,error=table[level]
            assert hash_==r["assets_sha256"]
            q=common_report.audit(r)
            if last is None:
                reference=last=q.copy()
            s=r["metrics"]["guide_sweep"]
            assert s["half_mm"]==([17.1,82.,26.] if level in ("guard","margin") else [9.,75.,26.])
            m=r["metrics"]
            raw=m["rim"]
            q.update(index=index,khz=khz,level=level,control=reference["id"],preceding=last["id"],
                     raw_guide_mm=raw["guide_mm"],raw_guide_s=raw["guide_s"],support_bound_mm=raw["bound_mm"],
                     guide_N=raw["guide_N"],guide_ms=raw["guide_ms"],
                     nearest_housing_mm=min(x["mm"] for x in m["housing"].values()),
                     changed=last["events"]!=q["events"],tensor_count=bodies,max_tensor_error=error,
                     nearest_s=s["closest_s"],uncertainty_um=s["uncertainty_um"],checks=s["samples"],
                     clearance_room_mm=s["lower_mm"]-2.,diameter_mm=round(c["radius"]*2000))
            for t in TERMS:
                q["from_control_"+t]=q[t]-reference[t]
                q["from_preceding_"+t]=q[t]-last[t]
            last=q
            data.append(q)
    assert len(data)==len(seq)
    clocks=defaultdict(dict)
    for q in data:
        clocks[q["index"],q["level"]][q["khz"]]=q
    for by_rate in clocks.values():
        assert set(by_rate)=={4,8}
        a,b=[by_rate[k] for k in (4,8)]
        for q,s in ((a,b),(b,a)):
            assert dict(collection[q["index"],q["khz"],q["level"]]["initial"],dt=.000125)==collection[b["index"],8,b["level"]]["initial"]
            q.update(other=s["id"],paired=q["band"] and s["band"] and abs(b["slip_mm"]-a["slip_mm"])<=1.)
            for t in TERMS:
                q["fast_minus_slow_"+t]=b[t]-a[t]
    return data


def results(g):
    assert [r["initial"] for r in g["loadprofile"]]==list(load_profile.cases())
    ref=[r for r in g["nosearea"] if r["initial"].get("strip_span")==.064]
    assert len(ref)==16
    for x,y in zip(g["loadprofile"][2::5],g["loadprofile"][3::5],strict=True):
        a,b=x["metrics"],y["metrics"]
        assert all(a[k]==b[k] for k in a if k not in ("guide_sweep","housing","rim"))
        assert all(a["rim"][k]==b["rim"][k] for k in a["rim"] if k not in ("bound_mm","bound_s","drive","guide_mm","guide_s"))
        assert all(a["housing"][k]==b["housing"][k] for k in a["housing"] if not k.endswith(("-acarrier","-bguide")))
        np.testing.assert_array_equal(np.delete(a["rim"]["drive"],1,axis=1),np.delete(b["rim"]["drive"],1,axis=1))
    return paired(ref+g["loadprofile"])

def plot(g):
    z=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.1,5.4))
    fig.subplots_adjust(left=.073,right=.976,top=.775,bottom=.231,wspace=.225)
    fig.text(.03,.932,"The larger guard consumes 4.17–5.25 mm of plate clearance",fontsize=15.5,weight="bold")
    fig.text(.03,.87,"Prepared dishwasher transfers   /   reference commands   /   original estimate and five mass or housing changes on each of 16 starts",color="#435d6d",fontsize=9.7)
    by_case=defaultdict(list)
    for r in z:
        by_case[r["index"],r["khz"]].append(r)
    for i,trial in enumerate(by_case.values()):
        for ax,k in zip((a,b),("lower_mm","spring_room_N")):
            y=[v[k] for v in trial]
            if k=="lower_mm":
                color=COLORS[int(trial[0]["task"]=="Unload")]
                label=trial[0]["task"] if i in (0,8) else None
            else:
                color=COLORS[int(trial[0]["motor"]=="M6")]
                label=trial[0]["motor"] if i in (0,2) else None
            ax.plot(range(6),y,"o-",lw=1.,ms=3.,label=label,c=color,alpha=.77 if trial[0]["khz"]==4 else .46)
    for ax,limit,ylabel in zip((a,b),(2.,0.),("Minimum lower bound (mm)","Room below 36 N per jaw (N)")):
        ax.set(xticks=range(6),xticklabels=LABELS,ylabel=ylabel)
        ax.tick_params(axis="x",labelrotation=16,labelsize=8.6)
        ax.axhline(limit,color="#394759",ls=":",lw=1.15)
        ax.legend(loc="best",ncol=2,frameon=False,fontsize=8.4)
    a.set_title("A    Guide to plate",loc="left",fontsize=11)
    b.set_title("B    Peak internal spring reaction",loc="left",fontsize=11)
    fig.text(.032,.04,"Dark lines use 4 kHz, light lines 8 kHz. The allowance is 75 g per carrier plus 10 g per slide. Dotted lines mark the development thresholds.",
             fontsize=8.95,color="#435d6d")
    save(fig,"loadprofile")

def report(g):
    rows=results(g)
    current=[r for r in rows if r["level"]!="estimate"]
    assert len(current)==count(current,"band")==count(current,"paired")==80
    roomy=[r for r in rows if r["level"]=="guard"]
    closest=min(current,key=lambda r:r["lower_mm"])
    high_load=max(current,key=lambda r:r["spring_N"])
    negative=[r for r in current if r["raw_guide_mm"]<0]
    assert closest["level"]=="margin" and high(current,"guide_N")==0.
    lines=["# F38z · what reaches the plate first","",
        "![Plate clearance and internal load reserve](figures/loadprofile.svg)","",
        "All 80 new M transfers clear the retained checks.",
        f'Expanding the housing alone reduces minimum clearance',
        f'by {-high(roomy,"from_preceding_lower_mm"):.2f} to {-low(roomy,"from_preceding_lower_mm"):.2f} mm on the 16 paired starts. The',
        "plate paths and drive readings do not change in that",
        "comparison. With the extra mass allowance the least",
        f'remaining clearance is {closest["lower_mm"]:.4f} mm, only',
        f'**{closest["clearance_room_mm"]:.4f} mm** above the 2 mm criterion.',
        "Keep the expanded geometry for subsequent checks.","",
        "## Common assisted motion","",
        "M means a known scene and a reference path on the two",
        "arms and base. Use the same registered start, gains,",
        "24 cm or 22 cm plate, rack, object fixture, end shape",
        "and timing within each comparison. The linked slide",
        "uses the ideal Early spring and the 64 mm strip with",
        "a 104 mm heel. None of these tests identifies a real",
        "drive, actual plate, housing tolerance or wet grasp.","",
        "The 16 estimates are the [original controls](common.md).",
        "Solid and Wrap replace only the pad moments with the",
        "[modeled components](end64.md) including fasteners.",
        "Assembly uses the unequal complete slides and the",
        "original carrier tensors. Guard replaces the guide box",
        "at X = 88–106 mm with one at 87.2–121.4 mm and extends",
        "its half-width from 75 to 82 mm. Allowance adds 75 g",
        "per carrier and 10 g per slide. Keep the [new cartridge](early_fit.md)",
        "mass difference separate. Unknown masses are hypothetical.",
        "The assembly uses a static mass approximation for internal",
        "motion except for the explicit rotor.","",
        "| Change | Pass | Minimum gap (mm) | Peak slip (mm) | Largest 4–8 kHz slip change (mm) | Peak spring (N) | Peak wrist (N m) | Tip margin (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for k,name in zip(LEVELS,LABELS,strict=True):
        a=[r for r in rows if r["level"]==k]
        lines.append(f'| {name} | {count(a,"band")}/{len(a)} | {low(a,"lower_mm"):.4f} | {high(a,"slip_mm"):.4f} | '
                     f'{max(abs(r["fast_minus_slow_slip_mm"]) for r in a):.4f} | {high(a,"spring_N"):.4f} | '
                     f'{high(a,"wrist_Nm"):.3f} | {low(a,"tip_mm"):.2f} |')
    lines+=["",f'Closest is `{closest["id"]}` at {closest["nearest_s"]:.5f} s,',
        f'index {closest["index"]}, {closest["motor"]} {closest["task"].lower()} at {closest["khz"]} kHz. The upper',
        f'bound is {closest["upper_mm"]:.6f} mm. The highest reaction is',
        f'{high_load["spring_N"]:.6f} N on `{high_load["id"]}`.',
        f'Peak shaft and slide rates are {high(current,"shaft_mm_s"):.3f} and',
        f'{high(current,"slider_mm_s"):.3f} mm/s. All 40 new clock pairs stay within 1 mm.',
        "The worst cases change between mass profiles. Adding",
        "weight cannot certify a lower bound on clearance.","",
        "## Disagreement in distance readings","",
        f'The raw MuJoCo guide distance reaches zero in',
        f'{sum(r["raw_guide_mm"]==0 for r in current)} transfers and goes negative in {len(negative)} others.',
        "Keep these readings in the CSV. Direct guide load stays",
        "zero. Evaluate the [registered independent interval](stem.md)",
        "using the actual box and finite cylinder in the moving",
        f'frame on {sum(r["checks"] for r in current):,} time steps. A separating plane',
        "bounds the minimum from below and points in both",
        f'solids bound it above. Largest interval width is',
        f'{high(current,"uncertainty_um"):.5f} µm. No credit for geometry between',
        "sampled steps, deformation, build error or contact noise.","",
        "| Attempt | Raw minimum (mm) | Time (s) | 200 Hz plane bound (mm) | Every step, lower bound (mm) |",
        "|---|---:|---:|---:|---:|"]
    for r in negative:
        lines.append(f'| `{r["id"]}` | {r["raw_guide_mm"]:.4f} | {r["raw_guide_s"]:.3f} | '
                     f'{r["support_bound_mm"]:.4f} | {r["lower_mm"]:.4f} |')
    lines+=["","## What was checked at compilation","",
        "Recreate each scene and match its XML digest. Reconstruct",
        "each modified inertia from the principal axes and compiled",
        f'eigenvalues. All {sum(r["tensor_count"] for r in current)} full tensors are within',
        f'{high(current,"max_tensor_error"):.3g} relative Frobenius error of target.',
        "Check body centers and masses, unchanged joint limits,",
        "initial positions, actuator parameters, contact properties",
        "and both changed housing boxes. In the Assembly to Guard",
        "step, every saved grip, drive and plate motion remains",
        "identical outside the distance and housing observations.",
        "Run `python -m scripts.profile_report` for the full audit.","",
        "[Motion records with paired differences](loadprofile.csv) ·",
        "[Frozen inputs](../scripts/load_profile.py) · [test protocol](../paper/experiments.md).",
        "Keep the results on E and A starts separate.","",
        *sources({"loadprofile":g["loadprofile"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(30_000_000):
        g=groups(INPUTS)
        write_table(E/"loadprofile.csv",results(g))
        style()
        plot(g)
        (E/"loadprofile.md").write_text(report(g))
