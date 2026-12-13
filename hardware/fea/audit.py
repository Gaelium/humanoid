"""Check retained elastic fields using native NumPy. Regeneration needs Gmsh."""
from datetime import datetime,timezone
from hashlib import sha256
import json
from pathlib import Path
import re

import numpy as np

from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from . import solid

HERE=Path(__file__).parent
PUBLIC=HERE/"results.json"
BASE=ROOT/".local/fit"
OLD=("original","taper")
NEW=("tab","web","both")
SHAPES=OLD+NEW
RES=(2000,1500,1100,800,640,580)
BANDS=("rack","bridge","web","stem")
SUPPORT=("land","holes")
ACTIONS=("drive","near","working")


def digest(*items):
    h=sha256()
    for a in items:
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def direct_timing():
    current={}
    measured={}
    for line in (ROOT/".local/fea-mesh.log").read_text().splitlines():
        match=re.fullmatch(r"(original|taper) ([0-9.]+) (\d+) (\d+)",line)
        if match:
            key=f"{match[1]}-{round(float(match[2])*1000):04d}"
            current=dict(name=key,n=int(match[3]),elements=int(match[4]))
        time=re.fullmatch(r"([0-9.]+) s, (\d+) kiB",line)
        if time:
            if current["name"] not in measured:
                measured[current["name"]]=dict(seconds=float(time[1]),peak_kib=int(time[2]))
            current={}
    return measured


def paths():
    for key in SHAPES:
        for h in RES if key in OLD else RES[2:]:
            name=f"{key}-{h:04d}"
            primary=BASE/"elastic"/(name+".json")
            ordered=BASE/"ordered"/(name+".json")
            if key in OLD:
                if h!=580 or primary.exists():
                    yield primary
                    if h not in (640,800):
                        continue
            yield ordered


def components(x,tet,v,virtual_eps,stress,energy,load):
    idx=np.digitize(x[tet,0].mean(axis=1),[104.4,118.4,121.4])
    drive=v*np.einsum("ij,ij->i",virtual_eps,stress)/load
    work=v*energy
    return dict(drive_um=(1000.*np.bincount(idx,weights=drive,minlength=4)).round(8).tolist(),
                energy_pct=(100.*np.bincount(idx,weights=work,minlength=4)/work.sum()).round(8).tolist())


def assert_pair(m,x,loads,u):
    # Work divided by load gives the displacement along the two-force path.
    for i,a in enumerate(m):
        expected=np.einsum("ij,ij->",u[i],loads[i])
        actual=np.einsum("ij,ij->",u[i],loads[0])/36.
        np.testing.assert_allclose([expected,expected/36.,abs(actual)],
                                   [a["work_mJ"],a["stroke_mm"],a["drive_mm"]],atol=1.e-7,rtol=0.)
        outer=(x[:,0]>=107.8-1.e-6)&(x[:,0]<=121.4+1.e-6)&(x[:,2]<-21.2+1.e-6)
        assert abs(np.linalg.norm(u[i,outer],axis=1).max()-a["outer_norm_mm"])<1.e-8


def local_fields(path,meta):
    target=path.with_suffix(".npz")
    assert meta["archive_sha256"]==hash_file(target)
    with np.load(target) as arr:
        x,tet,tri,loads,support=[arr[k] for k in ("x","tet","tri","loads","support")]
        assert digest(x,tri,tet)==meta["geometry_sha256"]
        assert digest(loads,support)==meta["loading_sha256"]
        assert (len(x),len(tet))==(meta["n"],meta["elements"])
        assert support.shape==(2,len(x)) and np.all(support[0]>=support[1])
        force=meta["force_N"]
        np.testing.assert_allclose(loads.sum(axis=1),[[0.,force,0.],[0.]*3,[0.]*3],atol=1.e-7)
        target_moment=[[21.2*force,0.,(99.65-y)*force] for y in (0.,130.,155.)]
        np.testing.assert_allclose(np.cross(x,loads).sum(axis=1),target_moment,atol=1.e-7)
        v,g=solid.geometry(x,tet)
        d=solid.tensor(meta["modulus_MPa"],meta["nu"])
        assert abs(v.sum()-meta["mesh_mm3"])<1.e-6
        bands={}
        for j,key in enumerate(SUPPORT):
            rows=[r for r in meta["tests"] if r["restraint"]==key]
            assert [q["load"] for q in rows]==list(ACTIONS)
            u=arr[key]
            assert np.all(u[:,support[j]]==0.) and np.isfinite(u).all()
            assert int(support[j].sum())==rows[0]["n_fixed"]
            assert_pair(rows,x,loads,u)
            virtual=solid.field(g,d,tet,u[0])[0]
            _,stress,energy,_=solid.field(g,d,tet,u[-1])
            assert abs(energy@v-rows[-1]["elastic_mJ"])<1.e-6
            motion=components(x,tet,v,virtual,stress,energy,force)
            error=sum(motion["drive_um"])*.001-(u[-1]*loads[0]).sum()/force
            assert abs(error)<.001
            bands[key]=motion
        return bands


def read(path,times):
    m=json.loads(path.read_text())
    assert path.stem==m["case"]
    if path.parent.name=="elastic":
        stamp=datetime.fromtimestamp(path.stat().st_mtime,tz=timezone.utc)
        cost=dict(utc=stamp.isoformat(),**times[path.stem])
    else:
        cost=json.loads(path.with_suffix(".cost").read_text())
    return dict(result=m,sha256=hash_file(path),file=str(path.relative_to(ROOT)),
                archive_bytes=path.with_suffix(".npz").stat().st_size,cost=cost,
                contributions=local_fields(path,m))


def export():
    times=direct_timing()
    entries=[read(path,times) for path in paths()]
    result=dict(records=entries,bands=BANDS,source=hash_file(Path(__file__)))
    value=json.dumps(result,sort_keys=True,allow_nan=False,separators=(",",":"))+"\n"
    check(json.loads(value))
    if PUBLIC.exists() and PUBLIC.read_text()!=value:
        atomic(BASE/"elastic/review.json",value)
        raise FileExistsError("Prior published data preserved")
    if not PUBLIC.exists():
        atomic(PUBLIC,value)
    print(len(entries),len(value),hash_file(PUBLIC))


def check(data=None,local=False):
    if data is None:
        data=json.loads(PUBLIC.read_text())
    assert list(data["bands"])==list(BANDS) and data["source"]==hash_file(Path(__file__))
    records=data["records"]
    fit=json.loads((HERE.parent/"cad/relief.json").read_text())
    new=json.loads((HERE.parent/"cad/stiffen.json").read_text())
    for path,h in new["sha256"].items():
        assert hash_file(ROOT/path)==h
    if local:
        for label,part in new["cases"].items():
            for kind in ("step","stl"):
                assert hash_file(ROOT/part[kind]["path"])==part[kind]["sha256"]
    main={}
    compared={}
    for entry in records:
        path=ROOT/entry["file"]
        m=entry["result"]
        code=m["key"]
        ordered=path.parent==BASE/"ordered"
        assert ordered or path.parent==BASE/"elastic"
        assert path.stem==m["case"]==f'{code}-{round(m["mm"]*1000):04d}'
        assert m["step_sha256"]==(fit["files"] if code in OLD else new["cases"])[code]["step"]["sha256"]
        assert all(hash_file(ROOT/k)==v for k,v in m["source"].items())
        source=json.dumps(m,indent=2,sort_keys=True,allow_nan=False)+"\n"
        assert sha256(source.encode()).hexdigest()==entry["sha256"]
        assert (m["force_N"],m["nu"],m["modulus_MPa"])==(36.,.35,2000.)
        assert 0<m["n"]<(80000 if ordered else 60000)
        assert abs(m["volume_error"])<.012 and m["patch_N"]<1.e-10
        assert abs(m["mesh_mm3"]/m["solid_mm3"]-1.-m["volume_error"])<1.e-10
        assert entry["archive_bytes"]>0 and entry["cost"]["seconds"]>0 and entry["cost"]["peak_kib"]>0
        assert [(q["restraint"],q["load"]) for q in m["tests"]]==[(s,k) for s in SUPPORT for k in ACTIONS]
        for t in m["tests"]:
            assert t["unbalanced_N"]<=1.e-6 and t["unbalanced_Nmm"]<=1.e-4
            assert t["energy_error"]<=1.e-7 and t["work_mJ"]>0.
            assert abs(t["inward_margin_mm"]+t["outer_norm_mm"]-.2)<1.e-8
            assert abs(t["modulus_MPa"]-2000.*max(t["drive_mm"]/.1,t["outer_norm_mm"]/.2))<1.e-6
            if t["load"]=="working":
                motion=entry["contributions"][t["restraint"]]
                assert len(motion["drive_um"])==len(motion["energy_pct"])==4
                assert abs(sum(motion["energy_pct"])-100.)<1.e-5
                assert abs(sum(motion["drive_um"])*.001-t["drive_mm"])<.001
        if local:
            assert hash_file(path)==entry["sha256"]
            assert path.with_suffix(".npz").stat().st_size==entry["archive_bytes"]
            assert local_fields(path,m)==entry["contributions"]
        if ordered and m["baseline"]:
            prior=main[m["case"]]
            assert m["baseline"]["original_sha256"]==prior["sha256"]
            assert m["baseline"]["max_delta_mm"]<1.e-6
            for key in ("geometry_sha256","loading_sha256"):
                assert m[key]==prior["result"][key]
            for a,b in zip(m["tests"],prior["result"]["tests"],strict=True):
                for key in ("drive_mm","outer_norm_mm","stroke_mm","shoe_mm","equiv_mm","max_mm"):
                    assert abs(a[key]-b[key])<=1.e-6
            assert m["case"] not in compared
            compared[m["case"]]=entry
        else:
            assert m["case"] not in main
            main[m["case"]]=entry
    assert set(main)=={f"{k}-{h:04d}" for k in SHAPES for h in (RES if k in OLD else RES[2:])}
    assert set(compared)=={f"{k}-{h:04d}" for k in OLD for h in (800,640)}
    return main,compared


if __name__=="__main__":
    with Budget().reserve(8_000_000):
        export()
