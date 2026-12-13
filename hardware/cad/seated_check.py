"""F45a,b. Review exact fit evidence on a native workstation without CAD."""
import json
from math import sqrt,pi
from pathlib import Path

import numpy as np

from robot.ledger import ROOT,hash_file
from hardware.fea import seat_balance as eq
from . import backed_check

OUT=ROOT/".local/fit/seated"
SOURCE=Path(__file__).with_name("seated.json")
PARTS=("stem","core","skin")


def area(key):
    # The first of two straight grooves is clipped by the -19 edge.
    span=37.-3.*sqrt(eq.BORE**2-1.)
    return (eq.LENGTHS[key]-126.)*span-2*len(eq.LOCS[key])*pi*1.65**2


def seat(key,part):
    n=len(eq.LOCS[key])
    assert part["gap_mm"]==0.
    assert abs(part["seat_mm2"]-area(key))<1.e-6
    assert len(part["access"])==4+2*n and max(part["access"].values())<.001
    assert set(part["access"])==({f"seat{x:.0f}_{z}" for x in eq.LOCS[key] for z in (-11,11)}|
                                 {f"block{y}_{z}" for y in (-10,6) for z in (-18,-3)})
    delta=part["common_volume_error_mm3"]
    assert len(delta)==2 and max(map(abs,delta))<.001
    values=np.array(part["offsets"])
    np.testing.assert_allclose(values[:,:3],[[0,0,0],[.1999,0,0],[0,0,.1999],[0,0,-.1999],
                                             [.21,0,0],[0,0,.21],[0,0,-.21],[0,-.01,0]])
    assert max(values[:4,-1])<.001<min(values[4:,-1])
    # Flat faces remain prismatic for this small closing displacement.
    assert abs(values[-1,-1]-.01*area(key))<.003


def metadata(item,filename,local):
    f=ROOT/item["path"]
    assert f==OUT/filename and item["bytes"]>0 and len(item["sha256"])==64
    if local:
        assert hash_file(f)==item["sha256"] and f.stat().st_size==item["bytes"]


def inventory(key,d,prior,local):
    files=d["files"]
    assert set(files)==set(PARTS)|{"assembly"}
    metadata(files["assembly"],key+".step",local)
    for part in PARTS:
        record=files[part]
        q=record["check"]
        assert q["relative_error"]<.0001 and q["bound_error_mm"]<.01
        assert q["facets"]>0 and q["vertices"]>0 and q["volume_mm3"]>0.
        for kind in ("step","stl"):
            metadata(record[kind],key+"_"+part+"."+kind,local)
        lo=np.array(record["base"])
        box=np.array(q["bounds_mm"])
        np.testing.assert_allclose(box[0],0.,atol=.001)
        if part=="stem":
            assert abs(lo[0]+box[1,0]-eq.LENGTHS[key])<.001
        elif part=="skin":
            np.testing.assert_allclose(box+lo,[[126.,0.,-52.],[184.,16.,52.]],atol=.002)
    a,b=d["bodies"],prior["bodies"]
    assert a.keys()==b.keys()
    for label in ("unknown","fixed"):
        assert a[label]==b[label]
    assert len(d["added_g"])==2
    for i,diff in enumerate(d["added_g"]):
        m=f"slide{i}"
        assert abs(a[m]["g"]-b[m]["g"]-diff)<1.e-6
        for part in (m,f"tip{i}"):
            j=np.array(a[part]["g_mm2"])
            np.testing.assert_allclose(j,j.T,atol=.000001)
            l,u,v=np.linalg.eigvalsh(j)
            assert l>0 and l+u>v and a[part]["g"]>0.
    mirror=np.diag([1.,-1.,1.])
    np.testing.assert_allclose(mirror@a["tip0"]["mm"],a["tip1"]["mm"],atol=1.e-6)
    np.testing.assert_allclose(mirror@a["tip0"]["g_mm2"]@mirror,a["tip1"]["g_mm2"],atol=1.e-6)
    assert abs(d["added_g"][0]-d["added_g"][1])<1.e-6


def check(local=False):
    prior=backed_check.check(local=local)
    d=json.loads(SOURCE.read_text())
    assert d["version"]==prior["version"] and d["designs"].keys()==eq.LENGTHS.keys()
    assert d["controls"]["old_gap_mm"]==.2 and d["controls"]["mismatch_mm3"]>1.
    for file,h in d["code"].items():
        assert hash_file(ROOT/file)==h,file
    for key,record in d["designs"].items():
        seat(key,record["seat"])
        inventory(key,record,prior,local)
        accept=max(record["added_g"])<=10.
        for i,(p,q) in enumerate(zip(record["poses"],prior["poses"],strict=True)):
            for label in ("half_gap_mm","twist_rad","float_mm","axial","pairs"):
                assert p[label]==q[label]
            assert p["pairs"]==65*64//2 and len(p["added_mm"])==2
            accept &= not p["overlap_mm3"]
            for t in p["added_mm"]:
                assert set(t)=={"block","rail","rack"}
                accept &= min(t.values())>=.30
            for label,gate in (("nominal",.35),("inward",.15)):
                assert len(p[label])==2
                accept &= min(t["mm"] for t in p[label])>=gate
            if local:
                cached=json.loads((OUT/f"{key}-{i}.json").read_text())
                assert cached["code"]==d["code"] and cached["test"]==p
                if i==0:
                    for name in ("files","seat","bodies"):
                        assert cached[name]==record[name]
        assert record["passed"]==accept
    if local:
        assert hash_file(OUT/"fit.json")==hash_file(SOURCE)
    return d


if __name__=="__main__":
    print({k:d["passed"] for k,d in check(local=True)["designs"].items()})
