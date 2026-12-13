"""Audit the F39f cold fit evidence in the base environment or with local meshes."""
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np

from robot.ledger import ROOT,hash_file
from .stl_check import inspect

HERE=Path(__file__).parent


def totals(pose):
    values=Counter()
    for part in pose["parts"].values():
        if part["mass_g"] is not None:
            values[part["group"]]+=part["mass_g"]
    return {k:round(v,5) for k,v in values.items()}


def check(local=False):
    d=json.loads((HERE/"fit.json").read_text())
    for key,value in d["sha256"].items():
        assert hash_file(ROOT/key)==value,key
    f=json.loads((HERE/"rack_check.json").read_text())
    assert f["asset"]==d["phase_hash"]
    assert len(f["tests"])==30
    assert sum(t["checks"] for t in f["tests"])==21630
    for t in f["tests"]:
        assert t["intersections"]==(t["checks"] if abs(t["offset_mm"])>.05 else 0)
    assert d["passed"] and d["recess"] and d["threshold_mm3"]==.001
    assert d["cadquery"]=="2.6.1" and d["step"]["solids"]==41
    assert len(d["access"])==len(set(s["action"] for s in d["access"]))==35
    assert sum(s["against"] for s in d["access"])==281
    assert min(d["clearance_mm"].values())==.05
    expected=[(18.,-.13,True,0.),(0.,.3,False,3.5),(54.,-.3,False,-3.5)]
    for p,inputs in zip(d["poses"],expected,strict=True):
        parts=p["parts"]
        assert tuple(p[k] for k in ("half_gap_mm","twist_rad","step","float_mm"))==inputs
        assert len(parts)==41 and p["pairs"]==41*40//2 and not p["overlap_mm3"]
        assert 0<p["intersection_calls"]<=p["pairs"]
        assert len(p["prior_overlap_mm3"])==3
        assert all(b=="yoke" and v>.001 for a,b,v in p["prior_overlap_mm3"])
        assert sum(v["mass_g"] is None for v in parts.values())==11
        assert all(v["volume_mm3"]>0 for v in parts.values())
        # Verify that the two pads follow the actual rack direction.
        for side,tag in ((1,"0_"),(-1,"1_")):
            skin=np.array(parts[tag+"skin"]["bounds_mm"])
            q=p["half_gap_mm"]
            assert abs(skin[int(side<0),1]-p["float_mm"]-q*side)<1.e-4
            np.testing.assert_allclose(skin[:,[0,2]],[[126.,-52.],[184.,52.]],atol=.0001)
            assert parts[tag+"rack"]["group"]==tag
        assert parts["jaw_servo"]["group"]=="fixed"
    assert sum(t["intersection_calls"] for t in d["poses"])==291
    assert len(d["stl"])==12
    for name,v in d["stl"].items():
        assert v["file"]==".local/fit/cold/"+name+".stl"
        assert 84+50*v["facets"]==v["bytes"]
        assert v["relative_error"]<.002 and v["bound_error_mm"]<.025
        assert v["euler"]%2==0 and v["euler"]<=2
        assert v["copies"]>0
        if local:
            path=ROOT/v["file"]
            assert hash_file(path)==v["sha256"],name
            for k,x in inspect(path).items():
                assert v[k]==x,(name,k)
    if local:
        repeat=json.loads((ROOT/".local/fit/cold/checks.json").read_text())
        assert hash_file(ROOT/d["step"]["file"])==repeat["step"]["sha256"]
        for report in (d,repeat):
            for k in ("sha256","bytes"):
                del report["step"][k]
        assert d==repeat
    return d


if __name__=="__main__":
    assert sys.argv[1:] in ([],["--local"])
    record=check("--local" in sys.argv)
    for pose in record["poses"]:
        mass=totals(pose)
        print(pose["half_gap_mm"],mass,"known grams",round(sum(mass.values()),5))
    print("Rechecked",sum(v["facets"] for v in record["stl"].values()),"recorded triangles")
