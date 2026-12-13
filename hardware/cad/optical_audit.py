"""F41b. Validate the published optical package without a CAD kernel."""
from math import pi
from pathlib import Path
import json

import numpy as np

from robot.cad_load import BOUND
from robot.package import cases,Box
from robot.ledger import ROOT,hash_file
from . import early_audit,early_layout,stl_check

SOURCE=Path(__file__).with_name("optical.json")
OUT=ROOT/".local/fit/optical"


def audit(revised,local=False):
    source=SOURCE.with_name("boards.json") if revised else SOURCE
    directory=OUT.parent/"boards" if revised else OUT
    d=json.loads(source.read_text())
    prev=early_audit.check(local=local)
    assert d["passed"] and d["threshold_mm3"]==.001 and d["cadquery"]=="2.6.1"
    for name,h in d["sha256"].items():
        assert hash_file(ROOT/name)==h,name
    for p,pose in zip(d["poses"],early_layout.POSES,strict=True):
        assert tuple(p[k] for k in ("half_gap_mm","twist_rad","float_mm","axial"))==pose
        assert p["pairs"]==63*62//2 and 0<p["intersection_calls"]<=p["pairs"] and not p["overlap_mm3"]
    v=d["negative"]
    assert min(v["input"],v["output"])>.30
    assert abs(v["old_contact_mm2"]-pi*(21.5**2-19.8**2))<1.e-6
    assert abs(v["new_contact_mm2"]-pi*(22.8**2-19.8**2))<1.e-6
    guard=Box("guard",*BOUND)
    local_palm=next(k for k in cases() if k.name=="palm")
    palm=Box("palm",np.multiply(local_palm.lo,1000),np.multiply(local_palm.hi,1000))
    rows=d["dimensions"]
    def bounds(k):
        return np.array(rows[k]["bounds_mm"])
    for k in rows:
        if k=="output_horn":
            continue
        a=bounds(k)
        if k.startswith("input_"):
            # Palm is fixed and roll motor keepouts sit well below the reader tabs.
            for travel in (-3.5,3.5):
                assert palm.contains(Box(k,*(a+[0.,travel,0.])))>=0.
        else:
            assert guard.contains(Box(k,*a))>=0.
    clearance=[]
    for group in ("input","output"):
        front=group=="output"
        label=bounds(group+"_label")
        assert abs(np.ptp(label[:,0])-.1)<1.e-8
        for j in (0,1):
            board=bounds(f"{group}_pcb_{j}")
            for i in range(3):
                k=f"{group}_reader_{j}_{i}"
                q=bounds(k)
                center=q.mean(axis=0)
                assert abs(np.linalg.norm(center[1:]-[11.1,0.])-21.3)<1.e-5
                assert abs((q[0,0]-label[1,0] if front else label[0,0]-q[1,0])-.50)<1.e-8
                assert abs(board[int(not front),0]-q[int(front),0])<1.e-8
                clearance.append(float(min(*(q[0,1:]-board[0,1:]),*(board[1,1:]-q[1,1:]))))
                if front:
                    assert q[0,2]>-7.4 and q[1,2]<7.4
    if revised:
        assert min(clearance)>=.5
        assert abs(min(clearance[6:])-.79651)<1.e-7
    else:
        assert sum(x<0. for x in clearance)==4
        assert abs(min(clearance)+.00349)<1.e-7
    assert d["prior_fixed_g"]==prev["bodies"]["fixed"]["g"]
    for k in ("tip0","tip1","slide0","slide1","unknown"):
        assert d["bodies"][k]==prev["bodies"][k]
    assert 0.<d["bodies"]["fixed"]["g"]-d["prior_fixed_g"]<75.
    if local:
        assert (directory/"measure.json").read_bytes()==source.read_bytes()
        for row in (d["files"]["assembly"],*[d["files"]["plate"][ext] for ext in ("stl","step")]):
            path=ROOT/row["path"]
            expected=directory if row==d["files"]["assembly"] else OUT
            assert path.parent==expected and path.stat().st_size==row["bytes"] and hash_file(path)==row["sha256"]
        p=d["dimensions"]["drive_plate"]
        a=np.asarray(p["bounds_mm"])
        stl_check.validate(OUT/"shoulder.stl",p["volume_mm3"],a-a[0])
    return d


def check(local=False):
    rejected=audit(False,local)
    d=audit(True,local)
    for name,row in d["dimensions"].items():
        prior=rejected["dimensions"][name]
        if name.startswith("output_pcb_"):
            assert abs(row["volume_mm3"]-prior["volume_mm3"]-.8*14.8)<1.e-6
        else:
            assert row==prior
    assert d["negative"]==rejected["negative"]
    assert abs(d["bodies"]["fixed"]["g"]-rejected["bodies"]["fixed"]["g"]-2*.8*14.8*.00185)<1.e-6
    return d


if __name__=="__main__":
    import sys
    print("Corrected reader verified",len(check(local="--local" in sys.argv)["poses"]),"poses")
