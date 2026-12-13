"""F41a. Check the record and pin law in the ordinary CPU environment."""
import json
from math import sin,asin
from pathlib import Path

import numpy as np

from robot.ledger import ROOT,hash_file
from robot.pin_law import Pin
from robot.series import SPRINGS
from . import early_layout as geometry,stl_check

SOURCE=Path(__file__).with_name("early.json")
OUT=ROOT/".local/fit/early"


def motion():
    pin=Pin("center")
    stat=[]
    for target in (*geometry.STOPS,36.):
        x=SPRINGS["early"].travel(target)
        a=geometry.load(1000.*x)
        b=pin.load(x)
        assert abs(a-b)<1.e-9 and abs(a+geometry.load(-1000.*x))<1.e-9
        stat.append((target,1000*x,a))
    for j,c in enumerate(geometry.tracks()):
        assert abs(c["head"]-(c["radius"]*sin(geometry.follower.START[j]/10.)+1.5))<1.e-10
        torque_angle=asin((c["head"]-geometry.PIN+geometry.GAP)/c["radius"])
        assert abs(pin.parts[j].angle-torque_angle)<1.e-12
    return stat


def check(local=False):
    d=json.loads(SOURCE.read_text())
    assert d["passed"] and d["cadquery"]=="2.6.1" and d["threshold_mm3"]==.001
    for name,h in d["sha256"].items():
        assert hash_file(ROOT/name)==h,name
    assert d["tracks"]==list(geometry.tracks())
    assert d["bounds"]==geometry.clearances()
    contacts=d["negative"]
    assert contacts["overtravel_rad"]==.005
    assert len(contacts["stop_pin_overlap_mm3"])==4 and min(contacts["stop_pin_overlap_mm3"])>.001
    motion()
    for p,meta in zip(d["poses"],geometry.POSES,strict=True):
        assert tuple(p[x] for x in ("half_gap_mm","twist_rad","float_mm","axial"))==meta
        assert p["pairs"]==820 and 0<p["intersection_calls"]<=820 and not p["overlap_mm3"]
    rows=d["dimensions"]
    for j,c in enumerate(d["tracks"]):
        for sign in ("pos","neg"):
            item=rows[f"shoe_{j}_{sign}"]
            np.testing.assert_allclose(np.ptp(item["bounds_mm"],axis=0),
                                       [c["length"],c["thickness"],4.80],atol=1.1e-5,rtol=0.)
            assert abs(item["volume_mm3"]-5.18*1.50*4.80)<.0001
            assert abs(np.ptp(rows[f"spring_{j}_{sign}"]["bounds_mm"],axis=0)[1]-c["free"])<1.1e-5
    original=json.loads((ROOT/"hardware/cad/pad64.json").read_text())["concepts"]["wrap"]["bodies"]
    assert original["fixed"]["g"]==d["prior_fixed_g"]
    for k in ("tip0","tip1","slide0","slide1","unknown"):
        assert d["bodies"][k]==original[k]
    if local:
        assert (OUT/"measure.json").read_bytes()==SOURCE.read_bytes()
        for name in ("drum_pinion","shoe_0_pos","reference"):
            obj=d["files"][name]
            for entry in ([obj] if name=="reference" else (obj["step"],obj["stl"])):
                path=ROOT/entry["path"]
                assert path.parent==OUT and path.stat().st_size==entry["bytes"] and hash_file(path)==entry["sha256"]
            if name!="reference":
                actual=stl_check.inspect(ROOT/obj["stl"]["path"])
                assert all(obj["check"][k]==v for k,v in actual.items())
                assert abs(actual["volume_mm3"]/rows[name]["volume_mm3"]-1.)<.002
    return d


if __name__=="__main__":
    import sys
    print("Early fit verified",len(check(local="--local" in sys.argv)["poses"]),"poses")
