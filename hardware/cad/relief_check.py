"""Audit both cover blanks, the reduced stem and tensors without a CAD installation."""
from pathlib import Path
import json
import pprint

import numpy as np

from robot.ledger import ROOT,hash_file

SOURCE=Path(__file__).with_name("relief.json")
OUT=ROOT/".local/fit/relief"


def assets(data):
    for name,part in data["files"].items():
        if name=="assembly":
            yield part
        else:
            for f in ("step","stl"):
                yield part[f]


def check(local=False):
    d=json.loads(SOURCE.read_text())
    assert d["passed"] and d["version"]=="2.6.1"
    for k,z in d["sha256"].items():
        assert hash_file(ROOT/k)==z,k
    assert set(d["files"])=={"original","taper","shield","assembly"}
    files=list(assets(d))
    assert len(files)==len({q["path"] for q in files})==7
    for item in files:
        path=ROOT/item["path"]
        assert path.parent==OUT and item["bytes"]>0 and len(item["sha256"])==64
        if local:
            assert path.stat().st_size==item["bytes"] and hash_file(path)==item["sha256"]
    if local:
        assert hash_file(OUT/"fit.json")==hash_file(SOURCE)
    assert len(d["poses"])==9 and sorted(q["half_gap_mm"] for q in d["poses"])==[0.]*3+[18.]*4+[54.]*2
    assert d["threshold_mm3"]==.001 and d["prior_interference_mm3"]==[234.,234.]
    for q in d["poses"]:
        assert q["pairs"]==65*64//2 and not q["overlap_mm3"]
        for field,limit in (("nominal",.35),("inward",.15)):
            assert len(q[field])==2
            for i,entry in enumerate(q[field]):
                assert entry["nearest"]==f"{i}_stem" and entry["mm"]>=limit
    cut=d["cut"]
    assert min(cut["rack_margin_mm"],cut["block_margin_mm"])>=1.9
    assert d["prior_bodies"]==json.loads(SOURCE.with_name("boards.json").read_text())["bodies"]
    for key,prop in d["bodies"].items():
        if key=="unknown":
            assert prop==d["prior_bodies"][key]
            continue
        j=np.asarray(prop["g_mm2"])
        assert np.allclose(j,j.T,atol=1.e-6)
        a,b,c=np.linalg.eigvalsh(j)
        assert a>0 and a+b>c
        # Both fixed panels use provisional 1.20. Removed stem stock uses 1.24.
        change=prop["g"]-d["prior_bodies"][key]["g"]
        wanted=2.*d["shield_mm3"]*.00120 if key=="fixed" else (
            -cut["removed_mm3"]*.00124 if key.startswith("slide") else 0.)
        assert abs(change-wanted)<1.e-6
    return d


def source():
    values=check()["bodies"]
    body={k:values[k] for k in ("fixed","slide0","slide1")}
    return ('"""Generated from the F40e cold assembly by hardware.cad.relief_check in g and mm."""\n'
            f'DIGEST="{hash_file(SOURCE)}"\n'
            'MOMENTS='+pprint.pformat(body,sort_dicts=True,width=106)+'\n')


if __name__=="__main__":
    print(source(),end="")
