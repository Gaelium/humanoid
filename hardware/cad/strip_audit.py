"""Audit the F39m mechanism coupon without the CAD solver or any actuator."""
import json
from pathlib import Path
import sys
import numpy as np
from robot.ledger import ROOT,hash_file
from . import strip_spec as s
from .stl_check import inspect

OUT=ROOT/".local/fit/follower"
PUBLIC=Path(__file__).parent/"strip.json"


def volumes():
    # Area less the datum corner. Both rails preserve the full top height.
    area=s.WIDTH*s.HEIGHT-s.TIP**2/2.
    full=area*s.ROOF-(s.WIDTH-2.*s.LEDGE)*s.HEIGHT*(s.ROOF-s.BASE-s.WALL)
    removed=sum(2.*(a["head"]*(a["inner"]+a["outer"])
                +(a["end"]-a["head"])*s.fit.CHANNEL) for a in s.channels())
    return dict(strip=full-s.WALL*removed,cap=area*s.CAP,
                **{name:np.prod(v) for name,v in s.BLOCKS.items()})


def check(local=False):
    d=json.loads(PUBLIC.read_text())
    assert d["cadquery"]=="2.6.1" and len(d["checks"])==4
    for rel,h in d["inputs"].items():
        assert hash_file(ROOT/rel)==h,rel
    for ch,obs in zip(s.channels(),d["checks"],strict=True):
        assert obs["channel"]==ch
        np.testing.assert_allclose(obs["witnesses_mm3"],[0.,.204]*2,atol=1.e-6,rtol=0.)
        assert obs["depth_control_mm3"]==dict(depth_short=0.,depth_flush=0.,depth_reject=2.1)
        assert obs["width_control_mm3"]==1.1475
        for angle,pose in zip(s.ANGLES,obs["poses"],strict=True):
            assert angle==pose["radians"] and pose["checked"]==9
            pts=s.pose(ch,angle)
            np.testing.assert_allclose(pts["pin"],pose["pin_mm"],atol=1.e-9,rtol=0.)
            np.testing.assert_allclose(pts["shoe_centers"],pose["shoe_mm"],atol=1.e-9,rtol=0.)
            x,y=pose["pin_mm"]
            assert abs(y-ch["center"])+s.fit.PIN<s.fit.CHANNEL*.5
            for side,q in zip((-1,1),pose["shoe_mm"],strict=True):
                gap=side*(q-x)-.5*ch["thickness"]-s.fit.PIN
                assert gap>=-1.e-9 and abs(q)+.5*ch["thickness"]<ch["end"]
    expect=volumes()
    assert set(d["parts"])==set(expect)
    if local:
        repeat=json.loads((OUT/"checks.json").read_text())
    for name,v in d["parts"].items():
        assert abs(v["solid_mm3"]-expect[name])<1.e-6
        assert v["euler"]==2 and v["vertices"]*2-4==v["facets"]
        assert v["stl"]["bytes"]==84+50*v["facets"]
        assert v["relative_error"]<1.e-5 and v["bound_error_mm"]<1.e-5
        assert v["stl"]["file"]==f".local/fit/follower/{name}.stl"
        assert v["step"]["file"]==f".local/fit/follower/{name}.step"
        if name in s.BLOCKS:
            dims=s.BLOCKS[name]
            flat=name.endswith("_shoe") or name=="wide_reject"
            assert v["print_axes"]==("ZYX" if flat else "XYZ")
            assert v["bounds_mm"][1]==list(dims[::-1] if flat else dims)
        if local:
            p=ROOT/v["stl"]["file"]
            assert hash_file(p)==v["stl"]["sha256"]
            assert all(v[k]==u for k,u in inspect(p).items())
            step=repeat["parts"][name]["step"]
            assert hash_file(ROOT/step["file"])==step["sha256"]
            # Date and time are part of the STEP header and vary by rebuild.
            repeat["parts"][name]["step"]=v["step"]
    if local:
        assert repeat==d
    return d


if __name__=="__main__":
    assert sys.argv[1:] in ([],["--local"])
    print("Verified parts",len(check("--local" in sys.argv)["parts"]))
