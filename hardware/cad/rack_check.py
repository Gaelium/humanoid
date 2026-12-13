"""F39e. Independent planar intersections on the exact polygon to be extruded."""
from pathlib import Path
import json
import sys

import numpy as np
import shapely as geo
from robot import tooth
from robot.ledger import atomic,records,hash_file
from robot.storage import Budget,ROOT

HERE=Path(__file__).parent
OUT=HERE/"rack_check.json"
PLAY=.10
SEGMENTS=48
PHASES=720
SHIFTS=(0.,.025,-.025,.10,-.10)
STARTS=(0.,(54.-np.pi)*.5,54.-np.pi)


def polygons():
    return [tooth.pinion(PLAY,SEGMENTS),tooth.rack(PLAY,1),tooth.rack(PLAY,-1)]


def profile_id():
    from robot.ledger import digest,canonical
    return digest(canonical([digest(a.astype("<f8").tobytes()) for a in polygons()]).encode())


def check(sample_count=PHASES):
    gear,*teeth=polygons()
    for v in (gear,*teeth):
        p=geo.Polygon(v)
        assert geo.is_valid(p) and geo.area(p)>0. and not p.interiors
    observed=[]
    for start in STARTS:
        # Include both end phases. The last pitch ends exactly at 54 mm.
        q=start+np.linspace(0.,np.pi,sample_count+1)
        angle=q/tooth.R
        matrix=np.stack((np.cos(angle),np.sin(angle),-np.sin(angle),
                         np.cos(angle)),axis=1).reshape(-1,2,2)
        wheels=geo.polygons(gear @ matrix)
        assert np.all(geo.is_valid(wheels))
        geo.prepare(wheels)
        for j,side in enumerate((1,-1)):
            for error in SHIFTS:
                d=np.column_stack((side*(q+error),np.zeros_like(q)))
                racks=geo.polygons(teeth[j]+d[:,None,:])
                collisions=geo.intersects(wheels,racks)
                expected=abs(error)>.5*PLAY
                assert np.all(collisions==expected),(start,j,error,np.nonzero(collisions!=expected)[0])
                observed.append(dict(start_mm=round(start,7),side=side,offset_mm=error,
                                     intersections=int(collisions.sum()),checks=len(q)))
    return observed


def manifest():
    parent,= [r for r in records(batch="toothfit") if r["case"]==28]
    assert parent["assets_sha256"]==profile_id()
    return dict(id=parent["id"],asset=profile_id(),implementation=hash_file(Path(__file__)),
                cad_lock=hash_file(HERE/"requirements.lock"),shapely=geo.__version__,numpy=np.__version__,
                replay=".local/cad/bin/python -m hardware.cad.rack_check",phases=PHASES,
                tests=check())


if __name__=="__main__":
    with Budget().reserve(2_000_000):
        m=manifest()
        if sys.argv[1:]==["--write"]:
            atomic(OUT,json.dumps(m,indent=2,sort_keys=True)+"\n")
        assert json.loads(OUT.read_text())==m
        print(m["id"],sum(d["checks"] for d in m["tests"]),"rigid intersections verified",
              sum(d["intersections"] for d in m["tests"]),"intentional overlaps")
