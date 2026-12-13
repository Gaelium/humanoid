"""F40j unpowered internal tab buildup and web alternatives, dimensions in mm."""
from functools import lru_cache
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget

from . import parts, relief, inspect_fit, pad64

KEYS=("tab","web","both")
OUT=ROOT/".local/fit/stiffen"
PUBLIC=Path(__file__).with_suffix(".json")


@lru_cache(maxsize=1)
def build_up():
    return parts.box((103.9,-12.5,-21.2),(118.4,14.5,-20.85))


@lru_cache(maxsize=1)
def flange():
    plate=parts.box((121.4,-14.,-21.2),(124.4,17.,-.12))
    for y,z in parts.FASTEN:
        plate=plate.cut(parts.cylinder(121.3,124.5,3.05,y,z))
    return plate.clean()


@lru_cache(maxsize=3)
def shape(key):
    if key not in KEYS:
        raise ValueError(key)
    b=relief.bracket(True)
    if key in ("tab","both"):
        b=b.fuse(build_up())
    if key in ("web","both"):
        b=b.fuse(flange())
    body=b.clean()
    assert body.isValid() and len(body.Solids())==1
    return body


def access(key):
    # Only new stock may close a pre-existing through path.
    part=shape(key)
    added=part.cut(relief.bracket(True))
    margin=added.distance(parts.bearing())
    # Check each coaxial region at its actual extent. The access tool
    # stops at the countersink, it cannot extend through the block.
    openings=[]
    for y,z in parts.FASTEN:
        volumes=(parts.cylinder(118.4,120.2,1.6,y,z),
                 parts.cq.Solid.makeCone(1.6,2.8,1.2,(120.2,y,z),parts.A),
                 parts.cylinder(121.4,134.6,3.04,y,z))
        openings.extend(inspect_fit.overlap(added,r) for r in volumes)
    openings.extend(inspect_fit.overlap(added,parts.z_bore(parts.TOOTH,y,-25.,2.60,6.))
                    for y in parts.BOLTS)
    # An inward build-up remains clear of the bearing, spine and mating rack.
    gaps=[added.distance(b) for b in (parts.spine(),parts.rack(1),parts.rail())]
    volume=part.Volume()-relief.bracket(True).Volume()
    assert abs(added.Volume()-volume)<.0001
    assert margin>=.30-1.e-6 and min(gaps)>.299 and max(openings)<=inspect_fit.EPS
    return dict(added_mm3=round(volume,7),delta_taper_g=round(volume*.00124,7),
                delta_old_g=round(.00124*(part.Volume()-parts.bracket().Volume()),7),
                added_to_block_mm=round(margin,7),to_spine_rack_rail_mm=[round(k,7) for k in gaps],
                added_overlap_bore_mm3=openings)


def save():
    OUT.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=OUT.parent) as name:
        tmp=Path(name)
        cases={}
        for key in KEYS:
            print(key,flush=True)
            cases[key]={**access(key),**pad64.export(shape(key),key,tmp)}
            print(cases[key]["delta_old_g"],cases[key]["added_to_block_mm"],flush=True)
        signatures={str(p.relative_to(ROOT)):hash_file(p) for p in (Path(__file__),relief.PUBLIC)}
        data=dict(cases=cases,sha256=signatures,version=parts.cq.__version__)
        text=json.dumps(data,indent=2,sort_keys=True,allow_nan=False)+"\n"
        text=text.replace(str(tmp.relative_to(ROOT))+"/",str(OUT.relative_to(ROOT))+"/")
        if PUBLIC.exists() and PUBLIC.read_text()!=text:
            atomic(OUT/"recheck.json",text)
            raise ArithmeticError("Compare with prior fit")
        for file in tmp.iterdir():
            target=OUT/file.name
            if target.exists() and hash_file(target)!=hash_file(file):
                raise FileExistsError(target.name)
            if not target.exists():
                file.rename(target)
        atomic(OUT/"buildup.json",text)
        if not PUBLIC.exists():
            atomic(PUBLIC,text)
        print(hash_file(PUBLIC))


if __name__=="__main__":
    with Budget().reserve(98_000_000):
        save()
