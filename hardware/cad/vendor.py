"""Inspect the archived manufacturer's geometry without redistributing or repairing it."""
import hashlib
import json
from pathlib import Path
import sys
import urllib.request
from zipfile import ZipFile

from robot.storage import Budget,ROOT
from robot.ledger import atomic

CACHE=ROOT/".local/references"
ITEMS={"servo2":("0/08/ST3215-2D.zip","bd034f5301ec271a77a87e8bf5f6bb9995bb3348ba728b97ae3c58dffa79dc1b","ST3215.pdf"),
       "servo3":("5/59/ST3215-3D.zip","2735561e0c1dc899b35d4740273e5340f15967028d2dd4014feed03d8175562c","ST3215.step")}


def vendor_files(fetch):
    CACHE.mkdir(parents=True,exist_ok=True)
    for key,(suffix,sha,member) in ITEMS.items():
        z=CACHE/(key+".zip")
        if not z.exists() and fetch:
            with urllib.request.urlopen("https://files.waveshare.com/upload/"+suffix,timeout=45) as r:
                data=r.read(8_000_001)
                if len(data)>8_000_000 or hashlib.sha256(data).hexdigest()!=sha:
                    raise ValueError("Unexpected vendor response")
                z.write_bytes(data)
        if hashlib.sha256(z.read_bytes()).hexdigest()!=sha:
            raise ValueError("Different revision. Review the new drawing separately.")
        with ZipFile(z) as f:
            if f.getinfo(member).file_size>4_000_000:
                raise ValueError("Unexpected member size")
            (CACHE/member).write_bytes(f.read(member))


def dimensions():
    import cadquery as cq
    m=cq.importers.importStep(str(CACHE/"ST3215.step"))
    a=m.val().BoundingBox()
    length,depth,width=[round(q,4) for q in (a.xlen,a.ylen,a.zlen)]
    return dict(drawing_mm=[45.22,37.25,24.72],drawing_title="SCS215",
                step_mm=[length,depth,width],valid_per_solid=[s.isValid() for s in m.solids().vals()],
                cadquery=cq.__version__,sha256={k:v[1] for k,v in ITEMS.items()})


if __name__=="__main__":
    with Budget().reserve(80_000_000):
        vendor_files("--fetch" in sys.argv)
        measure=dimensions()
        output=Path(__file__).with_name("servo.json")
        if "--write" in sys.argv:
            atomic(output,json.dumps(measure,indent=2)+"\n")
        assert json.loads(output.read_text())==measure
        print(measure)
