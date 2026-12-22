"""Package only checked fit geometry, empty measurement forms and local instructions."""
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import struct
import sys
from zipfile import ZipFile,ZIP_DEFLATED

from .guide import HERE,ROOT,BASE,check


def digest(data):
    return sha256(data).hexdigest()


def meshes(files,p):
    profile = {k:[m["heel_mm"],m["nose_mm"]] for k,m in p["checks"]["matched"].items()}
    out = {}
    for key in sorted(p["stl"]):
        if key in {"coupon","key"}:
            continue
        data = files["parts/"+key+".stl"]
        n, = struct.unpack_from("<I",data,80)
        check(len(data) == n*50+84 and n == p["stl"][key]["facets"])
        out[key] = list(struct.iter_unpack("<12f2x",data[84:]))
    check(len(out) == 9 and len(profile) == 4)
    return json.dumps(dict(profiles=profile,meshes=out),separators=(",",":"),allow_nan=False)


def forms(files):
    for name in ("blank_dimensions.csv","blank_fit.csv"):
        rows = list(csv.reader(files[name].decode().splitlines()))
        check(all(len(r) == len(rows[0]) for r in rows))
        if name == "blank_fit.csv":
            check(len(rows) == 81 and len(set(tuple(r[1:5]) for r in rows[1:])) == 80)
            check(all(not any([r[0],r[2],*r[5:]]) for r in rows[1:]))
        else:
            check(len(rows)>50 and all(not any([r[2],*r[4:]]) for r in rows[1:]))


def verify(zip_path,folder):
    with ZipFile(zip_path) as z:
        check(z.testzip() is None and len(z.namelist()) == len(set(z.namelist())))
        lines = z.read("cxgrip01/SHA256SUMS").decode().splitlines()
        items = {}
        for line in lines:
            expected,name = line.split("  ")
            check(re.fullmatch(r"[a-zA-Z0-9_./-]+",name) and not name.startswith("/") and ".." not in name)
            check(name not in items and (folder/name).resolve() == folder/name)
            data = z.read("cxgrip01/"+name)
            check(data == (folder/name).read_bytes() and digest(data) == expected)
            items[name] = data
        check(set(z.namelist()) == {"cxgrip01/"+name for name in [*items,"SHA256SUMS"]})
        check((folder/"SHA256SUMS").read_bytes() == z.read("cxgrip01/SHA256SUMS"))
        check({path.relative_to(folder).as_posix() for path in folder.rglob("*") if path.is_file()}
              == set(items)|{"SHA256SUMS"})
        check(items["Guide.pdf"].startswith(b"%PDF-") and b"/AcroForm" in items["Guide.pdf"]
              and b"/JavaScript" not in items["Guide.pdf"])
        forms(items)
        return len(items)


def build(kit,edition,name):
    folder,draw,target = BASE/kit,BASE/edition,BASE/name
    check(all(a.resolve() == a for a in (folder,draw,target)) and not target.exists())
    files = {"verification.json":(folder/"verification.json").read_bytes(),"Guide.pdf":(draw/"Guide.pdf").read_bytes()}
    p = json.loads(files["verification.json"])
    check(p["version"]=="cxgrip01" and p["units"]=="mm" and not p["hardware_operation"] and not p["physical_tests"])
    check((HERE/"verification.json").read_bytes() == files["verification.json"])
    check(all(digest((ROOT/k).read_bytes()) == v for k,v in p["inputs"].items()))
    check(p["checks"]["checks"] == 140 and p["checks"]["poses"] == 28 and p["checks"]["max_intersection_mm3"]==0.)
    for kind,subdir,ext,count in (("stl","parts","stl",11),("step","reference","step",6),("plates","plates","3mf",9)):
        check(len(p[kind]) == count)
        for k,e in p[kind].items():
            check(re.fullmatch("[a-z0-9_]+",k))
            f = subdir+"/"+k+"."+ext
            path = folder/f
            check(path.resolve() == path and path.is_file())
            files[f] = path.read_bytes()
            check(digest(files[f]) == e["sha256"])
    for f in ("README.md","MEASURE.md","blank_dimensions.csv","blank_fit.csv"):
        files[f] = (HERE/f).read_bytes()
    files["source/model.py"] = (HERE/"model.py").read_bytes()
    template = (HERE/"viewer.html").read_text()
    check(template.count("__CHECKED_SURFACES__") == 1)
    files["Fit.html"] = template.replace("__CHECKED_SURFACES__",meshes(files,p)).encode()
    check(not any(str(ROOT).encode() in b or b"file://" in b for b in files.values()))
    forms(files)
    files["SHA256SUMS"] = "".join(f"{digest(b)}  {f}\n" for f,b in sorted(files.items())).encode()
    target.mkdir(mode=0o700)
    kitdir = target/"cxgrip01"
    for f,b in files.items():
        path = kitdir/f
        path.parent.mkdir(exist_ok=True,parents=True)
        with path.open("xb") as out:
            out.write(b)
    archive = target/"cxgrip01.zip"
    with ZipFile(archive,"x",compression=ZIP_DEFLATED,compresslevel=9) as z:
        for filename,b in sorted(files.items()):
            z.writestr("cxgrip01/"+filename,b)
    count = verify(archive,kitdir)
    with (target/"cxgrip01.zip.sha256").open("x") as out:
        out.write(digest(archive.read_bytes())+"  cxgrip01.zip\n")
    print("Verified files excluding manifest",count,archive.stat().st_size,"bytes",digest(archive.read_bytes()))


if __name__ == "__main__":
    from cx import cool
    args = sys.argv[1:]
    check(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
          and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.executable) == Path("/usr/bin/python3")
          and re.fullmatch("kit[0-9]{2}",args[-3]) and re.fullmatch("sheets[0-9]{2}",args[-2])
          and re.fullmatch("bundle[0-9]{2}",args[-1]))
    if len(args) == 3:
        cool.MODULES += ("hardware.cx_gripper.pack",)
        sys.argv[1:] = ["--light","hardware.cx_gripper.pack","checked",*args]
        cool.main()
    else:
        check(args == ["checked",*args[-3:]])
        build(*args[-3:])
