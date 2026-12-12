"""Recover historical full-precision draws using the case number and frozen grid."""
import argparse
import importlib
import json
from functools import lru_cache
import xml.etree.ElementTree as ET

from robot.ledger import digest,hash_file,records,ROOT,atomic
from robot.run import exact_case
from robot.snapshot import snapshot
from robot.storage import Budget


@lru_cache(maxsize=24)
def package(revision,sha):
    return snapshot(revision,sha)


def load(r,kind):
    name=package(r["revision"],r["code_sha256"])
    return importlib.import_module("."+kind,name)


def xml_for(r):
    c=exact_case(r)
    kind="thirds" if c.get("layout")=="thirds" else c["model"]
    _,m,v,xml,*_=load(r,kind).build(c)
    assert digest(xml.encode())==r["assets_sha256"]
    return xml


def parse_attr(value):
    try:
        return tuple(float(x) for x in value.split())
    except ValueError:
        return value


def normalized(xml):
    """Compare the tree including order, normalizing only spacing and numeric spelling."""
    def node(e):
        return (e.tag,tuple(sorted((k,parse_attr(v)) for k,v in e.attrib.items())),
                (e.text or "").strip(),tuple(node(child) for child in e))
    return node(ET.fromstring(xml))


def same_assets(a,b):
    if a["assets_sha256"]==b["assets_sha256"]:
        return "identical"
    assert normalized(xml_for(a))==normalized(xml_for(b))
    return "equal MJCF numbers"


def audit(holdout=False):
    names=["scan","staticview","floorview","feelswitch","routepilot","nohandle","localjaw","tripjaw"]
    if holdout:
        names.extend(["stickeval","leveleval","beveleval"])
    lines=["# Reproduction audit","",
           "A row identifies its complete input by configuration digest, ordered grid",
           "and case number. Before schema 3, the display copy could lose the seventh",
           "decimal. Never reconstruct a scenario by copying that field. The replay",
           "command resolves the authoritative inputs and checks the original source.",
           "Every non-interrupted asset below was rebuilt from that source. The last",
           "column counts exact matches of the original uint16 camera image digest.",
           "Moving trials do not log image digests.","",
           "| Batch | Rounded display | Verified XML | Verified images |",
           "|---|---:|---:|---:|"]
    for name in names:
        counts=[0,0,0]
        cases=list(records(batch=name))
        assert cases
        for r in cases:
            if r["outcome"]=="interrupted":
                continue
            c=exact_case(r)
            counts[0]+=int(r["initial"]!=c)
            _,m,v,xml,*_=load(r,"stand").build(c)
            assert digest(xml.encode())==r["assets_sha256"],r["id"]
            counts[1]+=1
            if "frame_sha256" in r["metrics"]:
                scan=load(r,"scan")
                z=scan.depth.Synthetic(scan.register.FLOOR,c["seed"]).read(m,v)
                assert digest(z.tobytes())==r["metrics"]["frame_sha256"]
                counts[2]+=1
        print(name,counts,flush=True)
        lines.append(f"| [{name}](configs/{name}.json) | {counts[0]} | {counts[1]} | {counts[2] or '—'} |")
    lines+=["","## Alternate footage","",
            "The first set of switch videos used rounded starting positions.",
            "They are four separate variants. Their identifiers refer to the exact",
            "inputs that were actually run. The source IDs in that batch specify",
            "intended matches only. All comparisons in the edit use the replacement",
            "series generated from full inputs.","",
            "| Variant | Intended source | Late peak mm, variant / source | Full replacement |",
            "|---|---|---:|---|"]
    alternates=[]
    for r,match in zip(records(batch="jawfilm"),records(batch="jawtruth"),strict=True):
        q=r["initial"]["source_id"]
        source=next(a for a in records(batch=q.split("-")[0]) if a["id"]==q)
        assert match["initial"]["source_id"]==q
        assert match["metrics"]==source["metrics"] and match["events"]==source["events"]
        assert match["assets_sha256"]==source["assets_sha256"]
        assert r["assets_sha256"]!=source["assets_sha256"]
        var=r["metrics"].get("late_mm","—")
        old=source["metrics"].get("late_mm","—")
        lines.append(f"| {r['id']} | {q} | {var} / {old} | {match['id']} |")
        meta=json.loads((ROOT/f".local/clips/jawfilm-{r['case']:04d}.json").read_text())
        assert meta["id"]==r["id"] and hash_file(ROOT/meta["file"])==meta["sha256"]
        meta.update(outcome=r["outcome"],intended=q,replacement=match["id"])
        alternates.append(meta)
    assert len(alternates)==4
    lines+=["","[Alternate file hashes](alternates.json). These camera repeats",
            "contribute zero trials to the aggregate comparisons. Figure regeneration",
            "and replay checksum verification run on the pinned environment.","",
            "Run `python -m scripts.audit_precision"+(" --holdout" if holdout else "")+"` with local originals.",""]
    atomic(ROOT/"evidence/precision.md","\n".join(lines))
    atomic(ROOT/"evidence/alternates.json",json.dumps(alternates,indent=2)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--holdout",action="store_true")
    with Budget().reserve(30_000_000):
        audit(parser.parse_args().holdout)


def original_metrics(filmed,source):
    """Preserve every original result. Permit only the later guide diagnostics inside b."""
    a,b=filmed["metrics"],source["metrics"]
    if filmed["batch"]=="patchfilm" and source["batch"]=="floatcycle":
        extra={"stop_N","stop_s","impulse_Ns","maximum_mm","minimum_mm"}
        x,y=a["guides"]["b"],b["guides"]["b"]
        if set(x)-set(y)!=extra:
            return False
        a=dict(a,guides=dict(a["guides"],b={k:v for k,v in x.items() if k not in extra}))
    return all(k in a and a[k]==v for k,v in b.items())
