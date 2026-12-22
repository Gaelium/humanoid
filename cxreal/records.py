"""Owner-side intake. No sensor API, filenames from data, or scoring of reserved data."""
import csv
from collections import Counter
from decimal import Decimal
import io
from pathlib import Path
import re

from .sheets import K3,ROOT,blanks

PRIVATE = ROOT/"private"/"cxreal"
COLUMNS = ("session_id","setup_id","specimen_id")
SPLITS = ("pilot","fit","validation","final")
# Public brackets in OPEN_QUESTIONS.md, question 1. Do not infer wet-area reach.
G7 = {"projection":(217,349),"clearance":(323,548)}


def require(valid,message="Invalid measurement metadata"):
    if not valid:
        raise ValueError(message)


def rows(name,raw):
    """Reject altered column order, surplus cells and spreadsheet-truncated rows."""
    require(name in ("groups.csv","K3.csv"))
    fields = next(csv.reader(io.StringIO(blanks()[name])))
    table = csv.DictReader(io.StringIO(raw,newline=""),strict=True)
    require(table.fieldnames==fields,"Use the unmodified header")
    for item in table:
        require(None not in item and None not in item.values(),"Missing or surplus cells")
        yield {k:v.strip() for k,v in item.items()}


def split_groups(raw):
    """Link repeats transitively across sessions, setups and physical specimens."""
    parent = {}
    def root(node):
        parent.setdefault(node,node)
        while node!=parent[node]:
            parent[node] = parent[parent[node]]
            node = parent[node]
        return node
    assignments = {}
    for row in rows("groups.csv",raw):
        key = tuple(row[k] for k in COLUMNS)
        require(all(re.fullmatch("[a-z][a-z0-9_-]{0,31}",v) for v in key),"Use anonymous lowercase IDs")
        split = row["split"]
        require(split in SPLITS and row["study"] in ("K1","K2","K4","K5"))
        require((row["study"],*key) not in assignments,"Duplicate study entry")
        assignments[(row["study"],*key)] = split
        start = root((0,key[0]))
        for i,v in enumerate(key[1:],1):
            parent[root((i,v))] = start
    groups = {}
    for (_,session,_,_),split in assignments.items():
        owner = root((0,session))
        require(groups.setdefault(owner,split)==split,"Linked records cross splits")
    counts = Counter(groups.values())
    return dict(assignments=len(assignments),independent=len(groups),
                groups={k:counts[k] for k in SPLITS},
                pilot_only=bool(counts["pilot"] or any(not counts[k] for k in SPLITS[1:])))


def metric(text,*,signed=False):
    if not text:
        return None
    require(re.fullmatch(r"-?[0-9]{1,5}(?:\.[0-9]{1,6})?",text),"Use finite decimal millimetres")
    number = Decimal(text)
    require(signed or number>=0,"Unsigned measurement")
    return number


def bracket(first,second,error,limits=None):
    """Conservative envelope, retaining repeat spread and instrument error separately."""
    if first is None or second is None:
        return dict(spread=None,interval=None,relation="missing_repeat")
    spread = abs(second-first)
    if error is None:
        return dict(spread=spread,interval=None,relation="missing_uncertainty")
    require(error>=0)
    low,high = min(first,second)-error,max(first,second)+error
    relation = "uncompared"
    if limits:
        lo,hi = limits
        relation = ("outside" if high<lo or low>hi else
                    "inside" if low>=lo and high<=hi else "overlaps_boundary")
    return dict(spread=spread,interval=(low,high),relation=relation)


def kitchen(raw):
    """Keep all raw readings local. No reconstruction from photos or guessed uncertainty."""
    fields = {code:(title,datum) for code,title,datum in K3}
    out = {}
    for row in rows("K3.csv",raw):
        k = row["id"]
        require(k in fields and k not in out and fields[k]==(row["quantity"],row["datum"]),
                "Duplicate or changed measurement datum")
        a,b = (metric(row[name],signed=k=="rim") for name in ("first_mm","second_mm"))
        error = metric(row["uncertainty_mm"])
        if k not in ("rim","return_left","return_right","projection","shelf_depth","basin_setback"):
            require(all(v is None or v>0 for v in (a,b)),"Expected a positive distance")
        out[k] = bracket(a,b,error,G7.get(k))
    require(out.keys()==fields.keys(),"Keep blank rows for unavailable dimensions")
    return out


def local(name):
    require(name in ("K3.csv","groups.csv"))
    path = PRIVATE/name
    require(path.resolve()==path and path.is_file() and path.stat().st_nlink==1
            and path.stat().st_size<=2_000_000,"Use an ordinary local intake file")
    return path.read_text(encoding="utf-8-sig")


if __name__=="__main__":
    import sys
    action, = sys.argv[1:]
    require(action in ("groups","K3"))
    if action=="groups":
        print(split_groups(local("groups.csv")))
    else:
        result = kitchen(local("K3.csv"))
        print("K3 paired rows with stated uncertainty",sum(r["interval"] is not None for r in result.values()))
        print("No room, motion or calibration claim. Keep all readings private.")
