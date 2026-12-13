"""Read-only, standard-library paired comparison against the frozen G7 requests.

Reads the five per-run CSVs or a single concatenated candidate CSV with the
same column names. Gates are recomputed from observations. A passing audit
cannot establish that the observations were measured correctly.
"""
import argparse
import csv
from math import isfinite
from pathlib import Path
import re
import sys

DEFAULT=Path(__file__).resolve().parents[1]/"evidence"
BLOCKS=("homesone","homestwo","homesthree","homesfour","homesfive")
FIELDS="run task cell mode seed room valid robot_overlap_mm executed screen_mm passed peak_N".split()
AUDITED=("plate","bowl","spoon")
STAGES=("invalid","robot_overlap","path","predicted","action","load","complete")


def number(value):
    x=float(value)
    if not isfinite(x):
        raise ValueError("Expected finite measurement")
    return x


def bit(value):
    if value in ("1","True"):
        return True
    if value in ("0","False"):
        return False
    raise ValueError("Expected a boolean field")


def classify(row):
    valid,ran,passed=(bit(row[k]) for k in ("valid","executed","passed"))
    overlap=number(row["robot_overlap_mm"])
    if overlap<0 or not ran and passed:
        raise ValueError("Invalid penetration or pass on a refusal")
    if ran!=bool(row["screen_mm"]):
        raise ValueError("Expected one clearance for each motion")
    audited=ran and row["task"] in AUDITED
    if audited!=bool(row["peak_N"]):
        raise ValueError("Expected a support measurement on each audited motion only")
    peak=number(row["peak_N"]) if audited else 0.
    if peak<0:
        raise ValueError("Expected nonnegative excess force")
    gap=number(row["screen_mm"]) if ran else None
    tests=(not valid,overlap>0,not ran,ran and gap<0,not passed,peak>10.,True)
    stage=STAGES[tests.index(True)]
    return dict(stage=stage,credited=int(stage=="complete"),four=int(stage=="complete" and gap>=4.),
                valid=valid,ran=ran,room=row["room"])


def index(rows,baseline=False):
    lookup={}
    ids=set()
    for r in rows:
        key=r["task"],r["cell"],r["mode"],int(r["seed"])
        if not r["run"] or r["run"] in ids or key in lookup:
            raise ValueError(f"Missing ID, duplicate ID or repeated request at {key}")
        if not re.fullmatch("[0-9a-f]{64}",r["room"]):
            raise ValueError(f"Invalid room digest at {key}")
        ids.add(r["run"])
        try:
            score=classify(r)
        except (TypeError,ValueError) as error:
            raise ValueError(f"Bad measurements on {r['run']} at {key}") from error
        if baseline and any(str(score[k])!=r[k] for k in ("stage","credited","four")):
            raise ValueError(f"Checkpoint score mismatch at {key}")
        lookup[key]=score
    if not lookup:
        raise ValueError("No rows found")
    return lookup


def rows(path):
    paths=[path/(n+".csv") for n in BLOCKS] if path.is_dir() else [path]
    for src in paths:
        with src.open(newline="",encoding="utf-8") as stream:
            reader=csv.DictReader(stream)
            keys=reader.fieldnames or []
            if set(FIELDS)-set(keys) or len(set(keys))!=len(keys):
                raise ValueError(f"Missing or duplicate columns in {src}. Need {FIELDS}")
            for row in reader:
                if None in row or None in row.values():
                    raise ValueError(f"Incorrect column count in {src}")
                yield row


def compare(base,other):
    if base.keys()!=other.keys():
        raise ValueError(f"Different requests. Missing {len(base.keys()-other.keys())}, extra {len(other.keys()-base.keys())}")
    groups={}
    for key,a in base.items():
        task,cell,mode,_=key
        b=other[key]
        if a["room"]!=b["room"] or a["valid"]!=b["valid"]:
            raise ValueError(f"Scene or validity changed at {key}")
        for t in (task,"all"):
            for c in (cell,"all"):
                groups.setdefault((t,c,mode),[]).append((a,b))
    out=[]
    for (t,c,m),pairs in sorted(groups.items()):
        def count(side,field):
            return sum(pair[side][field] for pair in pairs)
        n=len(pairs)
        wins=sum(b["credited"]>a["credited"] for a,b in pairs)
        losses=sum(a["credited"]>b["credited"] for a,b in pairs)
        out.append(dict(task=t,cell=c,mode=m,scheduled=n,
                        baseline=count(0,"credited"),candidate=count(1,"credited"),
                        gains=wins,losses=losses,delta_pp=round(100*(wins-losses)/n,6),
                        baseline_4mm=count(0,"four"),candidate_4mm=count(1,"four"),
                        baseline_ran=count(0,"ran"),candidate_ran=count(1,"ran"),
                        **{"candidate_"+k:sum(b["stage"]==k for a,b in pairs) for k in STAGES[:-1]}))
    return out


def audit(base,summary):
    if len(base)!=3000:
        raise ValueError("The G7 reference requires 3,000 records")
    expected={(r["task"],r["cell"],r["mode"]):r for r in compare(base,base)}
    if len(expected)!=160:
        raise ValueError("Missing G7 strata")
    with summary.open(newline="",encoding="utf-8") as stream:
        for r in csv.DictReader(stream):
            z=expected.pop((r["task"],r["cell"],r["mode"]))
            mapping=dict(scheduled="scheduled",credited="baseline",four="baseline_4mm",ran="baseline_ran")
            mapping.update({"stage_"+k:"candidate_"+k for k in STAGES[:-1]})
            if any(int(r[k])!=z[target] for k,target in mapping.items()):
                raise ValueError(f"Published totals differ at {z}")
    if expected:
        raise ValueError("Incomplete G7 summary")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("candidate",type=Path,help="One CSV or a directory of five CSVs")
    p.add_argument("--baseline",type=Path,default=DEFAULT,help="Verified checkpoint evidence directory")
    args=p.parse_args()
    base=index(rows(args.baseline),baseline=True)
    audit(base,args.baseline/"unseen.csv")
    output=compare(base,index(rows(args.candidate)))
    writer=csv.DictWriter(sys.stdout,fieldnames=list(output[0]),lineterminator="\n")
    writer.writeheader()
    writer.writerows(output)


if __name__=="__main__":
    main()
