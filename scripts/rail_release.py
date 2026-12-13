"""Evaluate passive rail readings locally. No hardware access or dataset export."""
import argparse
import csv
from itertools import product
from math import isfinite

from robot.ledger import ROOT
from robot.storage import Budget
from robot.tilt_slide import continuous,load,FIRST,LAST

ID=("direction","incline","repeat")
VALUES=("mass_g","mass_error_g","angle_deg","angle_error_deg","t0_s","t1_s","time_error_s",
        "x0_mm","x1_mm","position_error_mm")
FIELDS=(*ID,"state",*VALUES)
GROUPS=tuple(product((-1,1),(0,5,10)))
ORDER=[(*g,i) for g in GROUPS for i in range(1,6)]


def template():
    return [dict(zip(ID,key,strict=True),state="pending") for key in ORDER]


def envelope(m,em,a,ea,t0,t1,et):
    """Endpoint bounds. Constant release force is set by measured tilt."""
    if min(em,ea,et)<=0 or t0-et<0 or t1-et<=t0+et:
        raise ValueError("Intervals need positive uncertainty and ordered times")
    z=[]
    for g,angle,t,u in product((m-em,m+em),(a-ea,a+ea),(t0-et,t0+et),(t1-et,t1+et)):
        mass=.001*g
        load(mass,angle)
        z.append(1000.*(continuous(mass,angle,u)-continuous(mass,angle,t)))
    if a-ea<=0<=a+ea:
        z.append(0.)
    return min(z),max(z)


def interval(row):
    if row["state"] in ("pending","rejected","stopped"):
        return dict(state=row["state"])
    if row["state"]!="read":
        raise ValueError("Unknown observation state")
    v=[float(row[k]) for k in VALUES]
    if not all(map(isfinite,v)):
        raise ValueError("Nonfinite reading")
    m,em,a,ea,t0,t1,et,x0,x1,ex=v
    target=int(row["direction"])*int(row["incline"])
    if abs(a-target)+ea>1. or abs(t0-FIRST)+et>.05 or abs(t1-LAST)+et>.05 or ex<=0:
        raise ValueError("Reading outside angle, time or resolution protocol")
    try:
        soft=envelope(m,em,a,ea,t0,t1,et)
    except ValueError as exc:
        if str(exc)=="Requires a sub-limit tilt":
            return dict(state="out_of_range")
        raise
    observed=(x1-x0-2.*ex,x1-x0+2.*ex)
    def sign(pred):
        return int(observed[0]>pred[1])-int(observed[1]<pred[0])
    return dict(state="read",observed=observed,expected=soft,hard=sign((0.,0.)),soft=sign(soft))


def analyze(rows):
    by_id={}
    for r in rows:
        key=tuple(int(r[k]) for k in ID)
        if key not in ORDER or key in by_id:
            raise ValueError("Invalid or repeated attempt")
        by_id[key]=interval(r)
    if set(by_id)!=set(ORDER):
        raise ValueError("Keep all 30 rows, including attempts without readings")
    # Any level departure from zero, or missing control, leaves both directions inconclusive.
    level=all(q["state"]=="read" and q["hard"]==0 for k,q in by_id.items() if not k[1])
    out={}
    for j in GROUPS:
        z=[by_id[k] for k in ORDER if k[:2]==j]
        def score(law):
            if not all(r["state"]=="read" for r in z):
                return "incomplete"
            if j[1] and not level:
                return "level control unresolved"
            values={r[law] for r in z}
            if values=={1} or values=={-1}:
                return "excluded high" if values=={1} else "excluded low"
            return "overlap" if values=={0} else "mixed"
        out[j]=(score("hard"),score("soft"))
    return level,by_id,out


def local(name):
    folder=ROOT/"private"
    if not name.endswith(".csv") or not name[:-4].replace("-","").replace("_","").isalnum():
        raise ValueError("Choose a simple CSV filename under private")
    if folder.is_symlink() or (folder/name).is_symlink():
        raise ValueError("Use a regular file under private")
    return folder/name


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file",help="filename only, e.g. rail-left.csv")
    parser.add_argument("--blank",action="store_true",help="create a new blank sheet without overwriting")
    args=parser.parse_args()
    path=local(args.file)
    if args.blank:
        with Budget().reserve(200000):
            path.parent.mkdir(mode=0o700,exist_ok=True)
            with path.open("x",newline="") as f:
                writer=csv.DictWriter(f,fieldnames=FIELDS,lineterminator="\n")
                writer.writeheader()
                writer.writerows(template())
        return
    with path.open(newline="") as f:
        table=csv.DictReader(f)
        if tuple(table.fieldnames or ())!=FIELDS:
            raise ValueError("Keep the original columns in order")
        level,obs,scores=analyze(table)
    print("Level control complete and includes zero",level)
    for key in ORDER:
        print(key,obs[key])
    print("Direction and incline, hard and soft comparisons")
    for key in GROUPS:
        print(key,*scores[key],sep="    ")


if __name__=="__main__":
    main()
