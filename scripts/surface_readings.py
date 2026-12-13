"""Passive dry comparison. Never write or publish user readings."""
import argparse
import csv
from collections import Counter
import io
import math
from pathlib import Path
from random import Random

KINDS=("spoon","cup","sock","towel","separate")
KEYS=("order","round","item","radius_mm","yaw_deg","offset_mm")
VALUES=("ticket","surface","item_g","item_thickness_mm","entry_gap_mm","parallel_error_mm",
        "attempt","lift_mm","hold_s","drift_mm","second_lift_mm","second_shift_mm",
        "release_free","contact_loss","damage","notes")


def order():
    rng=Random(831410)
    index=0
    for run in range(1,11):
        kinds=list(KINDS)
        rng.shuffle(kinds)
        for kind in kinds:
            yaw=rng.choice((-12,-6,0,6,12))
            offset=rng.choice((-4,-2,0,2,4))
            radii=[2,8]
            rng.shuffle(radii)
            for r in radii:
                index+=1
                yield dict(zip(KEYS,map(str,(index,run,kind,r,yaw,offset)),strict=True))


def blank():
    s=io.StringIO()
    w=csv.DictWriter(s,KEYS+VALUES,lineterminator="\n")
    w.writeheader()
    w.writerows(order())
    return s.getvalue()


def score(r):
    def read(key):
        v=float(r[key])
        if not math.isfinite(v) or v<0.:
            raise ValueError(key)
        return v
    def bit(key):
        if r[key] not in ("0","1"):
            raise ValueError(key)
        return int(r[key])
    if r["attempt"]=="stop":
        if not r["notes"].strip():
            raise ValueError("Describe the stop")
        return "stop"
    if r["attempt"]!="done":
        raise ValueError("Use done or stop")
    if bit("damage") or read("parallel_error_mm")>.5:
        return "stop"
    if not (r["ticket"].strip() and r["surface"].strip() and
            read("item_g")>0. and read("item_thickness_mm")>0. and 0.<read("entry_gap_mm")<=104.):
        raise ValueError("Incomplete specimen or unsupported gap")
    cloth=r["item"] in ("sock","towel","separate")
    ok=[read("lift_mm")>=40.,read("hold_s")>=3.,read("drift_mm")<=(12. if cloth else 8.),
        bit("release_free"),not bit("contact_loss")]
    if r["item"]=="separate":
        ok.extend([read("second_lift_mm")<8.,read("second_shift_mm")<10.])
    if not cloth and r["item"]=="spoon" and read("item_thickness_mm")>6.:
        raise ValueError("Use the unmodified thin utensil")
    return "pass" if all(ok) else "miss"


def evaluate(s):
    reader=csv.DictReader(io.StringIO(s))
    if reader.fieldnames!=list(KEYS+VALUES):
        raise ValueError("Use the provided form")
    rows=list(reader)
    if len(rows)!=100:
        raise ValueError("Retain every row including pending attempts")
    groups=Counter()
    stop=pending=False
    prior=None
    paired=Counter()
    for a,b in zip(order(),rows,strict=True):
        if None in b or None in b.values() or any(a[k]!=b[k] for k in KEYS):
            raise ValueError("Pairing or order was changed")
        if not b["attempt"]:
            pending=True
            continue
        if pending or stop:
            raise ValueError("Retain the prefix and start a new sheet for a restart")
        status=score(b)
        groups[b["item"],b["radius_mm"],status]+=1
        if status=="stop":
            stop=True
        if prior:
            row,outcome=prior
            if not stop:
                if any(row[k]!=b[k] for k in ("ticket","surface","item_g","item_thickness_mm","entry_gap_mm")):
                    raise ValueError("Use one specimen, surface and entry gap per pair")
                outcomes={b["radius_mm"]:status,row["radius_mm"]:outcome}
                paired[b["item"],outcomes["8"],outcomes["2"]]+=1
            prior=None
        else:
            prior=b,status
    return groups,paired,stop


def report(groups,paired,stop):
    lines=["Passive shape screen only",f"Recorded {sum(groups.values())} of 100"]
    for item in KINDS:
        counts=[groups[item,str(k),"pass"] for k in (8,2)]
        reject=any(groups[item,str(k),"miss"]>=2 for k in (8,2))
        tag="incomplete"
        if reject:
            tag="one or both below target"
        elif sum(n for key,n in groups.items() if key[0]==item)==20 and not stop:
            tag="both clear the passive threshold"
        lines.append(f"{item}   R8 {counts[0]}/10    R2 {counts[1]}/10    "
                     f"R2 gains {paired[item,'miss','pass']} losses {paired[item,'pass','miss']}    {tag}")
    if stop:
        lines.append("STOP   End this comparison and retain the reason")
    return "\n".join(lines)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("path",type=Path)
    print(report(*evaluate(p.parse_args().path.read_text())))
