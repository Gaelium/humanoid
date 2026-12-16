"""Recover route selection from already audited public runs. No physics or image inputs."""
import argparse
import csv
from io import StringIO
import json

from .reference import ROOT, sha


def routes(summary, folder):
    if (summary["manifest"]["batch"]!="cxrooms02" or summary["manifest"]["split"]!="development"
            or summary["workers"]!=[1] or summary["human_interventions"]):
        raise ValueError("Wrong room experiment")
    observations = {(r["method"],r["task"],r["cell"]):r for r in summary["observations"]}
    if len(observations)!=len(summary["observations"]) or len(observations)!=summary["completed"]:
        raise ValueError("Missing observation")
    rows,hashes = {},{}
    for f in folder.glob("*.json"):
        data = f.read_bytes()
        record = json.loads(data)
        request = record["request"]
        tag,c = request["variant"],request["case"]
        key = tag,c["task"],c["cell"]
        if key not in observations:
            continue  # A completed full panel can contain additional requests outside this prefix.
        if key in rows or f.stem!=record["job"]:
            raise ValueError("Duplicate or renamed request")
        hashes[f.stem] = sha(data)
        r, = record["rows"]
        check = observations[key]
        if (r["configuration"]!=tag or r["task"]!=key[1] or r["cell"]!=key[2]
                or r["stage"]!=check["stage"] or r["events"]!=check["events"]
                or r["plan_s"]!=check["plan_s"] or r.get("duration")!=check["duration"]):
            raise ValueError("Unmatched public observation")
        rows[key] = dict(task=key[1],cell=key[2],block=r["public_block"],configuration=tag,
                         credit=int(r["credited"]),stage=r["stage"],arm=r.get("arm"),tested=r.get("tested"),
                         stop_mm=r.get("stop_mm"),path_sha256=r.get("path_sha256"),
                         screen_mm=r.get("screen_mm"),interference=" ".join(check["contact"] or []),
                         events=" ".join(r["events"]),plan_s=r["plan_s"],motion_s=r.get("duration"),
                         worker_s=record["wall_s"],cpu_s=record["cpu_s"],peak_kib=record["peak_kib"])
    digest = sha(json.dumps(hashes,sort_keys=True,separators=(",",":")).encode())
    if set(rows)!=set(observations) or digest!=summary["completed_sha256"]:
        raise ValueError("Missing or changed job bytes")
    output = StringIO()
    writer = csv.DictWriter(output,fieldnames=list(next(iter(rows.values()))),lineterminator="\n")
    writer.writeheader()
    for k in sorted(rows,key=lambda k:(k[1:],k[0])):
        writer.writerow(rows[k])
    return output.getvalue()


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("panel",choices=("diagnostic","full"))
    name = f"cxrooms02_{p.parse_args().panel}.json"
    src = json.loads((ROOT/"cx/results"/name).read_bytes())
    print(routes(src,ROOT/".local/cxjobs/cxrooms02/completed"),end="")
