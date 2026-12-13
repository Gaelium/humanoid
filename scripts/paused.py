"""Exact inventory of registered inputs and unfinished experiments at a handoff.

An open batch may be published only with an explicit list of every missing
index, the config digest and the complete record digest. No attempt is added
or reclassified by this module. A normal complete batch needs no exception.
"""
import argparse
from collections import Counter
from contextlib import contextmanager
import fcntl
import json
import re

from robot.ledger import ROOT,atomic,canonical,digest,hash_file,records
from robot.run import expand

ROOT_E=ROOT/"evidence"
INVENTORY=ROOT_E/"paused.json"


def describe(config_hash,settings,rows):
    cases=expand(settings)
    if not cases or not re.fullmatch("[0-9a-f]{64}",config_hash):
        raise ValueError("Missing registered input")
    complete=Counter(settings.get("retain",[]))
    complete.update(r["case"] for r in rows if r["outcome"]!="interrupted")
    if complete-Counter(range(len(cases))):
        raise ValueError("Duplicate, retained or out-of-range result")
    missing=sorted(set(range(len(cases)))-set(complete))
    if any(r["config_sha256"]!=config_hash or not 0<=r["case"]<len(cases) for r in rows):
        raise ValueError("Record input differs from sealed input")
    # Order-independent over rows, byte-exact over the canonical representation of each row.
    hashes={r["id"]:digest(canonical(r).encode()) for r in rows}
    if len(hashes)!=len(rows):
        raise ValueError("Duplicate identifier")
    if not missing:
        return None
    status="interrupted" if any(r["outcome"]=="interrupted" for r in rows) else "partial" if rows else "registered_only"
    return dict(status=status,config_sha256=config_hash,
                records_sha256=digest(canonical(hashes).encode()),attempts=len(rows),
                finished=len(complete)-len(settings.get("retain",[])),retained=settings.get("retain",[]),
                interrupted=sum(r["outcome"]=="interrupted" for r in rows),
                planned=len(cases),remaining=missing,
                runtime=settings.get("runtime","classic"),models=sorted({c["model"] for c in cases}))


def require(entry,config_hash,settings,rows):
    actual=describe(config_hash,settings,rows)
    if not actual or actual!=entry:
        raise ValueError("Open batch differs from the published inventory. Audit the records before refreshing it.")


@contextmanager
def quiet(name):
    if not re.fullmatch("[a-z][a-z0-9_-]*",name):
        raise ValueError("Invalid batch name")
    (ROOT/".local").mkdir(exist_ok=True)
    with (ROOT/".local"/(name+".lock")).open("a") as fd:
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if any((ROOT_E/"pending"/name).glob("*.json")):
            raise ValueError("Pack the stopped batch before sealing "+name)
        yield


def inventory(names):
    out={}
    for n in sorted(names):
        with quiet(n):
            path=ROOT_E/"configs"/(n+".json")
            settings=json.loads(path.read_text())["settings"]
            if settings!=json.loads((ROOT/"scenes"/path.name).read_text()):
                raise ValueError("Registered case list changed for "+n)
            entry=describe(hash_file(path),settings,list(records(batch=n)))
            if entry:
                out[n]=entry
    return out


def inspect(expected):
    if expected!=inventory(expected):
        raise ValueError("The pause record needs review")
    for n,item in expected.items():
        print(n,item["status"],"finished",item["finished"],"missing",len(item["remaining"]))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    options=parser.add_mutually_exclusive_group()
    options.add_argument("--seal",nargs="+",help="Register these specific incomplete or unstarted batches")
    options.add_argument("--refresh",action="store_true",help="Refresh previously sealed entries after review")
    args=parser.parse_args()
    expected=json.loads(INVENTORY.read_text()) if INVENTORY.exists() else {}
    if args.refresh or args.seal:
        expected=inventory(set(expected).union(args.seal or ()))
        atomic(INVENTORY,json.dumps(expected,sort_keys=True,indent=2)+"\n")
    inspect(expected)
