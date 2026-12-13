"""Refine both F40f meshes with the original source and boundary conditions."""
import argparse
import json
import resource
from pathlib import Path
from time import perf_counter

from . import bracket
from robot.ledger import atomic, hash_file, ROOT
from robot.storage import Budget

STEPS=(.64,.58)


def run(key,h):
    with Budget().reserve(280_000_000):
        bracket.OUT.mkdir(parents=True,exist_ok=True)
        start=perf_counter()
        record=bracket.test(key,h)
        record["source"][str(Path(__file__).relative_to(ROOT))]=hash_file(Path(__file__))
        out=bracket.OUT/(record["case"]+".json")
        value=json.dumps(record,indent=2,sort_keys=True,allow_nan=False)+"\n"
        if out.exists() and value!=out.read_text():
            atomic(out.with_suffix(".recheck.json"),value)
            raise SystemExit("Rebuild differs")
        if not out.exists():
            atomic(out,value)
        print(round(perf_counter()-start,2),"s,",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,"kiB")
        print([(r["restraint"],r["load"],round(r["drive_mm"],5),round(float(r["outer_norm_mm"]),5))
               for r in record["tests"]])


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("key",choices=bracket.KEYS)
    cli.add_argument("h",type=float,choices=STEPS)
    args=cli.parse_args()
    run(args.key,args.h)
