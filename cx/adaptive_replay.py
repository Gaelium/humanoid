"""Chronological shadow evaluation from the existing native minute lines, with no simulation."""
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

from .adaptive import REPORT, RECEIPT, Recovery, check
from .reference import ROOT, sha

BASE = ROOT/".local/cxjobs/cxpace04"
LOG = ROOT/".local/cx01/jobs/cxpace02-public-a.log"
LAUNCH = ROOT/".local/cxjobs/cxrooms02/launches/bba3550527a14eabb19a23f49a254c8c.json"
INPUT = "9410ccab24cf47f2538eaf2295f5fe1c46fb9cdb8f2356f7200e96b9c22c1785"
PREFIX = "440de4dba582e9bdc3cc2ada13be93ca3e5f943fa6a0d29041227951a83d5474"
SOURCES = ("cx/ADAPTIVE.md","cx/adaptive.py","cx/adaptive_replay.py","tests/test_cx_adaptive.py")
TRAIN,FIRST,LAST = 178,211,450


def read(file):
    check(file.resolve()==file)
    return file.read_bytes()


def decode(content,limit):
    check(limit in (TRAIN,LAST))
    rows,whole = [],bytearray()
    rate = None
    for line in content.splitlines(keepends=True):
        if not line.endswith(b"\n"):
            break
        whole.extend(line)
        if line.startswith(b"Production minute "):
            _,_,tag,data = line.split(b" ",3)
            check(int(tag)==rate)
            rows.append((rate,json.loads(data)))
            if len(rows)==TRAIN:
                check(sha(whole)==PREFIX)
            if len(rows)==limit:
                break
        elif line==b"Pacing cpu 2 qualified\n":
            check(rate is None)
            rate = 2
        elif line.startswith(b"Restore 1:7 "):
            check(rate==2 and len(rows)==45)
            rate = 7
        elif line.startswith(b"Elapsed "):
            break
        elif not line.startswith((b"CPU [28], start ",b"Additional rest for service activity")):
            raise ValueError("Unexpected record in original guard")
    check(len(rows)==limit)
    return rows,sha(whole)


def assess(rows,first):
    """Stage on entry. A change at the end of a minute never earns a minute at the new rate."""
    chosen = rows[first-1:]
    check(len(chosen)>0 and [r["minute"] for r in chosen]==list(range(first,len(rows)+1)))
    hot = [r["minute"] for r in chosen if r["grade"] in ("hot","veto")]
    rises = [r["minute"] for r in chosen if r["after"]<r["before"]]
    falls = [r["minute"] for r in chosen if r["after"]>r["before"]]
    censored = [m for m in rises if m+5>len(rows)]
    soon = [m for m in rises if any(m<h<=m+5 for h in hot)]
    streak = longest = 0
    for r in chosen:
        streak = streak+1 if r["before"]==2 and r["minute"] not in hot else 0
        longest = max(longest,streak)
    counts = Counter(str(r["before"]) for r in chosen)
    return dict(first=first,last=len(rows),minutes=len(chosen),entry_rates=dict(counts),
                recorded_rates=dict(Counter(str(r["recorded"]) for r in chosen)),
                cool=sum(r["grade"]=="cool" for r in chosen),high_minutes=hot,falls=falls,
                rises=rises,high_within_5=soon,censored=censored,permanent_veto=chosen[-1]["veto"],
                longest_at_2_without_high=longest,opportunities=len(chosen)-counts["7"],
                peak_C=max(r["peak_C"] for r in chosen),worker_peak_C=max(r["worker_C"] for r in chosen),
                max_p95_C=max(r["p95_C"] for r in chosen),
                changes=[(r["minute"],r["after"]) for r in chosen if r["before"]!=r["after"]])


def candidate(r):
    check((r["first"],r["last"],r["minutes"])==(FIRST,LAST,240))
    return (not r["permanent_veto"] and r["opportunities"]>=120 and
            r["longest_at_2_without_high"]>=20 and len(r["high_within_5"])<=2)


def binding():
    check(sha(read(LAUNCH))==INPUT and sha(read(REPORT))==RECEIPT)
    return dict(batch="cxpace04",prior=RECEIPT,launch_sha256=INPUT,design_sha256=PREFIX,
                start=FIRST,stop=LAST,files={n:sha(read(ROOT/n)) for n in SOURCES})


def freeze():
    check(BASE.resolve()==BASE and not BASE.exists())
    raw = read(LOG)
    decode(raw,TRAIN)
    n = sum(line.startswith(b"Production minute ") for line in raw.splitlines())
    check(TRAIN<=n<FIRST)
    proof = dict(**binding(),recorded=n,utc=datetime.now(timezone.utc).isoformat())
    BASE.mkdir()
    with (BASE/"registration.json").open("x") as out:
        print(json.dumps(proof,sort_keys=True),file=out)
    return proof


def evaluate(forward):
    saved = read(BASE/"registration.json")
    proof = json.loads(saved)
    check(TRAIN<=proof["recorded"]<FIRST and all(proof[k]==v for k,v in binding().items()))
    source,digest = decode(read(LOG),LAST if forward else TRAIN)
    state = Recovery(read(REPORT),replay=True)
    rows = []
    for rate,stats in source:
        rows.append(dict(**state.close(stats),recorded=rate,peak_C=stats["peak_C"],
                         p95_C=stats["p95_C"],worker_C=stats["worker_C"]))
    results = assess(rows,FIRST if forward else 1)
    return dict(registration=proof,registration_sha256=sha(saved),log_prefix_sha256=digest,
                temperature_replay_only=True,changed_physical_rate=False,stats=results,
                live_test_candidate=candidate(results) if forward else None)


def main():
    op, = sys.argv[1:]
    check(op in ("freeze","design","forward"))
    value = freeze() if op=="freeze" else evaluate(op=="forward")
    print(json.dumps(value,indent=2,sort_keys=True,allow_nan=False))


if __name__=="__main__":
    main()
