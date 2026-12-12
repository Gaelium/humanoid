"""Compact deterministic replay for a missing signed endpoint."""
from . import sink
from .ledger import canonical,digest
from .run import clean


def fingerprint(row):
    return digest(canonical(clean({k:row.get(k) for k in
        ("metrics","events","event_s","outcome","interventions","retries","assets_sha256")})).encode())


def reduce_result(row,c):
    m=row["metrics"]
    signed=m.pop("signed_mm",None)
    clock=m.pop("signed_s",None)
    mark=fingerprint(row)
    ok=signed is not None and mark==c["original_sha256"]
    if ok:
        row["metrics"]=m={}
    else:
        row["cause"]="simulation"
        row["outcome"]="fail"
        row["events"]=[*row["events"],"reproduction"]
        row.setdefault("event_s",{})["reproduction"]=clock
    m.update(matched=ok,measured_sha256=mark,signed_mm=signed,signed_s=clock)


def solve(c,row,capture=None):
    sink.solve(dict(c["scenario"],signed_center=True),row,capture)
    reduce_result(row,c)
