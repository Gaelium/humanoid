"""F28d repeat image diagnostics with matched adjacent controls."""
from scripts.challenges import store
from robot.ledger import records

def cases():
    for n in ("unifiedload","unifiedunload"):
        g={r["case"]:r for r in records(batch=n) if r["outcome"] in ("pass","fail")}
        for i in sorted(g):
            if g[i]["retries"]:
                assert g[i]["mode"]=="A" and not g[i+1]["retries"]
                for r in (g[i],g[i+1]):
                    yield dict(r["initial"],size_trace=True,repeat_of=r["id"])


if __name__=="__main__":
    store("sizesight",dict(common={},cases=list(cases())))
