"""A separate wall-rest schedule for the device companion, evaluated on immutable minutes."""
from collections import Counter
import json
from statistics import median
import sys

from .co_run import JOBS,ROOT,require,sha

PARENT = JOBS/"cxdual01/glong1gripr-b8c4922d884749128534b04e836fa7f2"
LEVELS = (7.,5.,3.,2.)
FILES = ("device_restore.py","RESTORE_DEVICE.md")
START,END = 30,41


def samples_ok(row):
    return (row["n"]>=1000 and row["run_s"]>=3. and row["median"]<=55 and row["p95"]<=63 and
            row["worker"]<=65 and row["gpu"]<=60 and row["free"]>=3072)


def is_warning(cpu,worker,gpu,free):
    return cpu>=83 or worker>=72 or gpu>=70 or free<2700


class Rule:
    def __init__(self):
        self.ratio = 2.
        self.minute = self.quiet = self.limit = 0
        self.singles = []

    def close(self,r,warnings):
        self.minute += 1
        now = self.minute
        require(r["minute"]==now and 0<=warnings<=r["n"] and 0.<r["package"]<85 and
                0.<r["worker"]<76 and 0.<r["gpu"]<74 and r["free"]>=2304 and
                bool(warnings)==is_warning(r["package"],r["worker"],r["gpu"],r["free"]))
        before = self.ratio
        self.singles = [v for v in self.singles if v>now-30]
        single = warnings==1 and r["package"]==83 and samples_ok(r)
        hot = bool(warnings or r["n"]<1000 or r["p95"]>70)
        require(hot==r["hot"])
        if single:
            self.singles.append(now)
        elif hot:
            self.limit = now+30
        ceiling = 5. if len(self.singles)>=3 else 3. if len(self.singles)==2 else 2.
        if hot or now<=self.limit:
            self.quiet,self.ratio = 0,7.
        elif r["median"]>55 or r["p95"]>63:
            self.quiet,self.ratio = 0,LEVELS[max(0,LEVELS.index(before)-1)]
        else:
            self.quiet = self.quiet+1 if samples_ok(r) and r["package"]<=82 else 0
            if self.quiet>=(3 if before==3 else 2):
                self.ratio = LEVELS[min(3,LEVELS.index(before)+1)]
                self.quiet = 0
        self.ratio = max(self.ratio,ceiling)
        return dict(before=before,after=self.ratio,ceiling=ceiling,single=single,quiet=self.quiet,
                    blocked=max(0,self.limit-now),warnings=warnings)


def part(r,segment):
    p = [v["cpu"] for v in segment]
    n = len(p)
    require(n==r["n"] and r["package"]==max(p) and r["median"]==median(p)
            and r["p95"]==sorted(p)[(95*n-1)//100] and
            r["worker"]==max(v["core_worker"] for v in segment)
            and r["gpu"]==max(v["temp"] for v in segment)
            and r["free"]==min(v["free"] for v in segment))
    duration = segment[-1]["s"]-segment[0]["s"]
    active = sum(b["s"]-a["s"] for a,b in zip(segment,segment[1:]) if a["state"]=="run")
    require(60.<=r["end"]-r["begin"]<=61. and abs(duration-r["end"]+r["begin"])<=.00011
            and abs(active-r["run_s"])<=.05)
    return sum(is_warning(v["cpu"],v["core_worker"],v["temp"],v["free"]) for v in segment)


def opportunity(seq):
    return sum(1./(v+1.) for v in seq)/len(seq)


def replay(*,design=False):
    from .co_report import NATIVE,activity,native,read,parse
    end = 22 if design else END
    start = 1 if design else START
    docs = [read(PARENT/f"window-{i:04d}.json") for i in range(1,end+1)]
    rows = [json.loads(doc) for doc in docs]
    file = PARENT/"device.csv"
    n = sum(r["n"] for r in rows)
    require(file.resolve()==file)
    with file.open("rb") as f:
        data = b"".join(f.readline() for _ in range(n+1))
    trace = parse(data)
    require(len(trace)==n)
    policy = json.loads(read(PARENT/"policy.json"))
    require(policy["name"]=="steady01" and all(sha(read(ROOT/"cx"/p))==d for p,d in policy["files"].items()))
    rule = Rule()
    actions = []
    cursor,old = 0,2.
    for row in rows:
        require(row["before"]==old and row["after"] in LEVELS)
        old = row["after"]
        window = trace[cursor:cursor+row["n"]]
        warnings = part(row,window)
        step = rule.close(row,warnings)
        if row["minute"]==start:
            initial = cursor
        actions.append(dict(minute=row["minute"],observed=row["before"],**step))
        cursor += row["n"]
    first,last = trace[initial]["utc"],trace[-1]["utc"]
    cpu = native(NATIVE,first,last,monotonic=True)
    segment = rows[start-1:]
    selected = actions[start-1:]
    reference = opportunity([r["observed"] for r in selected])
    proposed = opportunity([r["before"] for r in selected])
    valid = (all(samples_ok(r) and r["package"]<=82 for r in segment) and
             cpu["overlap"]["peak_logged_C"]<85 and proposed>=1.25*reference)
    result = dict(batch="cxdual03",folder=PARENT.name,first=start,last=end,design=design,
                  source={p:sha(read(ROOT/"cx"/p)) for p in FILES},guard=sha(data),windows=sha(b"".join(docs)),
                  actions=actions,original=reference,proposed=proposed,ratio=proposed/reference,
                  package=max(r["package"] for r in segment),p95=max(r["p95"] for r in segment),
                  worker=max(r["worker"] for r in segment),gpu=max(r["gpu"] for r in segment),
                  free=min(r["free"] for r in segment),native=cpu,activity=activity(trace,first,last),
                  opportunities=Counter(str(int(s["before"])) for s in selected),
                  eligible=bool(not design and valid),additional_task_rows=0)
    return result


if __name__=="__main__":
    flag, = sys.argv[1:]
    require(flag in ("design","forward"))
    print(json.dumps(replay(design=flag=="design"),indent=2,sort_keys=True,allow_nan=False))
