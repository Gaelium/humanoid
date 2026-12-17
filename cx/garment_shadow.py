"""Replay observed wall decisions on historical short control telemetry. No rate projection."""
import json

from .co_report import read,parse
from .co_run import JOBS,ROOT,require,sha
from .garment_rule import Recovery
from .garment_active import Isolated


def timeline(policy,rows):
    times = {}
    decisions = []
    t0 = rows[0]["s"]
    prior = rows[0]
    for row in rows:
        before = policy.ratio
        times[str(int(before))] = times.get(str(int(before)),0.)+row["s"]-prior["s"]
        state = policy.sample(row["s"],row["cpu"],row["core_worker"],prior["state"]=="rest",
                              row["temp"],row["free"])
        if policy.ratio!=before:
            decisions.append([round(row["s"]-t0,3),policy.ratio])
        prior = row
    return dict(seconds_by_wall_rest={k:round(t,4) for k,t in times.items()},changes=decisions)


def comparison():
    path = ROOT/"cxcloth/results/cxcloth15_short0_grip_jobs.json"
    jobs = json.loads(read(path))
    require(len(jobs)==3)
    steps = []
    for j in jobs:
        s = j["schedule"]
        raw = read(JOBS/"cxdual01"/s["folder"]/"device.csv")
        require(sha(raw)==j["guard_sha256"])
        if s["stop"]:
            raw = b"".join(raw.splitlines(keepends=True)[:-1])
        rows = parse(raw)
        original = timeline(Recovery(),rows)
        candidate = timeline(Isolated(),rows)
        expected = [r[2] for r in s["changes"] if r[1]!=r[2]]
        require(expected==[v for t,v in original["changes"]])
        steps.append(dict(folder=s["folder"],original=original,candidate=candidate,
                          abort=s["stop"],guard=j["guard_sha256"]))
    return dict(registration="cxdual02",panel=sha(read(path)),trial="isolated01",
                steps=steps,additional_task_rows=0,live=False)


if __name__=="__main__":
    print(json.dumps(comparison(),sort_keys=True,indent=2))
