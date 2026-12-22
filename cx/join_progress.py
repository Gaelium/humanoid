"""Report paired household outcomes from the independently authenticated G8 and G9 panels."""
import json
import os
from pathlib import Path
from statistics import median
import sys

from . import frozen, interactions, isolated_join, join, join_evidence, join_recovery, twin
from .co_run import require
from .reference import ROOT


def group_jobs(group):
    """Only whole, registered comparisons may be checked between launches."""
    jobs = isolated_join.requested(group)
    require(jobs and group.startswith(("view", "watch", "cross")), "Unknown comparison")
    panel = "watch" if "watch" in group else "view"
    if group.startswith("cross"):
        # Authenticate the original integrated arms again on both bodies.
        prefix = jobs[0][0].replace("cross"+panel, "joinwatch" if panel == "watch" else "join")[:-1]
        jobs += [(prefix+c, "cx.join_recovery" if panel == "watch" else "cx.join") for c in "mf"]
    return panel, jobs


def group_report(group):
    """Read a single group with the original verifiers. Full reports still reread all evidence."""
    panel, jobs = group_jobs(group)
    study = join_recovery if panel == "watch" else join
    source = dict(join.sources(study.FILES),subset=frozen.digest(frozen.sources()))
    rows = {}
    for name,module in jobs:
        end, = twin.BASE.glob(name+"-*/end.json")
        reader = interactions if module == "cx.interactions" else join_evidence.PANEL[panel]
        row = reader.verified(end.parent)
        require(row["name"] == name and row["source"] == source and row["code"] not in rows)
        rows[row["code"]] = row
    columns = {c:dict(name=r["name"],strict=r["values"]["strict"],events=r["values"]["events"],
                      failed=gate_checks(r["values"],panel),frames=r["tape"]["frames"] if r["tape"] else 0,
                      archive=r.get("archive"),sha256=r["guard"]["hashes"]["result.json"])
               for c,r in rows.items()}
    matches = {a+b:interactions.match(panel,rows[a],rows[b]) for a in rows for b in rows if a < b}
    exact = {a+b:join_evidence.compare(rows[a],rows[b],panel,join_evidence.observation)
             for a,b in join_evidence.REPEATS[panel] if a in rows and b in rows}
    return dict(group=group,columns=columns,matches=matches,exact=exact,decision=None)


def gate_checks(values, panel):
    """Keep all vetoes, including a refusal or a second fault after an earlier failure."""
    reasons = []
    if panel == "view":
        if not values["ran"]:
            reasons.append("no_motion")
        if not values["credit"]:
            reasons.append("task_gate")
        require(not values["credit"] or values["ran"])
        require(values["strict"] == (values["credit"] and not values["contact"]))
    else:
        require(panel == "watch" and values["within_time"] == (values["sim_s"] <= 80.))
        for key in ("done", "placed", "post_settled", "screen", "within_time"):
            if not values[key]:
                reasons.append(key)
        require(values["raw"] == (values["done"] and not values["events"]))
    if values["contact"]:
        reasons.append("interference")
    if values["events"]:
        reasons.append("events")
    require(values["strict"] == (not reasons), "Strict credit and recorded failures disagree")
    return reasons


def compare(items, indices, control, panel):
    """Pair on each condition before reducing. Never let an earlier success mask a new loss."""
    from .stats import paired
    available = [i for i in indices if (i,control) in items and (i,"i") in items]
    progress = dict(expected=len(indices), observed=available, missing=sorted(set(indices)-set(available)),
                    gains=[], losses=[], new_interference=[], new_silent=[], new_events={})
    for i in available:
        a,b = [items[i,c] for c in (control,"i")]
        require(all(a[k] == b[k] for k in ("image_sha256","machine_sha256","case")),
                "The integrated trial changed the control inputs")
        x,y = a["outcome"], b["outcome"]
        diff = interactions.safety(x,y)
        if y["strict"] and not x["strict"]:
            progress["gains"].append(i)
        for flag, target in (("strict_loss","losses"),("new_interference","new_interference"),
                             ("new_silent","new_silent")):
            if diff[flag]:
                progress[target].append(i)
        if diff["new_events"]:
            progress["new_events"][str(i)] = diff["new_events"]
    progress["clean"] = not any(progress[k] for k in ("losses","new_interference","new_silent","new_events"))
    if not progress["missing"]:
        scores = [[items[i,c]["outcome"]["strict"] for i in indices] for c in (control,"i")]
        progress["strict"] = paired(*scores)
        if panel == "watch":
            moving = [i for i in indices if join_recovery.CASES[i][1] != "still"]
            if moving:
                base, trial = [median(items[i,c]["outcome"]["sim_s"] for i in moving)
                               for c in (control,"i")]
                require(base > 0 and trial > 0)
                progress["disturbed"] = dict(indices=moving, control_s=base, integrated_s=trial,
                                              at_least_ten_percent=trial <= .90*base)
    return progress


def report(study, panel):
    """Screen the original integrated machine. Hardware changes require their crossed controls."""
    require(panel in ("view","watch"))
    view = panel == "view"
    cases = join.CASES if view else join_recovery.CASES
    module = "cx.join" if view else "cx.join_recovery"
    plan = [(name, (join if view else join_recovery).job(name))
            for _,name,m in isolated_join.groups() if m == module]
    records = study["rows"]
    n = len(records)
    require(study["batch"] == ("cxjoin01" if view else "cxjoin02") and
            n == study["completed"] <= study["expected"] == len(plan) and
            study["complete"] == (n == len(plan)) and study["human_interventions"] == 0)
    items = {(r["index"],r["code"]):r for r in records}
    require(len(items) == n and set(items) == {key for _,key in plan[:n]}, "Missing or duplicated condition")
    failures = []
    for name, key in plan[:n]:
        r = items[key]
        require(r["name"] == name and list(r["case"]) == list(cases[key[0]]) and
                r["frames"] >= 0 and bool(r["tape_sha256"]) == bool(r["frames"]))
        v = r["outcome"]
        if view:
            require(bool(r["frames"]) == v["ran"])
        reasons = gate_checks(v,panel)
        if reasons:
            failures.append(dict(name=name,failed=reasons,events=v["events"]))
    segments = {"layouts":range(8)} if view else {"nominal":range(9),"side":range(9,13)}
    screens = {}
    for label, indices in segments.items():
        checks = {c:compare(items,indices,c,panel) for c in "ks"}
        for c,check in checks.items():
            source = study["contrasts"][label][c+"i"]
            require(check["observed"] == source["indices"])
            if check["observed"]:
                require(check["gains"] == source["gains"] and check["losses"] == source["losses"] and
                        check["clean"] == (not source["warnings"]))
            require(source["complete"] == (not check["missing"]))
            if source["complete"]:
                require(check["strict"] == source["strict"])
        screens[label] = checks
    exact = study["exact"]
    require(set(exact) == set(join_evidence.REPEATS[panel]))
    clean = all(c["clean"] for segment in screens.values() for c in segment.values())
    exact_all = True
    for pair,entry in exact.items():
        expected = [i for i in interactions.EXTRA[panel] if all((i,c) in items for c in pair)]
        require([p["index"] for p in entry["pairs"]] == expected)
        ok = len(expected) == len(interactions.EXTRA[panel]) and all(p["exact"] for p in entry["pairs"])
        require(entry["all_exact"] == ok)
        exact_all &= ok
    decision = None
    if study["complete"]:
        growth = all(any(segment[c]["gains"] for segment in screens.values()) for c in "ks")
        faster = [] if view else [label for label, segment in screens.items()
                                  if segment["s"]["disturbed"]["at_least_ten_percent"]]
        decision = dict(gained_over_each_control=growth, faster_disturbed_segments=faster,
                        no_new_warning=clean, all_component_checks_exact=exact_all,
                        eligible_for_simulation_review=bool(clean and exact_all and (growth or faster)))
    return dict(batch=study["batch"], completed=n, expected=len(plan), comparisons=screens,
                next_missing=plan[n][0] if n<len(plan) else None, failures=failures,
                decision=decision, hardware_selected=False, real_time_certified=False,
                verified_frames=sum(r["frames"] for r in records), source_sha256=join_evidence.digest(study))


if __name__ == "__main__":
    from . import cool
    require(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
            and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".venv")
    args = sys.argv[1:]
    if len(args) == 1:
        if args[0] not in join_evidence.PANEL:
            group_jobs(args[0])
        cool.MODULES += ("cx.join_progress",)
        sys.argv[1:] = ["--light","cx.join_progress","report",args[0]]
        cool.main()
    else:
        action, choice = args
        require(action == "report")
        if choice in join_evidence.PANEL:
            verified = join_evidence.review(join_evidence.PANEL[choice].read_all(),choice)
            data = report(verified,choice)
        else:
            data = group_report(choice)
        print(json.dumps(data,indent=2,sort_keys=True,allow_nan=False))
