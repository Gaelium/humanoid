"""Build public tables from sanitized summaries. No private inputs or moving refs."""
import argparse
import csv
from hashlib import sha256
from io import StringIO
from itertools import product
import json
import numpy as np

from .reference import ROOT
from .stats import paired, wilson

REPORT = ROOT / "CROSS_BRANCH_COMPARISON.md"
CSV = REPORT.with_suffix(".csv")


def archive_rows():
    data = json.loads((ROOT/"cx/results/cxarchive01.json").read_text())
    camera = json.loads((ROOT/"cxsense/audit.json").read_text())["committed"]["fxsight07"]
    for label, src, channel in (("Fable historical", data["g7"], "committed"),
                                ("C flatmixed", data["hardware"]["scores"], "local observations")):
        for group, stats in src.items():
            mode, cell = group.split("/", 1)
            yield record("G7", mode, cell, "credit", "A checkpoint", label, stats,
                         channel, "discordant proportions")
    for mode, r in camera["counts_vs_checkpoint"].items():
        yield record("G8", mode, "all", "credit", "checkpoint "+mode, "fxsight07 "+mode,
                     dict(old=r["before"], new=r["after"], n=r["n"],
                          gains=r["gains"], losses=r["losses"],
                          delta95=[v/100 for v in r["task_mix95_pp"]]), "committed", "task bootstrap")
    for name, r in data["recovery"]["saved"].items():
        if name.startswith("watch_vs_retry/"):
            yield record("recovery", "A", "disturbed", name.split("/")[1], "Fable retry control",
                         "Fable watch", dict(r, delta95=r["cluster_delta95"]),
                         "local observations", "request bootstrap within task")


def record(benchmark, mode, group, metric, baseline, variant, r, evidence, interval):
    old, new, n = r["old"], r["new"], r["n"]
    a, b = wilson(old, n), wilson(new, n)
    if new-old != r["gains"]-r["losses"]:
        raise ValueError("Discordant counts disagree")
    sign = -1 if metric in ("silent", "collision", "touched", "false_pause") else 1
    lo, hi = sorted(sign*x*100 for x in r["delta95"])
    return dict(benchmark=benchmark, mode=mode, group=group, metric=metric,
                better="higher" if sign > 0 else "lower", control=baseline, candidate=variant,
                n=n, control_count=old, candidate_count=new,
                gains=r["gains" if sign > 0 else "losses"], losses=r["losses" if sign > 0 else "gains"],
                control_lo_pct=round(100*a[0], 3), control_hi_pct=round(100*a[1], 3),
                candidate_lo_pct=round(100*b[0], 3), candidate_hi_pct=round(100*b[1], 3),
                gain_pp=round(sign*100*(new-old)/n, 3), gain_lo_pp=round(lo, 3), gain_hi_pp=round(hi, 3),
                interval=interval, evidence=evidence, split="development")


def diagnostics():
    for path in ("cxcontrol01", "cxg701_diagnostic"):
        observed = json.loads((ROOT/"cx/results"/(path+".json")).read_text())
        for contrast, pairs in observed["contrasts"].items():
            control, variant = contrast.split("->")
            for group, values in pairs.items():
                mode, group_label = group.split("/", 1)
                if group_label == "all":
                    yield record("G7 targeted", mode, "eight selected", "credit", control, variant,
                                 values, path, "discordant proportions")


def camera_pilot():
    pilot = json.loads((ROOT/"cxsense/cxview02.json").read_text())
    check = json.loads((ROOT/"cxsense/cxview02_check.json").read_text())
    if check["pilot_sha256"] != pilot["rows_sha256"]:
        raise ValueError("Different camera pilot observations")
    for source, table in (("checkpoint", check["checkpoint"]), ("frozen", pilot["paired"])):
        for name,r in table.items():
            left, right = name.split("->")
            prior = source if source == "checkpoint" else ("B" if left in ("A","S") else "Codex")
            target = "B" if right in ("A","S") else "Codex"
            yield record("G8 targeted", right, "nine selected", "credit",
                         prior+" "+left, target+" "+right,
                         dict(r, old=r["before"], new=r["after"],
                              delta95=[v/100 for v in r["task_mix95_pp"]]),
                         "cxview02", "task bootstrap")


def recovery_runs():
    name = "cxrecover01_diagnostic"
    run = json.loads((ROOT/"cx/results"/(name+".json")).read_text())
    if run["matched"] != 20 or run["panel"] != "diagnostic" or run["completed"] != 40:
        raise ValueError("Incomplete recovery diagnostic")
    for key, r in run["contrasts"].items():
        stratum, metric = key.split("/")
        yield record("recovery targeted", "A", "selected "+stratum, metric,
                     "pinned retry", "pinned watch", r, name, "discordant proportions")


def optics():
    """Audit the exported optical pairs and enumerate all 4^4 layout resamples."""
    batch = "cxangle02"
    run = json.loads((ROOT/"cxsense"/(batch+".json")).read_text())
    values, images = {m:{} for m in run["outcomes"]}, {}
    with (ROOT/"cxsense"/(batch+".csv")).open() as f:
        for r in csv.DictReader(f):
            key = r["layout"], float(r["offset_deg"])
            frame = r["seed"], r["R_sha256"]
            group = values[r["method"]]
            if (key in group or images.setdefault(key, frame) != frame
                    or r["target"] not in ("0", "1") or r["target"] > r["accepted"]):
                raise ValueError("Invalid optical trial")
            group[key] = int(r["target"])
    layouts = sorted({k[0] for k in images})
    if len(layouts) != 4 or any(sum(x == name for x, _ in images) != 12 for name in layouts):
        raise ValueError("Optical panel must contain four complete layouts")
    for m, vs in values.items():
        if set(vs) != set(images) or sum(vs.values()) != run["outcomes"][m]["targets"]:
            raise ValueError("Optical score disagreement")
    for contrast in (*run["contrasts"], "S->U"):
        left, right = contrast.split("->")
        a, b = values[left], values[right]
        delta = {key:b[key]-a[key] for key in images}
        g, l = sum(v == 1 for v in delta.values()), sum(v == -1 for v in delta.values())
        if contrast in run["contrasts"]:
            r = run["contrasts"][contrast]
            if (r["gains"], r["losses"]) != (g, l):
                raise ValueError("Optical discordance mismatch")
        changes = [sum(v for (x, _), v in delta.items() if x == name) for name in layouts]
        draws = [sum(s)/48 for s in product(changes, repeat=4)]
        stats = dict(old=sum(a.values()), new=sum(b.values()), n=48, gains=g, losses=l,
                     delta95=np.quantile(draws, [.025, .975]).tolist())
        yield record("optics", "mug", "four layouts", "target", left, right, stats,
                     batch, "exact layout bootstrap")


def temporal():
    previous = json.loads((ROOT/"cxsense/cxview05.json").read_bytes())["profiles"]
    current = json.loads((ROOT/"cxsense/cxview06.json").read_bytes())["profiles"]
    stationary = {"nominal","drift","dusk","glare","glass","vibration","still_zero","still_half"}
    if set(previous)!=set(current) or len(previous)!=18 or not stationary<=previous.keys():
        raise ValueError("Motion profile mismatch")
    for profile in sorted(previous):
        metric = "false_pause" if profile in stationary else "motion_detection"
        earlier = previous[profile]["motion"]
        for source, control, method, r in (
                ("cxview05","original","short",earlier),
                ("cxview06","short","long",current[profile]["vs_short"]["long"]),
                ("cxview06","short","both",current[profile]["vs_short"]["both"])):
            if (source=="cxview06" and (earlier["after"]!=r["before"] or earlier["n"]!=r["n"])):
                raise ValueError("Motion denominator changed")
            yield record("Motion veto","depth",profile,metric,control,method,
                         dict(r,old=r["before"],new=r["after"],
                              delta95=[v/100 for v in r["task_mix95_pp"]]),source,"task bootstrap")


def placement():
    """Check the overlapping pilot separately from any later full panel."""
    from .forward import paired_scores, selected, GROUPS
    for split, count in (("diagnostic", 6),):
        name = "cxcase02_" + split
        run = json.loads((ROOT/"cx/results"/(name+".json")).read_bytes())
        pairs = run["rows"]
        if (run["panel"] != split or run["matched"] != count or run["completed"] != 2*count
                or run["exact_C"]["n"] != count or run["exact_C"]["changed"]
                or len(pairs) != count or {r["seed"] for r in pairs} != set(selected()[:count])):
            raise ValueError("Incomplete or changed placement control")
        for key in ("all", *GROUPS):
            subset = [r for r in pairs if key == "all" or r["group"] == key]
            scores = paired_scores(subset)
            if scores != run["comparisons"][key]:
                raise ValueError("Placement scores disagree with paired observations")
            for metric, stats in scores.items():
                yield record("G7 placement", "E", split+" "+key, metric, "C flatmixed",
                             "J forward", stats, name, "discordant proportions")


def room_motion():
    """Count a scene exactly once per method. Public furniture and articles are development data."""
    for split,n in (("diagnostic",4),("full",60)):
        name = "cxrooms02_"+split
        path = ROOT/"cx/results"/(name+".json")
        if split=="full" and not path.exists():
            continue
        payload = json.loads(path.read_bytes())
        observations = payload["observations"]
        if (payload["panel"]!=split or payload["matched"]!=n or payload["completed"]!=n*5
                or len(observations)!=n*5 or payload["human_interventions"]
                or set(payload["methods"])!=set("ABCDJ") or payload["workers"]!=[1]):
            raise ValueError("Incomplete public motion replay")
        methods = {tag:{} for tag in "ABCDJ"}
        for r in observations:
            votes = methods[r["method"]]
            key = (r["task"],r["cell"],r["layout"],r["public_block"])
            if key in votes:
                raise ValueError("Duplicated public request")
            ok = int(r["stage"]=="complete")
            votes[key] = {"credit":ok,"no_touch":int(ok and not r["contact"])}
        keys = sorted(methods["A"])
        if len(keys)!=n or any(sorted(d)!=keys for d in methods.values()):
            raise ValueError("Missing or mismatched public requests")
        for contrast in ("AB","AC","BD","CD","CJ","AJ"):
            left,right = contrast
            table = payload["contrasts"][left+"->"+right]
            expected = {"all"} if split=="diagnostic" else {"all","same","item","room","both"}
            if set(table)!=expected:
                raise ValueError("Missing room contrast")
            for group,scores in table.items():
                selected = [k for k in keys if group=="all" or k[1]==group]
                for metric,key in (("credit","paired"),("no_touch","no_touch")):
                    stats = paired(*[[methods[tag][k][metric] for k in selected] for tag in contrast])
                    if stats!=scores[key]:
                        raise ValueError("Public credit disagrees with observed stages or interference")
                    yield record("Public rooms","E",split+" "+group,metric,left,right,stats,name,
                                 "discordant proportions")


def joined_mug():
    """Fixed first triplet. Do not add this subset to later complete panels."""
    source = "cxjoin01_table"
    study = json.loads((ROOT/"cx/results"/(source+".json")).read_bytes())
    if study["n"]!=3 or study["complete"] or study["batch"]!="cxjoin01":
        raise ValueError("Expected the partial table comparison")
    cases = {r["code"]:r for r in study["rows"]}
    if (set(cases)!={"k","s","i"} or any(r["index"]!=0 or r["case"]!=["table",-90]
            or r["binding"]!=cases["i"]["binding"] or r["values"]["image"]!=cases["i"]["values"]["image"]
            or r["human_interventions"]!=0 for r in cases.values())):
        raise ValueError("Different camera conditions")
    for key,name in (("k","checkpoint sidescan"),("s","frozen Fable S")):
        d = study["effects"][key+"i"]
        before,after = (cases[c]["values"]["strict"] for c in (key,"i"))
        if d["keys"]!=[0] or (d["strict"]["n"],d["strict"]["old"],d["strict"]["new"])!=(1,before,after):
            raise ValueError("Mismatched camera result")
        yield record("G8 integrated","S","first table -90 only","strict",name,"Codex U + V",
                     d["strict"],source,"discordant proportions")


def joined_panel(study):
    """Complete matched panels only. A subset is never added to the parent denominator."""
    batch = study["batch"]
    view = batch=="cxjoin01"
    expected = 36 if view else 55
    if (batch not in ("cxjoin01","cxjoin02") or not study["complete"] or study["human_interventions"]
            or not study["completed"]==study["expected"]==len(study["rows"])==expected):
        raise ValueError("Incomplete integrated comparison")
    name = batch+"_integrated"
    groups = ({"layouts":range(8),"components":range(4)} if view else
              {"nominal":range(9),"side":range(9,13),"components":(0,1,9,10)})
    want = {(i,c) for i in range(8 if view else 13) for c in
            (("ksiumf" if view else "ksivrmf") if i in groups["components"] else "ksi")}
    data = {(r["index"],r["code"]):r for r in study["rows"]}
    if set(data)!=want or set(study["contrasts"])!=set(groups):
        raise ValueError("Missing or duplicate integrated result")
    controls = {"k":"checkpoint", "s":"frozen Fable", "m":"integrated flatmixed",
                "f":"integrated forward", "i":"Codex U + V" if view else "Codex pre-motion + V",
                "u":"Codex U", "v":"Fable watch + V", "r":"Fable watch + pre-motion"}
    for group,indices in groups.items():
        entries = study["contrasts"][group]
        pairs = ({"su","ui","im","mf"} if view else {"sv","ri","sr","vi","im","mf"})
        if set(entries)!=(pairs if group=="components" else {"ki","si","ks"}):
            raise ValueError("Incomplete integrated contrasts")
        for pair,info in sorted(entries.items()):
            if not info["complete"] or info["indices"]!=list(indices):
                raise ValueError("Wrong integrated cases")
            left,right = pair
            for j in indices:
                a,b = (data[j,c] for c in pair)
                if (a["case"]!=b["case"] or (info["matches"][str(j)]["same_body"] and
                        any(a[k]!=b[k] for k in ("machine_sha256","image_sha256")))):
                    raise ValueError("Unmatched integrated observation")
            for metric,column in (("strict","strict"), ("touched","contact"),
                                  ("credit" if view else "original_gate","credit" if view else "raw")):
                stats = paired(*[[data[i,c]["outcome"][column] for i in indices] for c in pair])
                if column in ("strict","contact") and info[column]!=stats:
                    raise ValueError("Integrated paired scores disagree")
                interval = "discordant proportions"
                if metric=="strict" and view:
                    stats["delta95"] = info["layout95"]
                    interval = "paired layout enumeration"
                yield record("G8 integrated" if view else "G9 integrated","S" if view else "A",
                             "full "+group,metric,controls[left],controls[right],stats,name,interval)


def rows():
    yield from archive_rows()
    yield from camera_pilot()
    yield from diagnostics()
    yield from recovery_runs()
    yield from optics()
    yield from temporal()
    yield from placement()
    yield from room_motion()
    yield from joined_mug()
    # These panels are complete. A missing file must not quietly remove a comparison.
    for batch in ("cxjoin01","cxjoin02"):
        path = ROOT/"cx/results"
        study = json.loads((path/(batch+"_integrated.json")).read_bytes())
        check = json.loads((path/(batch+"_outcomes.json")).read_bytes())
        canonical = json.dumps(study,sort_keys=True,allow_nan=False,separators=(",",":")).encode()
        if (study["batch"]!=batch or check["batch"]!=batch or check["completed"]!=study["completed"]
                or check["source_sha256"]!=sha256(canonical).hexdigest()):
            raise ValueError("Integrated panel and independent outcomes disagree")
        yield from joined_panel(study)


def generate():
    data = list(rows())
    csvtext = StringIO()
    w = csv.DictWriter(csvtext, fieldnames=list(data[0]), lineterminator="\n")
    w.writeheader()
    w.writerows(data)
    lines = [
        "| Panel | Control | Candidate | Gains | Losses | Net improvement in points [95%] |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for r in data:
        group = r["group"]
        if group not in ("all", "changed", "familiar", "novel_item", "disturbed"):
            continue
        if r["benchmark"] == "G7" and r["mode"] == "M" and group != "all":
            continue
        if r["benchmark"] == "G7":
            title = f"G7 {r['mode']} · {r['candidate']} · {group.replace('novel_item', 'changed item')}"
        elif r["benchmark"] == "G8":
            title = "G8 " + r["mode"] + " · fxsight07"
        else:
            title = "Recovery · " + r["metric"]
        lines.append(f"| {title} | {r['control_count']}/{r['n']} | {r['candidate_count']}/{r['n']} "
                     f"| {r['gains']} | {r['losses']} | {r['gain_pp']:+.1f} "
                     f"[{r['gain_lo_pp']:+.1f}, {r['gain_hi_pp']:+.1f}] |")
    return csvtext.getvalue(), "\n".join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--write", action="store_true", help="Replace the generated rows in the Phase 2 files")
    args = p.parse_args()
    csvtext, body = generate()
    old = REPORT.read_text()
    before, rest = old.split("<!-- cx:paired -->")
    _, after = rest.split("<!-- /cx:paired -->")
    new = before + "<!-- cx:paired -->\n" + body + "\n<!-- /cx:paired -->" + after
    if args.write:
        REPORT.write_text(new)
        CSV.write_text(csvtext)
    elif old != new or CSV.read_text() != csvtext:
        raise SystemExit("Stale table. Review input changes and regenerate using --write.")
    print(f"Matched {len(list(rows()))} development comparison rows")


if __name__ == "__main__":
    main()
