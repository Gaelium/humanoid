"""Independent paired analysis of earlier trials. Reads observations only."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
from statistics import median

import numpy as np

from scripts import compare_homes as gate

from .reference import (CHECKPOINT, FABLE, G7, HARDWARE, HEADING, RECOVERY, committed, git,
                        records, saved, sha, verify_history)
from .stats import paired


def require(ok, message):
    if not ok:
        raise ValueError(message)


def bit(x):
    if type(x) not in (bool, int, str):
        raise ValueError("Expected binary field")
    return gate.bit(str(x))


def key(r):
    return (r["task"], r["cell"], r["mode"], int(r["seed"]))


def unique(rows, key_fn=key):
    out, seen = {}, set()
    for r in rows:
        k = key_fn(r)
        require(k not in out and r["run"] and r["run"] not in seen, f"Duplicate or missing ID {k}")
        seen.add(r["run"])
        out[k] = r
    return out


def baseline(hashes):
    rows = []
    for name in gate.BLOCKS:
        filename = f"evidence/{name}.csv"
        data = git("show", CHECKPOINT + ":" + filename)
        hashes[filename] = sha(data)
        rows.extend(records(data))
    checked = gate.index(rows, baseline=True)
    require(len(checked) == 3000, "Expected all 3,000 checkpoint observations")
    require(set(Counter(k[:3] for k in checked).values()) == {25}, "Unbalanced draws")
    require(all(bit(r["valid"]) and gate.number(r["robot_overlap_mm"]) == 0 for r in rows),
            "Reference preflight needs review")
    return unique(rows)


def classify(r, preflight=False):
    """Apply the inherited gate to a *measurement*. Keep missing preflight explicit."""
    if "error" in r or r.get("planned"):
        raise ValueError("No credit calculation on errors or planning probes")
    if preflight:
        require(r.get("valid") is not None and r.get("robot_overlap_mm") is not None, "No preflight")
    fields = {k: "" if r.get(k) is None else str(r[k]) for k in gate.FIELDS}
    if not preflight:
        # Only for rechecking the published B credit with missing preflight.
        fields.update(valid="1", robot_overlap_mm="0")
    score = gate.classify(fields)
    if "credited" in r:
        require(bit(r["credited"]) == score["credited"] and r["stage"] == score["stage"],
                f"Stage mismatch at {r['run']}")
    return score


def match(base, rows, *, preflight=False):
    other = unique(rows)
    require(other.keys() == base.keys(), "Unmatched request sets")
    out = {}
    for k, r in other.items():
        a = base[k]
        require(r["room"] == a["room"], f"Scene changed at {k}")
        if "old_stage" in r:
            require(a["stage"] == r["old_stage"] and bit(a["credited"]) == bit(r["old_credited"]),
                    f"Historical checkpoint mismatch at {k}")
        score = classify(r, preflight)
        out[k] = {**r, "stage": score["stage"], "credited": score["credited"]}
    return out


def comparison(base, other):
    require(base.keys() == other.keys(), "Paired rows required")
    out = {}
    for mode in ("M", "E"):
        groups = defaultdict(list)
        for k in sorted(base):
            task, cell, m, _ = k
            if m != mode:
                continue
            for group in ("all", "task/" + task, "cell/" + cell,
                          "changed" if cell in ("room", "both") else "familiar",
                          "novel_item" if cell in ("item", "both") else "familiar_item"):
                groups[group].append(k)
        for group, keys in groups.items():
            a, b = ([bit(rows[k]["credited"]) for k in keys] for rows in (base, other))
            out[mode + "/" + group] = paired(a, b)
    return out


def historical(base, hashes):
    data, sources = [], {}
    for name in G7:
        rows = committed(name, "csv", hashes)
        manifest = committed(name, "json", hashes)
        batch, = manifest["batches"]
        require(batch["batch"] == name and manifest["attempts"] == len(rows), "Bad batch")
        digest = batch["source_sha256"]
        require(all(not bit(r["executed"]) or (gate.number(r["screen_mm"]) != 0 and
                    (not r["peak_N"] or gate.number(r["peak_N"]) != 10)) for r in rows),
                "Use full precision for rounded decisions on the boundary")
        require(all(r["source"] == digest[:12] and r["run"].startswith(name+"-") for r in rows),
                f"Unexpected source for {name}")
        sources[name] = {k: batch[k] for k in ("revision", "dirty", "source_sha256")}
        data.extend(rows)
    return match(base, data), sources


def check_saved(base, portable, folder, hashes):
    rows = [r for name in G7 for r in saved(folder, name, hashes)]
    raw = match(base, rows)
    for k, r in raw.items():
        other = portable[k]
        for f in ("source", "run", "stage", "credited", "executed", "passed"):
            require(str(r[f]) == str(other[f]), f"Saved field mismatch {k} {f}")
        for f in ("screen_mm", "peak_N"):
            value = "" if r.get(f) is None else format(gate.number(r[f]), ".3f")
            require(value == other[f], f"Rounded measurement mismatch {k} {f}")
    out = {}
    for m in ("M", "E"):
        paired_states = []
        for k, r in raw.items():
            if k[2] == m and bit(r["executed"]) and bit(base[k]["executed"]):
                x, y = r["metrics"]["initial_sha256"], base[k]["initial_state"]
                require(len(x) == len(y) == 64, "Missing initial hash")
                paired_states.append((k[0], x == y))
        out[m] = dict(jointly_executed=len(paired_states), exact=sum(ok for _, ok in paired_states),
                      mismatch_by_task=dict(Counter(t for t, ok in paired_states if not ok)))
    # G7 reused one plan for M and E. Compare times on each request only once.
    for k, r in raw.items():
        if k[2] == "M":
            delayed = raw[(k[0], k[1], "E", k[3])]
            require(r["plan_s"] == delayed["plan_s"], "Unexpected separate plan")
    out["planning"] = timing([r for r in rows if r["mode"] == "M"], "plan_s")
    out["planned_motion"] = timing([r for r in rows if r["mode"] == "M" and r["executed"]], "duration")
    out["simulation_worker"] = timing([r for r in rows if r["executed"]], "sim_s")
    return out


def timing(rows, field):
    x = np.array([gate.number(r[field]) for r in rows])
    return dict(n=len(rows), p50_s=median(x), p95_s=np.quantile(x, .95), max_s=x.max(),
                total_worker_hours=float(x.sum()/3600))


def hardware(base, folder, hashes):
    other = match(base, saved(folder, HARDWARE, hashes), preflight=True)
    require(all(r["variant"] == "flatmixed" and r["controller"] == "codex" for r in other.values()),
            "Wrong hardware or controller")
    out = {}
    for m in ("M", "E"):
        lost = [r for k, r in other.items() if k[2] == m and bit(base[k]["credited"]) and not r["credited"]]
        out[m] = dict(losses=len(lost), by_task=dict(Counter(r["task"] for r in lost)),
                      screen_witnesses=dict(Counter("/".join(r.get("screen_pair") or ("unknown",)) for r in lost)),
                      yaw_return=sum(r["screen_pair"] in ([a+"yawcase", wall] for a in "ab"
                                     for wall in ("side_return", "opposite_return")) for r in lost))
    return {"scores": comparison(base, other), "losses": out}


def heading(portable, folder, hashes):
    rows = saved(folder, HEADING, hashes)
    found = unique(rows)
    eligible = {k for k in portable if k[0] in ("spoon", "shelf", "rack", "sink", "block")
                and k[1] in ("room", "both") and k[2] == "M"}
    require(found.keys() == eligible and len(found) == 250, "Free-heading set changed")
    require(all(portable[k]["room"] == r["room"] and not bit(r["executed"]) for k, r in found.items()),
            "Unexpected change to free-heading screen")
    new = [k for k, r in found.items() if r.get("planned") and not bit(portable[k]["executed"])]
    lost = [k for k, r in found.items() if not r.get("planned") and bit(portable[k]["executed"])]
    return dict(n=len(found), old_refusals=sum(not bit(portable[k]["executed"]) for k in found),
                by_task=dict(Counter(k[0] for k in new)), new_plans=len(new), lost_plans=len(lost),
                planning=timing(rows, "plan_s"), executed=0)


KINDS = ("push_reach", "push_wait", "removed", "slick")


def recovery_score(r):
    """Score declarations consistently, independent of labels or raw motion success."""
    claim, placed, strict = (bit(r[k]) for k in ("claimed", "placed", "strict"))
    require(claim != bool(r["declared"]), "Expected a single final declaration or claim")
    require((not strict or (not r["strict_events"] and bit(r["delivered"]))) and
            r["kind"] in KINDS+("none",), "Bad recovery event log")
    label = ("completed" if placed else "silent") if claim else "declared"
    if "outcome" in r:
        require(label == r["outcome"], "Recovery label mismatch")
    if "attempts" in r:
        final = (r["attempts"] or [None])[-1]
        done = bool(final and final["completed"])
        end = final["action"] if done else None
        expected = done and (end["end_mm"] <= 25 and end["tilt_deg"] <= 12 and end["speed_m_s"] <= .05
                             and end["supported_s"] >= .25-1e-6 and end["free"])
        require(placed == expected, "Final measurement mismatch")
        require(strict == (done and not r["strict_events"]), "Strict event mismatch")
        require(bit(r["delivered"]) == (done and not final["failures"]), "Delivery mismatch")
        require(set(r["strict_events"]) ==
                set(r["monitor_events"]) | set(r["session_events"]) | set(r["task_failures"]),
                "Unknown scoring events")
    return dict(right=label == ("declared" if r["kind"] == "removed" else "completed"),
                silent=label == "silent", strict=strict, placed=placed, declared=not claim,
                delivered=bit(r["delivered"]), completed=label == "completed")


def recovery_key(r):
    p = r.get("policy_name")
    if p is None:
        p = r["source"] if r["policy"] == "open" else r["policy"]
    require(r["mode"] == "A" and r["set"] == "eval", "Wrong recovery set")
    return (r["task"], r["cell"], int(r["seed"])), r["kind"], p


def recovery_table(rows, policies):
    data = unique(rows, recovery_key)
    roots = sorted({k[0] for k in data})
    expected = {(i, kind, p) for p in policies for i in roots for kind in KINDS+("none",)}
    require(len(roots) == 28 and data.keys() == expected, "Incomplete recovery pairs")
    scores = {k: recovery_score(r) for k, r in data.items()}
    out = {}
    for group, kinds in (("disturbed", KINDS), ("undisturbed", ("none",)),
                         ("kept", tuple(k for k in KINDS if k != "removed")), ("removed", ("removed",))):
        for p in policies:
            subset = [scores[i, k, p] for i in roots for k in kinds]
            result = {metric: sum(r[metric] for r in subset) for metric in subset[0]}
            result["n"] = len(subset)
            out[group + "/" + p] = result
    # Resample matched groups of four disturbances in one request, preserving task allocation.
    if "retry" in policies:
        rng = np.random.default_rng(1)  # bootstrap only, never a scene seed
        indices = []
        for task in sorted({i[0] for i in roots}):
            idx = [j for j, i in enumerate(roots) if i[0] == task]
            require(len(idx) == 7, "Expected seven admission cases per task")
            indices.append(rng.choice(idx, (10000, len(idx))))
        bootstrap = np.column_stack(indices)
        for metric in ("right", "strict", "silent", "placed", "completed", "delivered"):
            x, y = (np.array([[int(scores[i, k, p][metric]) for k in KINDS] for i in roots])
                    for p in ("retry", "watch"))
            d = (y-x).mean(axis=1)
            stats = paired(x.ravel().tolist(), y.ravel().tolist())
            stats["cluster_delta95"] = np.quantile(d[bootstrap].mean(axis=1), [.025, .975]).tolist()
            out["watch_vs_retry/" + metric] = stats
    return out


def recovery(hashes, folder=None):
    table = committed("fxrecover07", "csv", hashes)
    meta = committed("fxrecover07", "json", hashes)
    code = meta["source_sha256"][:12]
    require(all(r["code"] == code for r in table), "Recovery source mismatch")
    out = {"published": recovery_table(table, ("watch", "stale", "watchF")),
           "watchF_reused": sum(bool(r["copied_from"]) for r in table if r["policy_name"] == "watchF")}
    if folder is None:
        return out
    rows = [r for name in RECOVERY for r in saved(folder, name, hashes)]
    published = unique(table, recovery_key)
    pairs = {}
    observed, force_count = [], 0
    for r in rows:
        require(r["code"] == code, "Different recovery code")
        i, kind, p = recovery_key(r)
        state = (r["condition"], r["room"], r["physical"]["initial_sha256"], r["assets_sha256"])
        require(state == pairs.setdefault((i, kind), state), "Disturbance or scene changed")
        scores = recovery_score(r)
        if p in ("watch", "stale", "watchF"):
            require(scores == recovery_score(published[i, kind, p]), "Published policy result differs")
        if p == "watchF":
            force_count += 1
        else:
            observed.append(r)
    require(force_count + out["watchF_reused"] == 140, "Missing force episodes")
    out["saved"] = recovery_table(observed, ("stale", "look", "retry", "watch"))
    out["matched_conditions"] = len(pairs)
    out["watchF_executed"] = force_count
    return out


def analyze(folder=None):
    verify_history()
    hashes = {}
    base = baseline(hashes)
    other, sources = historical(base, hashes)
    data = dict(batch="cxarchive01", checkpoint=CHECKPOINT, fable=FABLE, input_sha256=hashes,
                development=True, historical_sources=sources, g7=comparison(base, other),
                recovery=recovery(hashes, folder))
    if folder:
        data["historical_raw"] = check_saved(base, other, folder, hashes)
        data["hardware"] = hardware(base, folder, hashes)
        data["heading"] = heading(other, folder, hashes)
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observations", type=Path, help="Optional local Fable runs directory, read-only")
    args = parser.parse_args()
    print(json.dumps(analyze(args.observations), indent=2, sort_keys=True, allow_nan=False))
