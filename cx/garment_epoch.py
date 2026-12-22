"""Read legacy overlap and isolated cxcloth15 attempts on their own clocks."""
from datetime import datetime
import json
import re
import sys

from . import cuff_lift, cuff_reach, garment_read as legacy
from .co_report import activity, parse, read
from .co_run import JOBS, ROOT, require, sha
from .garment_load import FOLDER, table
from .restart_audit import fingerprint
from cxcloth.run_records import reconcile


def load(p):
    return json.loads(read(p))


APERTURES = ("openlong","openshort")
SURFACES = ("fricshort","softshort","wrapshort","friclong")
GRIP_ONLY = "combinedlong"
PAIR_CELLS = (*cuff_reach.PARENTS,*APERTURES,*SURFACES,GRIP_ONLY)
PAIR_ORDER = tuple(cuff_reach.ORDER)+tuple((s,k) for group in (APERTURES,SURFACES)
                                            for s in ("grip","full") for k in group)
REGISTERED = PAIR_ORDER+(("grip",GRIP_ONLY),)


def pair_for(cell):
    """Use the registered namespace for each pattern, command and restart chain."""
    if cell in cuff_reach.PARENTS:
        return cuff_reach
    if cell == GRIP_ONLY:
        from . import cuff_combined as pair
        expected = (GRIP_ONLY,)
    elif cell in APERTURES:
        from . import cuff_opening as pair
        expected = APERTURES
    else:
        from . import cuff_face as pair
        expected = SURFACES
    require(cell in expected and tuple(pair.PARENTS) == expected
            and tuple(pair.ORDER) == tuple(q for q in REGISTERED if q[1] in expected))
    return pair


def directory(cell,base=None):
    if cell in PAIR_CELLS:
        return pair_for(cell).BASE/cell
    if cell == cuff_lift.CELL:
        return cuff_lift.PATH
    require(cell in table.ORDER)
    return (FOLDER if base is None else base)/cell


def reach_admit(name,stage,reviews):
    """Require all original admissions and the exact seal of every extra start."""
    from . import garment_load
    pair = pair_for(name)
    if name == GRIP_ONLY:
        require(stage == "grip" and not reviews, "Only one combined Long acquisition is registered")
    require((stage,name) in pair.ORDER and sha(read(ROOT/"cx/results/cxdual01_weave.json")) == garment_load.PAIR)
    proof,original = load(pair.SETUP),load(pair.DATA/"cxcloth15_setup.json")
    pair.validate(proof,original)
    require(read(pair.SETUP) == read(pair.DATA/(pair.BATCH+"_setup.json")))
    position = pair.ORDER.index((stage,name))
    prior = {}
    for i,(part,cell) in enumerate(pair.ORDER):
        path = directory(cell)
        require(path.resolve() == path and path.is_dir() and
                not any((path/p).exists() for p in ("failed.json","profile.json")))
        reg = load(path/"registration.json")["registration"]
        require(reg["source"] == proof["source"] and reg["cell"] == proof["records"][cell])
        end = path/(part+".json")
        headers = {p.name:sha(read(p)) for p in path.glob("*.start.json") if load(p)["through"] == part}
        if i < position:
            label = pair.BATCH+"_"+cell+"_"+part
            raw = read(end)
            require(raw == read(pair.DATA/(label+".json")))
            attempts = load(pair.DATA/(label+"_jobs.json"))
            view = load(pair.DATA/(label+"_audit.json"))
            require(len(attempts) == len(headers) > 0 and
                    {r["run"]+".start.json":r["start_sha256"] for r in attempts} == headers
                    and all(r["schedule"]["registration"] == "cxthermal22" for r in attempts))
            prior[label] = pair.check(cell,part,raw,view,attempts,original)["sha256"]
        else:
            reviewed = reviews if i == position else []
            require(not end.exists() and len(headers) == len(reviewed)
                    and all((v["stage"],v["cell"]) == (part,cell) and v["resume"] and
                            not v["qualified"] for v in reviewed)
                    and {v["run"]+".start.json":v["header_sha256"] for v in reviewed} == headers)
    path = directory(name)
    entry = dict(setup=sha(read(pair.SETUP)),registration=sha(read(path/"registration.json")),prior=prior)
    count = 49 if stage == "full" else 0
    if reviews:
        prefix = reviews[-1]["prefix"]
        require(prefix["cell"] == name and table.END[stage] > prefix["exchanges"] > (9682 if count else 0))
        count = prefix["blocks"]
        entry.update(prefix=prefix,stops=[r["stopped_sha256"] for r in reviews])
    require(sorted(p.name for p in path.glob("block-*.npz")) == [f"block-{j:04d}.npz" for j in range(count)])
    return entry


def verify_chain(*, at_restart=False, cell="long0"):
    """Recompute numerical links, not only compressed-file hashes. No CUDA context."""
    from cxcloth.coupled_log import read_block, boundary
    from cxcloth.coupled_setup import ACTIVATE, fingerprint as root_digest
    reach = cell in PAIR_CELLS
    require((cell in table.ORDER or reach) and (not at_restart or cell == "long0"))
    path = directory(cell)
    old = load(ROOT/"cx/results/cxthermal21_stop.json")["long0"]
    saved = old["prefix"]
    require(saved == load(ROOT/".local/review/cxdual02-long0-prefix-c.json"))
    registration = load(path/"registration.json")["registration"]
    root = root_digest(registration)
    setup = load(ROOT/"cxcloth/results/cxcloth15_setup.json")
    if reach:
        pair = pair_for(cell)
        new = load(pair.SETUP)
        pair.validate(new,setup)
        require(new == load(pair.DATA/(pair.BATCH+"_setup.json")))
        setup = new
    require(registration["cell"] == setup["records"][cell] and registration["source"] == setup["source"]
            and registration["cell"]["cell"] == cell and (cell != "long0" or root == saved["root"]))
    if at_restart:
        require(not any((path/name).exists() for name in ("grip.json", "full.json", "failed.json")))
    previous, begin = root, ACTIVATE
    hashes = {}
    paths = sorted(path.glob("block-*.npz"))
    minimum = (1 if reach and not (path/"grip.json").exists() else 49)
    require(len(paths) >= (saved["blocks"] if cell == "long0" else minimum)
            and (not at_restart or len(paths) == saved["blocks"]))
    for i, file in enumerate(paths):
        require(file.name == f"block-{i:04d}.npz", "Non-contiguous cloth prefix")
        end = boundary(begin)
        require(end > begin)
        meta, _, previous = read_block(file, previous, begin, end)
        require(meta["margin_mm"] > 0.)
        begin = end
        hashes[f"{i:04d}"] = sha(read(file))
        if cell == "long0" and i+1 == saved["blocks"]:
            require(fingerprint(hashes) == old["blocks_sha256"] and previous == saved["chain"]
                    and begin == saved["rewind"] == 41801 and begin-ACTIVATE == saved["exchanges"],
                    "The interrupted long0 prefix differs")
        if i+1 == 49 and (path/"grip.json").exists():
            require(previous == load(path/"grip.json")["progress"]["chain_sha256"] and
                    begin-ACTIVATE == table.END["grip"])
    return dict(blocks=len(paths), exchanges=begin-ACTIVATE, rewind=begin, cell=cell,
                chain=previous, root=root)


def isolated(cell, stage, text, headers, read_csv, *, reviewing=None):
    """An isolated guard has no primary duty or native exposure to reconstruct."""
    label = f"cloth-garment-{cell}-{stage}"
    (job, name), = re.findall(r"^Preflight ("+label+r"(?:-resume)?) ([a-z0-9-]+\.csv) ", text, re.M)
    require(re.fullmatch(job+r"-[a-f0-9]{32}\.csv", name), "Wrong device transcript")
    raw = read_csv(name)
    receipt, = re.findall(r"^Device measurements (.+)$", text, re.M)
    data = json.loads(receipt)
    start, end = reconcile(raw, data)
    a, b = [datetime.fromisoformat(x).timestamp() for x in (start, end)]
    (h, sig), = [(r, s) for r, s in headers if a <= datetime.fromisoformat(r["utc"]).timestamp() <= b]
    restored, = re.findall(r"^"+cell+r" replay (\d+) active ticks, stop before "+
                           str(legacy.START+table.END[stage])+"$", text, re.M)
    require(h["through"] == stage and h["resume"] == job.endswith("-resume")
            and h["max_blocks"] is None and data["light"] and data["paced"]
            and "Verified worker wait policy {'policy': 'block'" in text,
            "Unexpected job, numerical mode or wait policy")
    # A failed isolation run needs review. Never strip the final event to make
    # it pass, and never project the old public-a duty onto a new clock.
    interruption = {}
    if data["exit"] == 0:
        rows = parse(raw)
    else:
        from . import garment_stop
        path = garment_stop.folder(name)
        proof = (reviewing if reviewing and reviewing["folder"] == path.name else garment_stop.receipt(path))
        require(proof["guard_sha256"] == sha(raw) and proof["log_sha256"] == sha(text.encode())
                and proof["header_sha256"] == sig and proof["restored"] == int(restored))
        rows = garment_stop.abort_rows(raw,data,key=path.name)
        if path.name == garment_stop.TRAVEL:
            garment_stop.check_travel_receipt(proof)
        interruption = dict(stop="owner travel pause" if path.name == garment_stop.TRAVEL else "package cutoff",
                            stopped_sha256=proof["stopped_sha256"],
                            saved=proof["prefix"]["exchanges"])
    require(all(r["core_guard"] < 76 and not r["hold"] for r in rows))
    require(data["observed_worker_samples"] == sum(r["worker"] > 0 for r in rows))
    require(data["peak_activity_pct"] > 0 and rows[0]["s"] <= 1.
            and 0 <= data["elapsed_s"]-rows[-1]["s"] <= 1.)
    duty = activity(rows, a, b)
    require(duty["allocated_s"] > 0 and duty["unsuspended_s"] > 0)
    schedule = dict(registration="cxthermal22", mode="isolated", ratio=7., native=None,
                    begin_utc=start, end_utc=end, guard=name, log_sha256=sha(text.encode()),
                    peak_worker_C=max(r["core_worker"] for r in rows),
                    qualified=False, **interruption, **duty)
    if "Adaptive wall admission" in text or "Fixed wall admission" in text:
        from . import garment_stop, isolated_device
        (kind, token), = re.findall(r"^(Adaptive|Fixed) wall admission (\S+)$",text,re.M)
        path = garment_stop.folder(name)
        meta = load(path/"start.json")
        require(stage == meta["stage"] == "full" and cell == meta["cell"] and meta["guard"] == name and
                isolated_device.registration(meta) == token and (kind == "Fixed") == ("fixed7" in meta["pacing"]))
        windows = {p.name:sha(read(p)) for p in sorted(path.glob("window-*.json"))}
        policy = "fixed7" if kind == "Fixed" else "garment_rule.Recovery"
        schedule["wall"] = dict(policy=policy,initial=7.,cpu_rest_ratio=7.,
                                approval=meta["pacing"],windows=len(windows),windows_sha256=fingerprint(windows))
    return dict(cell=cell, stage=stage, run=h["run"], utc=h["utc"], restored=int(restored),
                start_sha256=sig, guard_sha256=sha(raw), device=data, schedule=schedule)


def merge(trials, headers, cell, stage):
    """One header per attempt, with no dropped stops, duplicate guards or rewinds."""
    if (stage,cell) in REGISTERED:
        if cell == GRIP_ONLY:
            require(len(trials) == 1 and trials[0]["device"]["exit"] == 0)
        for r in trials:
            s = r["schedule"]
            require(s["registration"] == "cxthermal22" and s["mode"] == "isolated" and
                    s["native"] is None and ("wall" in s) == (stage == "full"))
            if r["device"]["exit"] != 0:
                if s.get("stop") == "owner travel pause":
                    from . import garment_stop
                    event = garment_stop.travel_record()
                    require((cell,stage) == ("friclong","full") and r["run"] == event["worker_run"]
                            and r["restored"] == table.END["grip"] and s["saved"] == event["exchanges"]
                            and s["stopped_sha256"] == event["stop_sha256"] and s["qualified"] is False
                            and garment_stop.folder(s["guard"]).name == garment_stop.TRAVEL)
                else:
                    require(s.get("stop") == "package cutoff")
                require(r["device"]["exit"] == -9 and
                        re.fullmatch("[a-f0-9]{64}",s["stopped_sha256"]) and
                        r["restored"] < s["saved"] < table.END[stage] and (s["saved"]-82)%200 == 0)
    else:
        require((cell in table.ORDER and stage in table.END) or
                (cell == cuff_lift.CELL and stage == "full" and len(trials) == 1 and
                 trials[0]["device"]["exit"] == 0 and "wall" in trials[0]["schedule"]))
    ordered = sorted(trials, key=lambda r: r["utc"])
    expected = {(h["run"], h["utc"], sig) for h, sig in headers}
    require(len(ordered) == len(headers) == len(expected) > 0 and
            {(r["run"], r["utc"], r["start_sha256"]) for r in ordered} == expected and
            len({r["run"] for r in ordered}) == len({r["guard_sha256"] for r in ordered}) == len(ordered),
            "Missing or duplicate guard/header")
    count = 0 if stage == "grip" else table.END["grip"]
    terminal, last_end = False, None
    for i, r in enumerate(ordered):
        a, b = (datetime.fromisoformat(r["schedule"][k]).timestamp() for k in ("begin_utc", "end_utc"))
        require(r["cell"] == cell and r["stage"] == stage and not terminal and
                a <= datetime.fromisoformat(r["utc"]).timestamp() <= b and
                a < b and (last_end is None or last_end < a), "Overlapping or terminal attempt")
        n = r["restored"]
        if i and "saved" in ordered[i-1]["schedule"]:
            require(n == ordered[i-1]["schedule"]["saved"], "Changed verified continuation boundary")
        require((n == count if i == 0 else n >= count) and
                0 <= n < table.END[stage] and (n == 0 or (n-82)%200 == 0), "Invalid rewind")
        count, last_end, terminal = n, b, r["device"]["exit"] == 0
    if (cell, stage) == ("long0", "grip"):
        old = load(ROOT/".local/review/cxdual02_long0_grip_jobs-c.json")
        require(len(old) == 3 and ordered[:3] == old and (len(ordered) == 3 or ordered[3]["restored"] == 4282),
                "Missing or changed interruption")
    return ordered


def jobs(cell, stage, *, reviewing=None):
    require((cell in table.ORDER and stage in table.END) or (cell == cuff_lift.CELL and stage == "full")
            or (stage,cell) in REGISTERED)
    headers = []
    for p in directory(cell).glob("*.start.json"):
        raw = read(p)
        h = json.loads(raw)
        if h["through"] == stage:
            require(p.name == h["run"]+".start.json")
            headers.append((h, sha(raw)))
    trials = []
    if cell in table.ORDER:
        prefix = legacy.key("run", stage, cell, stage == "full").removesuffix("r")
        trials = [legacy.attempt(f, cell, stage, headers) for f in (JOBS/"cxdual01").glob(prefix+"*")]
    for p in (ROOT/".local/cx01/jobs").glob(f"gpu-cloth-garment-{cell}-{stage}-*.log"):
        from . import garment_stop
        if p.name == garment_stop.EMPTY_LOG:
            review = garment_stop.no_journal(garment_stop.run.BASE/garment_stop.EMPTY)
            require((cell,stage) == ("reachlong","grip") and sha(read(p)) == review["log_sha256"])
            continue  # Exactly one sealed zero-step event, retained separately from journal attempts.
        trials.append(isolated(cell, stage, read(p).decode(), headers, lambda n: read(JOBS/"device"/n),
                               reviewing=reviewing))
    ordered = merge(trials, headers, cell, stage)
    result = directory(cell)/(stage+".json")
    require(result.exists() == (ordered[-1]["device"]["exit"] == 0), "Unexpected stage result")
    if result.exists():
        report = load(result)
        table.work(ordered, cell, stage, report)
        require(report["run"] == ordered[-1]["run"] and all(h["root_sha256"] == report["root_sha256"]
                                                             for h, _ in headers))
    return ordered


def reviewed_prefix():
    """Seal the CPU readback only after rechecking each earlier interruption."""
    from .feed import save
    from .thermal_epoch import BASE
    prefix = verify_chain(at_restart=True)
    trials = jobs("long0", "grip")
    require(len(trials) == 3 and all(t["device"]["exit"] != 0 for t in trials))
    path = BASE/"long0-prefix.json"
    require(path.resolve() == path and BASE.is_dir())
    if path.exists():
        require(load(path) == prefix)
    else:
        save(path, prefix)
    return prefix


if __name__ == "__main__":
    args = sys.argv[1:]
    if args == ["prefix"]:
        result = reviewed_prefix()
    else:
        cell, stage = args
        result = jobs(cell, stage)
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))
