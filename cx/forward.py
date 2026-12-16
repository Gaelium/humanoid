"""cxcase02. A single fixed housing translation on frozen flatmixed."""
from collections import Counter
from contextlib import contextmanager
import json
from unittest.mock import patch

from . import archive
from .panel import Job
from .reference import HARDWARE, ROOT, saved, sha
from .stats import paired

SOURCE = ROOT/"cx/results/cxcase01_full.json"
GROUPS = {"witness":35,"other":14,"gain":86}
NAME = "cxforward"


def relocate(doc):
    """The inherited post-build edit must already have constructed the original C."""
    for side in "ab":
        box, = doc.findall(".//geom[@name='"+side+"yawcase']")
        if (list(map(float,box.get("pos").split())) != [-.057,0.,.084] or
                list(map(float,box.get("size").split())) != [.047,.05,.039]):
            raise ValueError("Unexpected housing geometry")
        box.set("pos",".110 0 .084")


@contextmanager
def installed():
    """Local, process-scoped editing. No mutation to either repository's Fable files."""
    from fable import hardware
    if NAME in hardware.VARIANTS:
        raise ValueError("Hardware name collision")
    with patch.dict(hardware.VARIANTS,{NAME:(*hardware.VARIANTS["flatmixed"],relocate)}):
        yield


def select(panel):
    if (panel["batch"]!="cxcase01" or panel["phase"]!="full"
            or not panel["verified"] or not panel["advance"]
            or panel["positions"]["C"] != [-57.,84.] or panel["positions"]["forward"] != [110.,84.]):
        raise ValueError("A successful complete screen is required")
    rows = panel["rows"]
    if (len({r["seed"] for r in rows})!=135 or Counter(r["group"] for r in rows)!=GROUPS or
            any(not r["executed"] or r["n"]!=2*r["samples"]*len(r["walls"]) for r in rows)):
        raise ValueError("Unmatched panel")
    witness = [r["gaps_mm"] for r in rows if r["group"]=="witness"]
    gains = [r["gaps_mm"] for r in rows if r["group"]=="gain" and r["n"]]
    if (not all(w["C"]<0. for w in witness) or sum(w["forward"]>=4. for w in witness)<18 or
            sum(g["forward"]<4.<=g["C"] for g in gains)>2):
        raise ValueError("Screen does not meet advancement thresholds")
    buckets = [sorted(r["seed"] for r in rows if r["group"]==k) for k in GROUPS]
    # The first two from each outcome group are diagnostic, never new holdouts.
    return [s for i in range(max(GROUPS.values())) for ids in buckets for s in ids[i:i+1]]


def selected():
    return select(json.loads(SOURCE.read_bytes()))


def schedule(cases, seeds):
    by_seed = {r["seed"]:r for r in cases}
    if len(by_seed)!=1500 or len(set(seeds))!=len(seeds) or set(seeds)-by_seed.keys():
        raise ValueError("Unrecognized request")
    jobs = [Job(by_seed[s],tag,("E",)) for i,s in enumerate(seeds) for tag in ("CJ" if i%2==0 else "JC")]
    return jobs,12


def indicators(row):
    ok = bool(row["credited"])
    contact = bool(row.get("metrics",{}).get("interference"))
    return dict(credit=ok, no_touch=ok and not contact, clearance=ok and not contact and row["screen_mm"]>=4.,
                collision="collision" in row["events"], touched=contact, ran=bool(row["executed"]))


def paired_scores(rows):
    if not rows or len({row["seed"] for row in rows}) != len(rows):
        raise ValueError("Incomplete or duplicate placement pairs")
    return {k:paired([v["C"][k] for v in rows],[v["J"][k] for v in rows]) for k in rows[0]["C"]}


def compare(groups, local, hashes, diagnostic):
    from .evaluate import agreement, g7_measurements, sensitivity
    panel = json.loads(SOURCE.read_bytes())
    hashes["cxcase01"] = sha(SOURCE.read_bytes())
    rows = {r["seed"]:r for r in panel["rows"]}
    seeds = select(panel)
    if diagnostic:
        seeds = seeds[:6]
    old = archive.baseline(hashes)
    ref = archive.match(old,saved(local,HARDWARE,hashes),preflight=True) if local else None
    sets, stats = {}, {}
    for name in ("C","J"):
        ids = {archive.key(r) for r in groups[name]}
        if {k[3] for k in ids}!=set(seeds) or len(ids)!=len(seeds):
            raise ValueError("Selection mismatch")
        sets[name] = archive.match({k:old[k] for k in ids},groups[name],preflight=True)
        data = list(sets[name].values())
        stats[name] = dict(**sensitivity(data), controller_wall=archive.timing(data,"elapsed_control_s"))
    if sets["C"].keys()!=sets["J"].keys():
        raise ValueError("Different placements used different scenes")
    exact = agreement(ref,sets["C"],g7_measurements) if ref else None
    pairs = []
    for k,c in sorted(sets["C"].items()):
        j = sets["J"][k]
        prior = rows[k[3]]
        group = prior["group"]
        if (j["reset_sha256"]!=c["reset_sha256"] or j["room"]!=c["room"]
                or c["preflight_assets"]==j["preflight_assets"] or prior["task"]!=k[0]
                or not c["executed"] or abs(c["screen_mm"]-prior["legacy_mm"])>1.e-7
                or c["credited"]!=(group=="gain") or archive.bit(old[k]["credited"])==c["credited"]):
            raise ValueError(f"Control or preflight mismatch on {k}")
        pairs.append(dict(seed=k[3],task=k[0],cell=k[1],group=group,
                          C=indicators(c),J=indicators(j),same_path=c.get("path_sha256")==j.get("path_sha256"),
                          stages=[c["stage"],j["stage"]], screens=[c["screen_mm"],j["screen_mm"]],
                          screen_pairs=[c["screen_pair"],j["screen_pair"]],
                          contacts=[v["metrics"].get("interference") for v in (c,j)],
                          events=[c["events"],j["events"]]))
    tables = {g:paired_scores([r for r in pairs if g=="all" or r["group"]==g]) for g in ("all",*GROUPS)}
    tasks = {t:paired_scores([r for r in pairs if r["task"]==t])["credit"] for t in sorted({r["task"] for r in pairs})}
    changes = {k:dict(gains=[r["seed"] for r in pairs if r["J"][k] and not r["C"][k]],
                      losses=[r["seed"] for r in pairs if r["C"][k] and not r["J"][k]]) for k in pairs[0]["C"]}
    further = bool(not diagnostic and exact is not None and not exact["changed"]
                   and tables["witness"]["credit"]["gains"]>=18 and tables["gain"]["credit"]["losses"]<=2
                   and tables["all"]["no_touch"]["new"]>tables["all"]["no_touch"]["old"]
                   and not changes["collision"]["gains"])
    return dict(methods=stats,exact_C=exact,matched=len(pairs),comparisons=tables,tasks=tasks,
                changes=changes,consider_larger_screen=further,rows=pairs)
