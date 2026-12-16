"""Paired, public development requests on new geometry. No final split input."""
from collections import Counter
from contextlib import contextmanager
from copy import deepcopy
from unittest.mock import patch

import numpy as np

from cxbench import homes
from robot import home_domain, home_layout
from scripts.transfer_set import inputs
from .archive import bit, classify, require, timing
from .panel import Job
from .stats import paired

METHODS = "ABCDJ"
FIRST = ("cup","drawer","sink","scrubber")
FAMILIES = (*FIRST,*(t for t in home_layout.FULL if t not in FIRST))
DIAGNOSTIC = len(METHODS)*len(FIRST)


class Request(Job):
    @property
    def key(self):
        # All four cells intentionally share an observation noise seed.
        return f"{self.variant}-{self.case['seed']}-{self.case['cell']}"


def fixture(c):
    r = homes.case(c["task"],home_layout.FULL.index(c["task"])%4,c["cell"])
    if (c["seed"]!=r["seed"] or c["cohort"]!=homes.VERSION or c["block"]!=f"cxhome{r['block']}"
            or c["camera_mount"]!="right"):
        raise ValueError("Wrong public request")
    return r


def schedule():
    original = inputs(0)
    options = {r["task"]:dict(original["common"],**r) for r in original["cases"] if r["cell"]=="same"}
    jobs = []
    # Start with the four diagnostic tasks in each of four different cells.
    for wave in range(4):
        for i,task in enumerate(FAMILIES):
            family = home_layout.FULL.index(task)
            cell = homes.CELLS[(wave+i)%4]
            rec = homes.case(task,family%4,cell)
            c = dict(options[task],seed=rec["seed"],cohort=homes.VERSION,cell=cell,
                     block=f"cxhome{family%4}",index=4*family+homes.CELLS.index(cell),camera_mount="right")
            shift = (i+wave)%len(METHODS)
            for variant in METHODS[shift:]+METHODS[:shift]:
                jobs.append(Request(c,variant,("E",)))
    if len(set(j.key for j in jobs))!=300:
        raise ValueError("Duplicate development request or incomplete design")
    return jobs, DIAGNOSTIC


@contextmanager
def installed(c):
    """Expose exactly one public scene. Keep each controller's normal call sites."""
    rec = fixture(c)
    def condition(request):
        if any(request[k]!=c[k] for k in ("seed","cell","task","cohort")):
            raise ValueError("Unregistered request under scene substitution")
        return deepcopy(rec["scene"])
    with patch.object(home_domain,"conditions",condition):
        yield rec


def trial(job, batch):
    from . import dynamics, forward
    if job.variant not in METHODS or job.modes!=("E",) or batch!="cxrooms02":
        raise ValueError("Wrong development panel")
    with installed(job.case) as rec, forward.installed():
        row, = dynamics.g7_trial(job,batch)
    if row["room"]!=rec["scene_sha256"]:
        raise ValueError("Different executed scene")
    row.update(public_block=rec["block"],scene_hash=rec["scene_sha256"],layout=rec["scene"]["layout"])
    return [row]


def unit(row):
    return row["task"],row["cell"]


def cost(rows):
    ran = [r for r in rows if r["executed"]]
    included = [r for r in rows if r["credited"]]
    return dict(n=len(rows),valid=sum(bool(r["valid"]) for r in rows),
                resets_in_contact=sum(r["robot_overlap_mm"]>0 for r in rows),
                failed_screens=sum(r["screen_mm"]<0 for r in ran),refusals=len(rows)-len(ran),
                stage=Counter(r["stage"] for r in rows),credit=len(included),
                contact=sum(bool(r["metrics"]["interference"]) for r in ran),
                credited_contact=sum(bool(r["metrics"]["interference"]) for r in included),
                collisions=sum("collision" in r["events"] for r in ran),
                plan=timing(rows,"plan_s"), planned_duration=timing(ran,"duration") if ran else None,
                over_120s=sum(r["plan_s"]>120 for r in rows))


def comparison(before, after):
    keys = sorted(before)
    if set(keys)!=set(after) or not keys:
        raise ValueError("Unpaired public rows")
    left,right = ([bit(data[k]["credited"]) for k in keys] for data in (before,after))
    clean = [[int(bit(d[k]["credited"]) and not d[k]["metrics"]["interference"])
              for k in keys] for d in (before,after)]
    tasks = sorted(set(k[0] for k in keys))
    diffs = np.array([np.mean([int(b)-int(a) for k,a,b in zip(keys,left,right,strict=True)
                              if k[0]==task]) for task in tasks])
    estimate = None
    if len(tasks)==15:
        # Descriptive family-mix sensitivity. Never bootstrap video or controller time samples.
        rng = np.random.default_rng(847120)
        estimate = np.quantile(rng.choice(diffs,size=(10000,15)).mean(axis=1),[.025,.975]).tolist()
    return dict(paired=paired(left,right),no_touch=paired(*clean),families=len(tasks),family_mix95=estimate,
                gains=[k for k,a,b in zip(keys,left,right,strict=True) if b>a],
                losses=[k for k,a,b in zip(keys,left,right,strict=True) if b<a])


def compare(groups, local, hashes, diagnostic):
    plan, n = schedule()
    wanted = plan[:n] if diagnostic else plan
    cases = {unit(j.case):fixture(j.case) for j in wanted}
    require(set(groups)==set(METHODS),"Incomplete set of methods")
    sets = {}
    for tag, rows in groups.items():
        data = {unit(row):row for row in rows}
        require(len(data)==len(rows) and set(data)==set(cases),"Incomplete public pairs")
        for k,row in data.items():
            r = cases[k]
            require(row["room"]==row["scene_hash"]==r["scene_sha256"] and row["seed"]==r["seed"]
                    and row["public_block"]==r["block"] and row["layout"]==r["scene"]["layout"]
                    and row["mode"]=="E" and row["configuration"]==tag, "Changed public fixture")
            classify(row,preflight=True)
        sets[tag] = data
    for k in cases:
        require(len({d[k]["reset_sha256"] for d in sets.values()})==1,"Unmatched physical reset")
        for a,b in ("AB","CD"):
            require(sets[a][k]["preflight_assets"]==sets[b][k]["preflight_assets"],"Body changed within pair")
        require(len({sets[t][k]["preflight_assets"] for t in "ACJ"})==3,"Unchanged geometry across designs")
    contrasts = {}
    for a,b in ("AB","AC","BD","CD","CJ","AJ"):
        table = {"all":comparison(sets[a],sets[b])}
        if not diagnostic:
            for cell in homes.CELLS:
                table[cell] = comparison(*[{k:r for k,r in sets[t].items() if k[1]==cell} for t in (a,b)])
        contrasts[a+"->"+b] = table
    hashes["scenes"] = homes.fingerprint([v["scene_sha256"] for k,v in sorted(cases.items())])
    return dict(matched=len(cases),methods={tag:cost(rows) for tag,rows in groups.items()},
                contrasts=contrasts,observations=[dict(method=t, task=k[0],cell=k[1], public_block=r["public_block"],
                layout=r["layout"],stage=r["stage"],events=r["events"],plan_s=r["plan_s"],duration=r.get("duration"),
                screen_mm=r["screen_mm"],contact=r.get("metrics",{}).get("interference"))
                for t in METHODS for k,r in sorted(sets[t].items())])
