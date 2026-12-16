"""Compile 240 development homes under original and flatmixed bodies, without stepping."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import os
from time import perf_counter
from uuid import uuid4

import mujoco as mj
import numpy as np

from cx import frozen
from cx.reference import FABLE, CHECKPOINT, ROOT, git
from cx.worker import now, store
from robot import home_holdout, home_layout, home_view

from . import homes

OUT = ROOT/".local/cxjobs"/homes.VERSION


def cases(blocks=range(4)):
    for block in blocks:
        for task in homes.TASKS:
            for cell in homes.CELLS:
                yield homes.case(task,block,cell)


def digest(*arrays):
    h = sha256()
    for a in arrays:
        data = np.asarray(a)
        h.update(str((data.shape,data.dtype)).encode())
        h.update(data.tobytes())
    return h.hexdigest()


def identity():
    source = {f:sha256((ROOT/"cxbench"/f).read_bytes()).hexdigest()
              for f in ("audit.py","homes.py","development.md")}
    return dict(batch=homes.VERSION, fable=FABLE, subset=frozen.activate(), checkpoint=CHECKPOINT,
                files=source, mujoco=mj.__version__, numpy=np.__version__,
                inputs=homes.fingerprint([r["scene_sha256"] for r in cases()]))


def shape(m, v, scene):
    base = m.body("base").id
    item = m.body("article").id
    roots = m.body_rootid[m.geom_bodyid]
    mask = roots != base
    article = roots == item
    if not np.any(article) or v.time != 0 or not np.isfinite(v.qpos).all():
        raise ValueError("Empty article, nonfinite or noninitial state")
    names = [m.geom(int(i)).name for i in np.flatnonzero(mask)]
    side = [name for name in names if name.startswith("observed_side")]
    walls = scene.get("observed_sides", [])
    if len(walls) != len(side):
        raise ValueError("Uncompiled room feature")
    for j, spec in enumerate(walls):
        idx = m.geom("observed_side"+str(j)).id
        start, end, height = (spec[k] for k in ("start","end","height"))
        expected = [(start+end)/2., spec["sign"]*(spec["clear"]+.028), height/2.]
        np.testing.assert_allclose(v.geom_xpos[idx],expected,atol=1.e-7,rtol=0.)
        np.testing.assert_allclose(m.geom_size[idx],[(end-start)/2.,.028,height/2.],atol=1.e-7,rtol=0.)
    fields = [m.geom_type, m.geom_size, v.geom_xpos, v.geom_xmat, m.geom_friction,
              m.geom_contype, m.geom_conaffinity, m.geom_priority]
    return dict(scene=digest(*[x[mask] for x in fields], np.asarray(names, dtype="S")),
                reset=digest(v.qpos, v.qvel, np.array([v.time])),
                mass=float(m.body_subtreemass[item]),
                friction=sorted(set(m.geom_friction[article,0].tolist())))


def evaluate(rec):
    from fable import control
    d = rec["scene"]
    case = dict(task=rec["task"],seed=rec["seed"],mode="A",camera_mount="right")
    result = {k:rec[k] for k in ("task","block","cell","seed","scene_sha256")}
    if case["task"] in home_layout.SOFT:
        return dict(**result, textile=True, support_mm=1000*min(homes.soft_margins(d)))
    diag = home_holdout.diagnostics(d)
    data = {}
    for tag, variant in (("original",None),("flatmixed","flatmixed")):
        control.install_variant(variant)
        try:
            _, m, v, xml = home_view.initial(case, d)
        finally:
            control.install_variant(None)
        data[tag] = dict(model=sha256(xml.encode()).hexdigest(), identity=shape(m,v,d),
                         **home_holdout.initial_contacts(m,v))
    a,b = data["original"],data["flatmixed"]
    if (a["identity"] != b["identity"] or a["model"] == b["model"]
            or homes.fingerprint(d) != rec["scene_sha256"]):
        raise ValueError("Changed scene or state across bodies")
    valid = bool(diag["initial_clearance_mm"]>0. and max(a["article_overlap_mm"], b["article_overlap_mm"])<=.01)
    return dict(**result, textile=False, support_mm=float(diag["initial_clearance_mm"]),
                layout=d["layout"], valid=valid, **data)


def run(option):
    if (os.environ.get("CUDA_VISIBLE_DEVICES") != "" or mj.__version__ != "3.3.7"
            or len(os.sched_getaffinity(0)) != 1 or OUT.resolve() != OUT):
        raise ValueError("Use supervised native 3.3.7")
    stamp = identity()
    if option == "start":
        OUT.mkdir()
        store(OUT/"manifest.json",stamp)
    if json.loads((OUT/"manifest.json").read_bytes()) != stamp:
        raise ValueError("Changed audit inputs")
    report = option == "report"
    attempt = uuid4().hex
    if not report:
        store(OUT/(attempt+".start.json"), dict(start=now(),mode=option,
                                                  revision=git("rev-parse","HEAD").decode().strip()))
    results = []
    for i, rec in enumerate(cases()):
        path = OUT/f"entry-{i:04d}.json"
        if not path.exists() and not report:
            t = perf_counter()
            item = evaluate(rec)
            store(path,dict(**item,wall_s=perf_counter()-t,attempt=attempt))
        row = json.loads(path.read_bytes())
        if any(row[k] != rec[k] for k in ("task","block","cell","seed","scene_sha256")):
            raise ValueError("Unexpected scene record")
        results.append(row)
        if not report and (i+1)%72 == 0:
            print("Development preflight", i+1, flush=True)
    if report:
        rigid = [r for r in results if not r["textile"]]
        soft = [r for r in results if r["textile"]]
        contacts = {k:dict(overlaps=sum(r[k]["robot_overlap_mm"]>0 for r in rigid),
                           peak_robot_mm=max(r[k]["robot_overlap_mm"] for r in rigid),
                           peak_article_mm=max(r[k]["article_overlap_mm"] for r in rigid))
                    for k in ("original","flatmixed")}
        flags = [{k:v for k,v in r.items() if k not in ("original","flatmixed")}
                 for r in rigid if not r["valid"] or any(r[k]["robot_overlap_mm"] for k in contacts)]
        print(json.dumps(dict(**stamp, total=len(rigid), valid=sum(r["valid"] for r in rigid),
                         flags=flags, min_mm=min(r["support_mm"] for r in rigid),
                         distribution=Counter(r["layout"] for r in rigid), contacts=contacts,
                         scenes=len({r["scene_sha256"] for r in rigid}),
                         textile_envelopes=len(soft), textile_min_mm=min(r["support_mm"] for r in soft),
                         identities=homes.fingerprint(results), wall_s=sum(r["wall_s"] for r in results)),
                         allow_nan=False,indent=2,sort_keys=True))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("command", choices=("start","resume","report"))
    run(cli.parse_args().command)
