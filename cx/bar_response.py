"""Measure device referral on the authenticated cxplace02 motion, by current phase."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import sys
from unittest.mock import patch

import mujoco as mj
import numpy as np

from . import delay, lag_panel as study, mug_prediction, plate_batch, plate_contact, watch_pulse
from .co_report import read
from .co_run import JOBS, require
from .reference import ROOT, sha

OUT = JOBS/"cxrigid10"
TAG = "bar"
FILES = (*study.FILES, "BAR_RESPONSE.md", "bar_response.py", "BAR_TRANSFER.md", "bar_transfer.py")


def route(phase, now, late, decision, scores):
    """Form the review set without labels. Only then measure it against the references."""
    n = len(late)
    require(len(now) == len(phase) == n+1 and n > 0 and decision.shape == (n,3))
    flags = decision[:,2]
    require(np.isin(flags, np.arange(8)).all() and np.issubdtype(phase.dtype, np.str_))
    review = (flags.astype(np.int32) & 5) != 0
    worlds = np.unique(np.r_[now[1:][review], late[review]])
    failed = set(scores["violations"])
    common = set.intersection(*(set(x) for x in scores["response"].values()))
    leaked = set()
    tally = {}
    for i, label in enumerate(phase[1:], 1):
        row = tally.setdefault(str(label), dict(pairs=0, retained=0, referred=0,
                                               positive=0, positive_retained=0, disputes=0, missed=0))
        retain = not review[i-1]
        row["pairs"] += 1
        row["retained" if retain else "referred"] += 1
        row["positive"] += int(i in common)
        row["positive_retained"] += int(retain and i in common)
        row["disputes"] += int(i in failed)
        if retain and i in failed:
            leaked.add(i)
            row["missed"] += 1
    check = scores["candidate"]
    require(check["kept"] == int((~review).sum()) and check["referred"] == int(review.sum())
            and check["positive"] == len(common)
            and check["positive_retained"] == sum(x["positive_retained"] for x in tally.values())
            and check["missed"] == sorted(leaked))
    return dict(phases=tally, review_worlds=worlds.tolist(),
                screening_only=not leaked and check["higher_coverage"] and check["positive_retained"] > 0)


def fixture(folder, row, path, verified):
    from . import bar_transfer
    require(mj.__version__ == "3.3.7")
    require(json.loads(json.dumps(bar_transfer.verify(folder), allow_nan=False)) == verified)
    from fable import hardware, sight, world
    spec, ident = bar_transfer.scene()
    require(ident == row["binding"])
    case = sight.inherited(spec, "S")
    model = hardware.build(world.settings(case, spec["room_spec"]), world.stub_plan())[3]
    require(sha(model.encode()) == ident["assets"] and bar_transfer.combine.robot(model) == ident["machine"])
    if not path.exists():
        with path.open("xb") as f:
            f.write(model.encode())
    require(read(path) == model.encode())


def inputs(export=False):
    from . import replay
    path, = (JOBS/"cxtwin01").glob("barplace-*/result.json")
    raw = read(path)
    row = json.loads(raw)
    proof = read(ROOT/"cx/results/cxplace02.json")
    verified = json.loads(proof)
    require(row["name"] == "barplace" and row["batch"] == "cxplace02" and not row["human_interventions"]
            and row["tape"] and all(verified[k] == v for k,v in row.items())
            and sha(raw) == json.loads(read(path.parent/"end.json"))["files"]["result.json"])
    xml = OUT/TAG/"fixture.xml"
    if export:
        fixture(path.parent, row, xml, verified)
    asset = read(xml)
    require(sha(asset) == row["binding"]["assets"])
    m = mj.MjModel.from_xml_string(asset.decode())
    j = m.joint("object")
    require(m.body("article").id == int(j.bodyid[0]) and j.type[0] == mj.mjtJoint.mjJNT_FREE
            and m.opt.iterations == 35 and m.opt.impratio == 8. and m.opt.tolerance == 1.e-9)
    tape = replay.unpack(path.parent, dict(tape=row["tape"], duration=row["values"]["seconds"]))
    x, a, b = mug_prediction.pair_states(tape)
    n = len(x["ctrl"])
    require(len(a) == row["tape"]["frames"] and len(b)+1 == len(a)
            and all(x[k].shape == (n,w) for k,w in zip(plate_batch.FIELDS,(m.nq,m.nv,m.nu),strict=True))
            and all(np.array_equal(x[k][a[1:]],x[k][b]) for k in ("qpos","qvel")))
    meta = dict(trajectory=path.parent.name, frames=len(a), worlds=n, source=sha(raw), review=sha(proof),
                slots=len(a)+len(b), plant=sha(asset), inventory=watch_pulse.model_ok(m),
                tape=row["tape"]["sha256"], mapping=sha(a.tobytes()+b.tobytes()),
                arrays={k:sha(v.tobytes()) for k,v in x.items()}, phases=sha(tape["phase"].tobytes()),
                aliases=(1+np.flatnonzero(delay.aliases(x,a,b))).tolist(),
                code={k:sha(read(ROOT/"cx"/k)) for k in FILES})
    return (m,x,a,b,meta), tape["phase"]


@contextmanager
def bar():
    """Bind just the new input and accounting in the isolated process."""
    baseline = study.score
    phases = []

    def collect(tag, export=False):
        require(tag == TAG and not phases)
        scene, phase = inputs(export)
        phases.append(phase)
        return scene

    def score(views, now, late, device, decision, collapsed):
        original = baseline(views, now, late, device, decision, collapsed)
        original["bar"] = route(phases[0], now, late, decision, original)
        return original

    with patch.multiple(study, OUT=OUT, collect=collect, score=score):
        yield


def run(folder):
    from . import lag_warp
    with bar():
        return lag_warp.run(TAG, folder)


if __name__ == "__main__":
    from . import cool
    args = sys.argv[1:]
    action = args[-1]
    verify = re.fullmatch("warp-[a-f0-9]{32}",action) is not None
    require((action in plate_contact.VERSIONS or verify) and os.sched_getaffinity(0) == {28}
            and os.getpriority(os.PRIO_PROCESS,0) == 15 and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and Path(sys.prefix) == ROOT/(".venv" if action == "native" else ".local/gpu"))
    if len(args) == 1:
        cool.MODULES += ("cx.bar_response",)
        sys.argv[1:] = ["--light","cx.bar_response","checked",action]
        cool.main()
    else:
        require(args == ["checked",action])
        with bar():
            if verify:
                study.readback(TAG,action)
            else:
                study.reference(TAG,action)
