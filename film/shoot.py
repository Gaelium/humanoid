"""Finds a scored run, repeats it (film/replay.py) and keeps the take only if it is the same run, bit for bit.

A run is named BATCH/CONTROLLER/INDEX/CONDITION, for example base02/known/3/firstbuild, and where the batch holds more than one set of requests the set stands behind it: p3j-r6/camera/4/firstbuild/dev150. A take is a folder in work/films/sim/takes
with the model, the joint positions at every tick and take.json: the record, what was compared and the hashes of the files. The
work is CPU work for the queue; ``job`` is its entry. The drawing (film/draw.py) reads the take and simulates nothing.
"""
import contextlib
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from score import sets, table
from score.regress import CLOCK
from simq import store

from . import MUJOCO, ROOT, SIM, named, safe

FREE = (*CLOCK, "metrics.order")                # what a repeat may change: how long this computer took, by the scorer's own list, and the place among the conditions of its job
FILES = {"take.json", "model.mjb", "take.npz"}  # all that a take holds
ENTRIES = ("score.run:one", "bodies.trial:one") # what makes a scored run. The second installs the body and the hand first, which the printed hands need


class Differs(RuntimeError):
    """The replay is not the run of the record. There is no clip then."""


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while block := f.read(1 << 20):
            h.update(block)
    return h.hexdigest()


def parse(text):
    batch, controller, index, condition, *of = text.split("/")
    if len(of) > 1:
        raise SystemExit(f"{text}: write BATCH/CONTROLLER/INDEX/CONDITION, and /SET behind it if the batch holds more than one set")
    return dict(batch=batch, controller=controller, index=int(index), condition=condition, **({"set": of[0]} if of else {}))


@lru_cache(maxsize=2)
def lines(batch):
    return table.lines(batch)


def later(x):
    """Why a result line cannot be replayed, or "". score/grazes.py join made such a line: the runs are of one batch, the lists of hits and the verdicts are of a
    later scan, and no commit writes a record with both."""
    if not x.get("made"):
        return ""
    old, new = x["made"]["rows"][0], x["batch"]
    return (f"{new} cannot be filmed, because its runs are those of {old}, whose scorer wrote no list of hits, and the lists were added later. What works: a run of a batch that the "
            f"new scorer ran, or the same run of {old}, which is judged by the old rule for hits, and the end card then says so")


def find(ref):
    """-> (result line, record) of one run. ref may leave options out when only one kind of them ran, and the set of requests when the batch holds only one."""
    hits = []
    for x in lines(ref["batch"]):
        p = x["params"]
        if x["entry"] in ENTRIES and p["index"] == ref["index"] and p["controller"] == ref["controller"] and ref["condition"] in p["conditions"]:
            if ref.get("options") in (None, table.options(p)) and ref.get("set") in (None, p.get("set")):
                hits.append(x)
    if len(of := sorted({str(x["params"].get("set")) for x in hits})) > 1:
        raise SystemExit(f"{ref['batch']} holds request {ref['index']} of {' and of '.join(of)}. Say which: {ref['batch']}/{ref['controller']}/{ref['index']}/{ref['condition']}/{of[0]}")
    if len(hits) != 1:
        raise SystemExit(f"{len(hits)} jobs fit {ref}" + ": " + json.dumps([table.options(x["params"]) for x in hits]) * bool(hits))
    x, = hits
    if why := later(x):
        raise SystemExit(why)
    if x["status"] != "done":
        raise SystemExit(f"The job of {ref} left no record ({x['status']}), so there is nothing to compare a replay with")
    return x, next(r for r in x["record"]["runs"] if r["condition"]["name"] == ref["condition"])


def folder(ref):
    more = f"-{store.key_of(ref['options'])[:6]}" if ref.get("options") else ""
    return SIM / "takes" / named(ref["batch"]) / named(f"{ref['controller']}{more}-{ref['index']:04d}-{ref['condition']}" + (f"-{ref['set']}" if ref.get("set") else ""))


def order(ref):
    """The parameters of a queue job for one run: all it needs, so that the job reads no result file."""
    x, r = find(ref)
    if r["request"]["set"] == sets.FINAL:
        raise SystemExit("The final set is not filmed")
    ref = dict(ref, options=r["options"])
    return dict(ref=ref, commit=x["commit"], root=str(store.export(x["commit"])), out=str(folder(ref)), record=r, entry=x["entry"],
                run=dict(x["params"], conditions=[ref["condition"]]))


def flat(x, name=""):
    """{"metrics.observed.touches.0.peak_N": 6.3, ...}: every value of a record by its place"""
    if not x or not isinstance(x, (dict, list)):
        return {name: x}
    return {k: v for n, y in (x.items() if isinstance(x, dict) else enumerate(x)) for k, v in flat(y, f"{name}.{n}".lstrip(".")).items()}


def compare(old, new):
    """What differs between the record and its replay, and how many values were compared: all of them but FREE, so that every
    label of a clip speaks about a value that both have."""
    a, b = ({k: v for k, v in flat(z).items() if k not in FREE} for z in (old, new))
    none = object()
    wrong = [k for k in sorted({*a, *b}) if a.get(k, none) != b.get(k, none)]
    if old["executed"] and not old["hashes"].get("final"):
        wrong.append("the record has no final state")
    return wrong, len(a)


def replay(kind, job, tmp):
    """Run film/replay.py in a process of its own, with ``tmp`` as its empty folder. -> what it said"""
    with tempfile.TemporaryDirectory(prefix="film-") as d:
        order = Path(d) / "job.json"
        order.write_text(json.dumps(dict(job, out=str(tmp), mujoco=MUJOCO)))
        done = subprocess.run([sys.executable, "-s", str(ROOT / "film" / "replay.py"), kind, str(order)], capture_output=True, text=True,
                              env=store.environment(job["root"]), cwd=job["root"])
    if done.returncode:
        raise RuntimeError(f"The replay ended with {done.returncode}: {(done.stderr or done.stdout)[-2500:]}")
    said = json.loads((tmp / "said.json").read_text())
    (tmp / "said.json").unlink()
    return said


def kept(p):
    """Is there a take of this very record already? One that an earlier version compared only in part does not count: it is made again."""
    path = Path(p["out"]) / "take.json"
    if not path.exists():
        return False
    old = json.loads(path.read_text())
    if old["record"] != p["record"]:
        raise Differs(f"{path.parent} holds a take of another record")
    return "values" in old["compared"]


def only_a_take(out):
    """Raises unless the place is free or holds a take and nothing else: no other folder is ever replaced."""
    if out.exists() and not (out.is_dir() and (out / "take.json").is_file() and {x.name for x in out.iterdir()} <= FILES):
        raise SystemExit(f"{out} is there already and is not a take, so it is not replaced")


@contextlib.contextmanager
def placed(out):
    """An empty folder to put a take into. It takes the place of ``out``, and of an older take there, only when nothing was raised."""
    tmp, old = (safe(out.with_name(f"{out.name}.{word}{os.getpid()}")) for word in ("part", "old"))
    tmp.mkdir(parents=True)
    try:
        yield tmp
        only_a_take(out)                        # once more: the replay took a while
        if out.exists():                        # the older take of this record, see kept
            out.rename(old)
        tmp.rename(out)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
        shutil.rmtree(old, ignore_errors=True)


def job(p):
    """simq entry. Leaves the take in p["out"], or raises Differs and leaves nothing."""
    out = safe(p["out"])
    only_a_take(out)
    if kept(p):
        return dict(out=str(out), already=True, same_final_state=True, final=p["record"]["hashes"].get("final"))
    with placed(out) as tmp:
        said = replay("scored", p, tmp)
        wrong, n = compare(p["record"], said["record"])
        if wrong:
            raise Differs(f"The replay of {p['ref']} at {p['commit'][:9]} differs from the record in {listed(wrong)}: no take is kept")
        take = dict(format="film-take/1", simulated=True, ref=p["ref"], commit=p["commit"], mujoco=MUJOCO, same_final_state=p["record"]["executed"] or None,
                    compared=dict(values=n, hashes=len(p["record"]["hashes"])), about=said["about"], record=p["record"], files={f: sha(tmp / f) for f in ("model.mjb", "take.npz")})
        (tmp / "take.json").write_text(json.dumps(take, indent=1))
    return dict(out=str(out), already=False, same_final_state=take["same_final_state"], final=p["record"]["hashes"].get("final"), compared=take["compared"],
                bytes=sum(f.stat().st_size for f in out.iterdir()))


def listed(names, most=8):
    return ", ".join(names[:most]) + f" and {len(names) - most} more" * (len(names) > most)


def submit(batch, entry, orders, note, commit=None, priority=None):
    """Through the normal command. The track film has priority 45 (simq/store.py) unless the lead allows another. commit: another one than that of this tree"""
    if not tracked():
        raise SystemExit("Not submitted")
    done = subprocess.run([sys.executable, "-s", "-m", "simq", "submit", "--batch", batch, "--track", "film", "--entry", entry, "--jobs", "-", "--note", note,
                           *(x for k, v in dict(commit=commit, priority=priority).items() if v is not None for x in (f"--{k}", str(v)))],
                          input="".join(json.dumps(o) + "\n" for o in orders), text=True, capture_output=True, cwd=ROOT)
    if done.returncode:
        raise SystemExit(done.stderr.strip()[-1500:])
    print(f"{done.stdout.strip()}; python -m simq wait {batch} --timeout 540")


def shoot(refs, batch=None, priority=None):
    """Takes that are missing: through the queue as ``batch``, or one after the other as smoke runs."""
    make([*map(order, refs)], "film.shoot:job", batch, lambda o: "/".join(str(o["ref"][k]) for k in ("batch", "controller", "index", "condition", "set") if k in o["ref"]), priority=priority)


def make(orders, entry, batch, called, there=kept, priority=None):
    """The takes of these orders that are missing. called: the name of an order in the list that is printed. there: is its take there and still good?"""
    n = len(orders)
    orders = [o for o in orders if not there(o)]
    print(f"{n} runs, {n - len(orders)} takes are there already")
    if batch and orders:
        return submit(batch, entry, orders, "replays for films", priority=priority)
    for o in orders:
        done = subprocess.run(["nice", "-n", "10", sys.executable, "-s", "-m", "simq", "smoke", "--entry", entry, "--params", json.dumps(o)],
                              capture_output=True, text=True, cwd=ROOT)
        said = done.stdout.strip().splitlines()[-1:] if not done.returncode else [done.stderr.strip()[-1500:]]
        print(called(o), *said, flush=True)
        if done.returncode:
            raise SystemExit(1)


def tracked():
    """The queue runs a commit: is film/ committed as it stands?"""
    said = subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "--", "film"], capture_output=True, text=True).stdout.strip()
    if said:
        print(f"Commit film/ first, the queue runs a commit:\n{said}")
    return not said
