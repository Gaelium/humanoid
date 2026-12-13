"""Save the immutable checkpoint-01 restart inventory and verify its optional local payload.

This checks the baseline only. New experiments can legitimately change the ledger.
Do not refresh this historical file to describe a subsequent development branch.
"""
import argparse
from collections import Counter
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import tempfile

from robot.ledger import ROOT,canonical,digest,hash_file,records
from robot.shell_resume import unpack
from robot.storage import Budget

E=ROOT/"evidence"
LOCAL=ROOT/".local"
SAVED=LOCAL/"checkpoints"/"codex-checkpoint-01"
MANIFEST=E/"checkpoint_01.json"


def idle():
    if any((E/"pending").glob("*/*.json")):
        raise RuntimeError("Unpacked evidence attempts remain")
    if Budget().update()["jobs"]:
        raise RuntimeError("Project reservations are still active")
    for path in LOCAL.glob("*.lock"):
        if path.name=="budget.lock":
            continue
        with path.open("rb") as handle:
            try:
                fcntl.flock(handle,fcntl.LOCK_SH|fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError("Active project lock "+path.name) from error


def inventory():
    configs=sorted((E/"configs").glob("*.json"))
    shards=sorted((E/"runs").glob("*.jsonl"))
    outcomes=Counter(row["outcome"] for row in records())
    hashes={str(p.relative_to(ROOT)):hash_file(p) for p in configs+shards+[E/"paused.json"]}
    unfrozen=sorted({p.stem for p in (ROOT/"scenes").glob("*.json")}-{p.stem for p in configs})
    return dict(configs=len(configs),shards=len(shards),scene_only=unfrozen,records=sum(outcomes.values()),
                outcomes=dict(outcomes),sha256=digest(canonical(hashes).encode()))


def progress(path):
    if not re.fullmatch(r"(?:flex-)?[a-f0-9]{64}\.npz",path.name) or path.is_symlink():
        raise ValueError("Unexpected progress file")
    arrays,sha=unpack(path)
    info=json.loads(str(arrays["meta"]))
    if info["token"]!=path.stem.removeprefix("flex-") or info["steps"]<=0:
        raise ValueError("Unrecognized resume state")
    return dict(file=path.name,bytes=path.stat().st_size,sha256=hash_file(path),
                state_sha256=sha,source=info["run"],steps=info["steps"],
                activation=info.get("activate"),kind="native" if path.name.startswith("flex-") else "shell")


def associate(state):
    name=state["source"].rsplit("-",2)[0]
    if not re.fullmatch("[a-z][a-z0-9_]*",name):
        raise ValueError("Unexpected source batch")
    rows=list(records(batch=name))
    matching=[r for r in rows if r["id"]==state["source"]]
    if len(matching)!=1:
        raise ValueError("Expected exactly one packed source for "+state["source"])
    row=matching[0]
    same=[r for r in rows if r["case"]==row["case"] and r["outcome"]!="interrupted"]
    if len(same)>1:
        raise ValueError("Duplicate terminal case")
    if same:
        completed=same[0]
        token=digest(canonical({k:completed[k] for k in ("revision","config_sha256","assets_sha256","case")}).encode())
        if token!=Path(state["file"]).stem.removeprefix("flex-"):
            raise ValueError("Source and checkpoint contents disagree")
    else:
        paused=json.loads((E/"paused.json").read_text())
        if row["case"] not in paused[name]["remaining"]:
            raise ValueError("Incomplete state is absent from the pause inventory")
    # During verification state already has the saved linkage. Recompute and
    # replace it from the ledger so the caller can compare with the saved row.
    return dict(state,batch=name,case=row["case"],config_sha256=row["config_sha256"],
                revision=row["revision"],completed=same[0]["id"] if same else None)


def preserve(path,folder):
    state=progress(path)
    folder.mkdir(parents=True,exist_ok=True)
    out=folder/path.name
    if not out.exists():
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            dst=Path(tmp)/path.name
            shutil.copyfile(path,dst)
            if progress(dst)!=state:
                raise ValueError("Snapshot changed during archiving")
            os.link(dst,out)
    if progress(out)!=state:
        raise ValueError("Existing archive differs. Keep both copies for review.")
    return state


def save():
    if MANIFEST.exists():
        raise FileExistsError("The frozen handoff already exists")
    idle()
    paths=sorted((LOCAL/"progress").glob("*.npz"))
    reserve=10_000_000+2*sum(p.stat().st_size for p in paths)
    with Budget().reserve(reserve,"essential"):
        states=[associate(preserve(p,SAVED)) for p in paths]
        if not states:
            raise ValueError("No checkpoint payloads found")
        data=dict(ledger=inventory(),directory=str(SAVED.relative_to(ROOT)),snapshots=states)
        with tempfile.TemporaryDirectory(dir=LOCAL) as tmp:
            path=Path(tmp)/"manifest"
            path.write_text(json.dumps(data,sort_keys=True,indent=2)+"\n")
            os.link(path,MANIFEST)


def verify(local=False):
    data=json.loads(MANIFEST.read_text())
    if data["ledger"]!=inventory() or data["directory"]!=str(SAVED.relative_to(ROOT)):
        raise ValueError("Ledger differs from the checkpoint")
    seen=set()
    for r in data["snapshots"]:
        name=r["file"]
        if name in seen or not re.fullmatch(r"(?:flex-)?[a-f0-9]{64}\.npz",name):
            raise ValueError("Duplicate or invalid snapshot path")
        seen.add(name)
        if associate(r)!=r or local and associate(progress(SAVED/name))!=r:
            raise ValueError("Snapshot differs from manifest")
    if not seen:
        raise ValueError("No registered checkpoints")
    return data


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local",action="store_true",help="Also validate copied numeric payloads")
    parser.add_argument("--save",action="store_true",help="One-time archive on the original laptop")
    parser.add_argument("--idle",action="store_true",help="Also check reservations, locks and pending evidence")
    args=parser.parse_args()
    if args.save:
        save()
    if args.idle:
        idle()
    result=verify(args.local or args.save)
    print(result["ledger"])
    print(len(result["snapshots"]),"states,",sum(s["completed"] is None for s in result["snapshots"]),"unfinished")
