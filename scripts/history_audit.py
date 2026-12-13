"""Offline audit of historical source bytes in a full checkout. No running an old controller."""
import argparse
from collections import Counter,defaultdict
import json
from pathlib import Path
import re
import subprocess

from robot.ledger import ROOT,canonical,digest,hash_file


def git(*args,data=None):
    return subprocess.check_output(["git",*args],input=data,cwd=ROOT)


def source_digest(entries,blobs):
    return digest(canonical({k:blobs[v] for k,v in entries.items()}).encode())


def read_blobs(ids):
    # One request per unique blob across all versions. Keep batches bounded.
    ids=sorted(ids)
    for start in range(0,len(ids),32):
        group=ids[start:start+32]
        raw=git("cat-file","--batch",data=("".join(n+"\n" for n in group)).encode("ascii"))
        i=0
        for name in group:
            j=raw.index(b"\n",i)
            key,kind,size=raw[i:j].decode("ascii").split()
            if key!=name or kind!="blob":
                raise ValueError("Unexpected source object "+name)
            i=j+1
            j=i+int(size)
            if raw[j:j+1]!=b"\n":
                raise ValueError("Short source object "+name)
            yield key,digest(raw[i:j])
            i=j+1
        if len(raw)!=i:
            raise ValueError("Unexpected trailing object data")


def tree(revision):
    if not re.fullmatch("[a-f0-9]{40}",revision):
        raise ValueError("Expected a full commit id")
    entries={}
    for line in git("ls-tree","-r","-z",revision,"--","robot","native").split(b"\0"):
        if not line:
            continue
        prefix,name=line.decode().split("\t",1)
        if Path(name).suffix not in {".py",".cpp",".h",".hpp"}:
            continue
        mode,kind,obj=prefix.split()
        if kind!="blob" or mode not in ("100644","100755"):
            raise ValueError("Unexpected source mode for "+name)
        entries[name]=obj
    if "robot/__init__.py" not in entries:
        raise ValueError("Missing controller package at "+revision)
    return entries


def audit(tracked=True):
    if git("rev-parse","--is-shallow-repository").strip()!=b"false":
        raise RuntimeError("Historical replay needs a full Git checkout")
    configs=ROOT/"evidence/configs"
    filenames=(sorted(ROOT/p for p in git("ls-files","--","evidence/configs/*.json").decode().splitlines())
               if tracked else sorted(configs.glob("*.json")))
    locks={k:hash_file(ROOT/p) for k,p in (("classic","requirements.lock"),
                                           ("accelerated","accelerated/requirements.lock"))}
    expected=defaultdict(set)
    env=Counter()
    for path in filenames:
        obj=json.loads(path.read_text())
        runtime=obj["settings"].get("runtime","classic")
        if obj["environment"]["lock"]!=locks[runtime]:
            raise ValueError("Dependency lock mismatch for "+path.name)
        if json.loads((ROOT/"scenes"/path.name).read_text())!=obj["settings"]:
            raise ValueError("Scene mismatch for "+path.name)
        expected[obj["revision"]].add(obj["code_sha256"])
        env[runtime]+=1
    if not filenames:
        raise ValueError("No experiment inputs found")
    reachable=set(git("rev-list","HEAD").decode("ascii").splitlines())
    missing=set(expected)-reachable
    if missing:
        raise ValueError(f"Unreachable source revisions from this checkout: {sorted(missing)}")
    trees={revision:tree(revision) for revision in sorted(expected)}
    hashes=dict(read_blobs(set(v for entries in trees.values() for v in entries.values())))
    for revision,entries in trees.items():
        if expected[revision]!={source_digest(entries,hashes)}:
            raise ValueError("Historical source mismatch at "+revision)
    return dict(configs=len(filenames),environments=dict(env),revisions=len(trees),
                unique_blobs=len(hashes),locks=locks)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all",action="store_true",help="Also check local configurations outside Git")
    print(json.dumps(audit(not parser.parse_args().all),indent=2,sort_keys=True))
