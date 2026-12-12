"""Resolve historical simulation modules without checking out over user work."""
import importlib
import importlib.util
import json
from pathlib import Path
import re
import subprocess
import sys

from . import ledger
from .storage import ROOT


def snapshot(revision, expected):
    if not re.fullmatch("[a-f0-9]{40}", revision):
        raise ValueError("invalid revision")
    local = ROOT/".local"/"source"/revision
    paths = subprocess.check_output(
        ["git","ls-tree","-r","--name-only",revision,"--","robot","native"],
        cwd=ROOT, text=True).splitlines()
    sources = {}
    for name in paths:
        if Path(name).suffix not in {".py",".cpp",".h",".hpp"}:
            continue
        path = local/name
        if not path.resolve().is_relative_to(local.resolve()):
            raise ValueError("unexpected source path")
        blob = subprocess.check_output(["git","show",revision+":"+name],cwd=ROOT)
        sources[name] = ledger.digest(blob)
        if not path.exists() or ledger.hash_file(path)!=sources[name]:
            ledger.atomic(path, blob.decode())
    if ledger.digest(ledger.canonical(sources).encode()) != expected:
        raise RuntimeError(f"Cannot verify exact sources at {revision}")
    package = "_robot_"+revision
    if package not in sys.modules:
        spec = importlib.util.spec_from_file_location(package,local/"robot/__init__.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules[package] = module
        spec.loader.exec_module(module)
        # Historic modules still write outputs to the current local workspace.
        for name in ("storage","ledger"):
            importlib.import_module("."+name,package).ROOT = ROOT
    return package
