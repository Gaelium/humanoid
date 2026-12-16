"""Expose a reviewed subset of a pinned controller as a private Python package.

No checkout of the other line, no sys.path edits and no import of datasets,
tests, pilots or reserved generators. Generated files stay in .local here.
"""
from hashlib import sha256
import importlib.util
import os
from pathlib import Path
import sys
import tempfile

from .reference import FABLE, ROOT, git, verify_history

MODULES = (
    "__init__", "compare", "control", "exact", "execute", "g7", "hardware", "kin",
    "perception", "plan", "program", "recover", "servo", "sight", "skills", "skills_bimanual",
    "skills_furniture", "skills_handoff", "skills_wipe", "world",
)


def sources():
    verify_history()
    data = {}
    for name in MODULES:
        path = name + ".py"
        data[path] = git("show", FABLE + ":fable/" + path)
    return data


def digest(data):
    h = sha256()
    for filename in sorted(data):
        h.update(b"fable/" + filename.encode() + b"\0" + data[filename] + b"\0")
    return h.hexdigest()


def verify(directory, data):
    """Reject extras, symlinks, bytecode or changed source before import."""
    if directory.is_symlink() or not directory.is_dir():
        raise ValueError("Missing or redirected source package")
    if set(p.name for p in directory.iterdir()) != set(data):
        raise ValueError("Incomplete or extra files in frozen package")
    for name, expected in data.items():
        p = directory/name
        if p.is_symlink() or not p.is_file() or p.read_bytes() != expected:
            raise ValueError(f"Modified source {name}")


def prepare():
    data = sources()
    fingerprint = digest(data)
    parent = ROOT/".local"/"cxrefs"
    if parent.resolve() != parent:
        raise ValueError("Use a private local cache under the Codex checkout")
    parent.mkdir(exist_ok=True, parents=True)
    directory = parent/fingerprint/"fable"
    if directory.parent.is_symlink():
        raise ValueError("Redirected package cache")
    if not directory.exists():
        with tempfile.TemporaryDirectory(dir=parent) as tmp:
            package = Path(tmp)/"fable"
            package.mkdir()
            for name, content in data.items():
                (package/name).write_bytes(content)
            directory.parent.mkdir(exist_ok=True)
            try:
                package.rename(directory)
            except OSError:
                # Another process may have published the identical tree.
                if not directory.is_dir():
                    raise
    verify(directory, data)
    return directory, fingerprint


def activate():
    """Call once at process start, then import the unmodified fable modules."""
    directory, fingerprint = prepare()
    if any(k == "fable" or k.startswith("fable.") for k in sys.modules):
        raise RuntimeError("Start from a fresh interpreter with no Fable imports")
    os.environ.update(FABLE_ROOT=str(ROOT), FABLE_SOURCE=fingerprint)
    spec = importlib.util.spec_from_file_location("fable", directory/"__init__.py")
    module = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    sys.modules["fable"] = module
    spec.loader.exec_module(module)
    return fingerprint


if __name__ == "__main__":
    _, key = prepare()
    print("Commit", FABLE)
    print("Reviewed module subset", len(MODULES), key)
