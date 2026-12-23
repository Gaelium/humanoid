"""Are the Python functions that a compiled file repeats still the ones it was written from?

Each function in use is compared with its own source file, compiled afresh. That finds a patch however early it came, because
nothing a study replaces in memory changes the file. The text in the file is then compared with a hash in rig/reference.json,
which finds an edit of the reference that nobody carried over to the C file. After such an edit change the C file too, rerun
tests/test_rig_kernel.py, tests/test_rig_planner.py and rig.check through simq, and only then

    python -m rig.reference         writes the hashes of the text as it is now
"""
import ast
from functools import lru_cache
import hashlib
from importlib import import_module
from importlib.util import resolve_name
import json
from operator import attrgetter
from pathlib import Path
import sys
from types import CodeType, FunctionType

import mujoco as mj

HASHES = Path(__file__).with_suffix(".json")


@lru_cache(None)
def source(path, package):
    """Every function of a file by qualified name: (code object, hash of its text), or (module, name) for one it imports."""
    text, out = Path(path).read_text(), {}
    lines = text.splitlines(True)

    def walk(nodes, code, prefix=""):
        inside = {c.co_name: c for c in code.co_consts if isinstance(c, CodeType)}
        for node in nodes:
            if isinstance(node, ast.ClassDef):
                walk(node.body, inside[node.name], prefix + node.name + ".")
            elif isinstance(node, ast.FunctionDef):
                words = "".join(lines[node.lineno - 1:node.end_lineno])
                out[prefix + node.name] = inside[node.name], hashlib.sha256(words.encode()).hexdigest()[:16]
            elif isinstance(node, ast.ImportFrom) and not prefix:
                home = resolve_name("." * node.level + (node.module or ""), package)
                out.update({a.asname or a.name: (home, a.name) for a in node.names})
    walk(ast.parse(text).body, compile(text, str(path), "exec", dont_inherit=True))
    return out


def find(owner, name):
    """-> (label, function in use, whether it is the one in its source file, hash of the text there)."""
    f = getattr(owner, name, None)
    if owner is mj:                                 # compiled itself: mujoco only passes on what mujoco._functions has
        return f"mujoco.{name}", f, f is getattr(mj._functions, name), mj.__version__
    if isinstance(owner, type):
        home = next((k for k in owner.__mro__ if name in vars(k)), owner)
        module, name = sys.modules[home.__module__], f"{home.__qualname__}.{name}"
    else:
        module = owner
    code, words = source(module.__file__, module.__package__).get(name, (None, None))
    label = f"{module.__name__}.{name}"
    if isinstance(code, str):                       # the file imports it by name: look where it comes from
        _, original, ok, words = find(import_module(code), words)
        return label, f, ok and f is original, words
    return label, f, type(f) is FunctionType and f.__code__ == code and f.__globals__ is vars(module), words


class Reference:
    """``groups``: (class or module, "names of functions that are called on it"). A class stands for what it inherits too."""

    def __init__(self, name, *groups):
        self.name = name
        self.groups = [(owner, names.split()) for owner, names in groups]
        self.getters = [(owner, attrgetter(*names)) for owner, names in self.groups]

    def rows(self):
        return [find(owner, name) for owner, names in self.groups for name in names]

    def hashes(self):
        return {label: words for label, f, ok, words in self.rows() if not label.startswith("mujoco.")}

    def live(self):
        """The functions in use now, quick enough to compare on every tick."""
        return [get(owner) for owner, get in self.getters]

    def why(self):
        """Why the compiled file may not stand in for these functions now, or None."""
        known = json.loads(HASHES.read_text()).get(self.name, {})
        for label, _, ok, words in self.rows():
            if not ok:
                return f"{label} is patched"
            if not label.startswith("mujoco.") and known.get(label) != words:
                return f"{label} is not the text {self.name} was written from, see rig/reference.py"
        return None


def main():
    from . import kernel, planner
    rows = {r.name: r.hashes() for r in (kernel.reference(), planner.reference())}
    HASHES.write_text(json.dumps(rows, indent=1) + "\n")
    print({k: len(v) for k, v in rows.items()})


if __name__ == "__main__":
    main()
