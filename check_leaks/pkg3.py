"""The controller package of package 3, before its merge, under the same tracer. Smoke only: the code comes from a folder.

    python -m simq smoke --entry check_leaks.pkg3:one --params '{"path": "SNAPSHOT", "index": 4, "options": {"feel": true}}'
    python -m simq smoke --entry check_leaks.pkg3:imports --params '{"path": "SNAPSHOT"}'
"""
import importlib.util
from pathlib import Path
import sys

import numpy as np


def load(path):
    sys.dont_write_bytecode = True
    folder = Path(path) / "control"
    import fable                                    # retry needs prog.width, which two skill files of that commit set; the other files are equal
    if any(n.startswith("fable.skills") for n in sys.modules):
        raise RuntimeError("Too late: the skills are already imported")
    fable.__path__.insert(0, str(Path(path) / "fable"))
    for name in [n for n in sys.modules if n == "control" or n.startswith("control.")]:
        del sys.modules[name]
    spec = importlib.util.spec_from_file_location("control", folder / "__init__.py", submodule_search_locations=[str(folder)])
    sys.modules["control"] = module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def one(p):
    load(p["path"])
    from . import trace
    out = trace.one(dict(index=p["index"], controller=p.get("controller", "known"), conditions=p.get("conditions", ["none", "firstbuild"]), options=p["options"]))
    import control
    return dict(out, code=control.__file__, skills=sys.modules["fable.skills"].__file__)


def imports(p):
    """tests/test_score_leaks.py, Modules, with this control package in the place of the present one: every closed import, not only the first."""
    from unittest.mock import patch
    from tests import test_score_leaks as t
    root, found, done, todo = Path(p["path"]), [], set(), [Path(p["path"]) / "control" / "__init__.py"]
    with patch.object(t, "ROOT", root):
        test = t.Modules("test_controller_code_imports_no_scorer")
        while todo:
            path = todo.pop()
            if path in done:
                continue
            done.add(path)
            for name in test.imports(path):
                if any(name == c or name.startswith(c + ".") for c in t.Modules.CLOSED):
                    found.append(f"{path.relative_to(root)} imports {name}")
                    continue
                q = root.joinpath(*name.split("."))
                todo += [x for x in (q.with_suffix(".py"), q / "__init__.py") if x.exists()]
    return dict(files=len(done), closed=sorted(set(found)), control=sorted(str(x.relative_to(root)) for x in done if "control" in x.parts))


def seed(p):
    """control/run.py, the private scorer of package 3: does the program carry the seed from which that scorer draws its errors?"""
    load(p["path"])
    from control import run
    case = run.request(p)
    prog, _ = run.plan(case)
    room = prog.c["room"]
    return dict(error_seed=case["seed"], seed_in_program=prog.c["seed"], same=prog.c["seed"] == case["seed"], room_id=room.get("room_id"), item_id=room.get("item_id"),
                angle=float(np.random.default_rng([prog.c["seed"], 777]).uniform(0, 2 * np.pi)))
