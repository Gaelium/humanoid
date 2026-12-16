"""Reconstruct the compiled G7 controls at a common stow, including inertias."""
import json
import numpy as np

from .frozen import activate
from .reference import FABLE, git


def compare():
    from fable import g7, world, hardware
    from robot import home_domain, home
    case = dict(g7.requests()[2], mode="M")
    room = home_domain.conditions(case)
    entries = {}
    for variant in (None, "flatmixed"):
        c = world.settings(dict(case, variant=variant), room)
        _, m, v, _, _ = hardware.build(c, world.stub_plan())
        entries[variant] = (m, home.state_hash(v))
    a, b = entries[None][0], entries["flatmixed"][0]
    if a.nbody != b.nbody or a.ngeom != b.ngeom or entries[None][1] != entries["flatmixed"][1]:
        raise ValueError("Mismatched inventory or starts")
    changed = {}
    for i in range(a.nbody):
        if a.body(i).name != b.body(i).name or a.body_mass[i] != b.body_mass[i]:
            raise ValueError("Body labels or mass differ")
        if any(not np.array_equal(getattr(a, k)[i], getattr(b, k)[i])
               for k in ("body_ipos", "body_inertia", "body_iquat")):
            changed[a.body(i).name] = dict(mass_kg=a.body_mass[i],
                centroid_mm=[(m.body_ipos[i]*1000).tolist() for m in (a,b)],
                principal_kg_m2=[m.body_inertia[i].tolist() for m in (a,b)],
                orientation_wxyz=[m.body_iquat[i].tolist() for m in (a,b)])
    geometry = {}
    for i in range(a.ngeom):
        if a.geom(i).name != b.geom(i).name:
            raise ValueError("Changed geom index")
        if any(not np.array_equal(getattr(a, k)[i], getattr(b, k)[i])
               for k in ("geom_pos", "geom_size", "geom_type", "geom_quat")):
            geometry[a.geom(i).name] = [
                dict(type=int(m.geom_type[i]), size_mm=(1000*m.geom_size[i]).tolist(),
                     center_mm=(1000*m.geom_pos[i]).tolist(), orientation_wxyz=m.geom_quat[i].tolist())
                for m in (a,b)]
    return dict(case=case, reset=entries[None][1], order=["original", "flatmixed"],
                changed_bodies=changed, changed_geoms=geometry)


def optional():
    # Check the Git tree separately from the curated runtime package.
    if git("ls-tree", FABLE, "--", "fable/safe.py", "fable/safe"):
        raise ValueError("Recheck optional module")
    from fable import g7
    from unittest.mock import patch
    # Sentinel plan deliberately bypasses expensive planning. No motion ever runs.
    with patch.object(g7, "skill_for") as build:
        build.return_value.plan.return_value = object()
        r, = g7.attempt((g7.requests()[0], ["M"], {"safe": True}, "cxoptional01"))
    if "ImportError" not in r.get("error", "") or "safe" not in r["error"]:
        raise ValueError("The pinned defect was not reproduced")
    return dict(git_module_present=False, failure="ImportError", planner="sentinel", motion=False)


def main():
    source = activate()
    print(json.dumps(dict(fable=FABLE, source=source, geometry=compare(), optional=optional()),
                     sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
