"""Optional single-core CadQuery crosscheck. No exports or writes to the CAD archive."""
from functools import lru_cache
import json

import numpy as np

from hardware.cad import inspect_fit, pad64, parts, seated, surface_pair
from .hand_fit import PROFILES, profile, slide


def slab(a, b, width):
    return parts.box((a, -1., -width/2), (b, 18., width/2))


@lru_cache(maxsize=2)
def source(long):
    core, skin = surface_pair.installed(2)
    if not long:
        return core, skin, parts.bracket()
    # Transplant the 38 mm support and closed Y gap from F45. Everything
    # ahead of its 164.2 mm pocket has the same full profile up to 169 mm.
    f45 = seated.shape("long")
    def joint(key, r2):
        rear = f45[key].intersect(slab(124., 166., 106.))
        front = r2.intersect(slab(166., 185., 106.))
        return seated.valid(rear.fuse(front).clean())
    return joint("core", core), joint("skin", skin), f45["stem"]


def shape(h, n, long):
    """Clip actual solids. Keep the rear face of the 1 mm step wrap intact."""
    profile(h, n)
    core, skin, stem = source(long)
    outer = core.fuse(skin).clean()
    trimmed = []
    for item, join in ((outer, 170.), (core, 169.)):
        volume = slab(124., join, h).fuse(slab(join, 185., n)).clean()
        trimmed.append(seated.valid(item.intersect(volume).clean()))
    body, insert = trimmed
    cover = seated.valid(body.cut(insert).clean())
    return dict(core=insert, skin=cover, stem=stem)


def check(h, n, long):
    items = pad64.placed("wrap", 0., 0., 0.)
    pieces = shape(h, n, long)
    for item in items:
        if item.name[0] in "01" and item.name[1:] in ("_core", "_skin", "_stem"):
            item.body = parts.mirror(pieces[item.name[2:]], 1 - 2*int(item.name[0]))
    result = seated.masses("long" if long else "short", items)
    error = []
    for i in (0, 1):
        r = result[f"slide{i}"]
        g, center, tensor = slide(i, h, n, long=long)
        error.append([abs(g - r["g"]), max(abs(center - r["mm"])),
                      np.max(abs(tensor - r["g_mm2"]))])
    maximum = np.max(error, axis=0)
    if np.any(maximum > [2e-6, 2e-6, .001]):
        raise ArithmeticError(f"Moment discrepancy {h}, {n}, {long}, {maximum}")
    core, skin, stem = (pieces[key] for key in ("core", "skin", "stem"))
    gap = core.distance(stem)
    np.testing.assert_allclose(gap, 0. if long else .2, rtol=0., atol=1e-6)
    overlap = max(inspect_fit.overlap(a, b) for a, b in ((stem, core), (stem, skin), (core, skin)))
    if overlap > inspect_fit.EPS:
        raise ArithmeticError(f"Overlapping solids {overlap}")
    return dict(heel_mm=h, nose_mm=n, long=long, gap_mm=gap, overlap_mm3=overlap,
                core_cm3=.001*core.Volume(), skin_cm3=.001*skin.Volume(),
                max_abs_error_g_mm_gmm2=maximum.tolist())


def crosscheck():
    negative = inspect_fit.overlap(source(True)[2], source(False)[0])
    if negative <= inspect_fit.EPS:
        raise ArithmeticError("Mismatched supports should interfere")
    return dict(cadquery=parts.cq.__version__, mismatched_overlap_mm3=negative,
                checks=[check(h, n, long) for long in (False, True) for h, n in PROFILES])


if __name__ == "__main__":
    print(json.dumps(crosscheck(), indent=2, allow_nan=False))
