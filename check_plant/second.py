"""Where the frame of the second camera and the believed room of the view step come from. Planning side only, no motion.

    python -m check_plant.second
"""
from unittest.mock import patch

import numpy as np

import bodies
from control import see
from fable import hardware
from fable.world import settings, stub_plan
from robot import depth, home_layout
from score import conditions, controllers, leaks, sets


def frames(index):
    """Second frame against one computed here from the same true room without noise."""
    r = sets.request("dev150", index)
    case = dict(controllers.brief(r, bodies.settings("outboard155", "broad")), camera_mount=controllers.MOUNT)
    seed = conditions.hidden(sets.salt("dev150"), r, "camera")
    one, two = controllers.picture(case, r["room"], seed), controllers.picture(case, r["room"], seed, second=True)
    _, m, v, _, _ = hardware.build(settings(case, r["room"]), stub_plan())
    out = []
    for cam, im, s in ((two[0], two[1], seed), (two[2], two[3], seed + 1000003)):
        true = depth.Synthetic(cam, s, drop=-1., noise=0.)
        clean = true.read(m, v)
        ok = (im > 0) & (clean > 0)
        z = clean[ok] * 1e-3
        out.append(dict(eye_off_mm=np.round(1e3 * (true.origin - np.array(cam.eye)), 2).tolist(), noise_mm_at_1m=round(float(np.std((im[ok].astype(float) - clean[ok]) / (.5 + .5 * z * z))), 2),
                        lost=round(float(1 - ok.sum() / (clean > 0).sum()), 3)))
    same = np.array_equal(one[1], two[1]) and two[2] == see.second() and not set(vars(two[2])) - {"eye", "look", "width", "height", "f", "up", "axes", "rays"}
    print(index, r["task"], r["cell"], "first frame unchanged and second calibration nominal:", same, out)
    return case, r["room"], two


def believed(index, case, room, two):
    """Numbers of the believed room that are bit for bit those of the true one and are neither round nor the default of the category."""
    with patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=room)):
        plan = controllers.camera(case, *two, cabinet=True, rears=True, second=True)
    if plan.believed is None:
        return print("   ", plan.refusal, plan.info)
    usual = leaks._numbers(home_layout.nominal(case["task"]))
    true = [x for x in leaks._numbers(room) if round(x, 3) != x and min(abs(x - y) for y in usual) > 1e-12]
    hits = [x for x in leaks._numbers(plan.believed) if true and min(abs(x - y) for y in true) <= 1e-12]
    print("    cabinet", plan.info["seen"]["cabinet"], "true overhang, under", room.get("overhang"), room.get("under"), "| numbers of the true room:", len(true), "of them in the believed room:", hits)
    return len(hits)


if __name__ == "__main__":
    n = [believed(i, *frames(i)) for i in range(30)]
    print("requests with an exact true number in the believed room:", sum(bool(x) for x in n), "of", len(n), "| not seen:", n.count(None))
