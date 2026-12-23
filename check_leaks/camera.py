"""The camera frame: what goes in, what comes out, which scene it shows, and whether its noise knows the error seed.

    python -m simq smoke --entry check_leaks.camera:one --params '{"indices": [1, 3, 8]}'
"""
import copy

import numpy as np

from score import conditions, controllers, sets

from .state import State


def clean(r, errors=None):
    """The same view without pose error, dropout and range noise, of the scene as it was or as it is after the shift."""
    from fable import hardware
    from fable.world import settings, stub_plan
    from robot import depth, home_view
    case, room = dict(controllers.brief(r, {}), camera_mount=controllers.MOUNT), r["room"]
    if errors is None:
        _, m, v, _, _ = hardware.build(settings(case, room), stub_plan())
    else:
        world = errors.world(room)
        with conditions.scene(errors, room, world):
            _, m, v, _, _ = hardware.build(settings(case, world), stub_plan())
    return depth.Synthetic(home_view.calibration(controllers.MOUNT), 0, drop=0., shift=0., rotation=0., noise=0.).read(m, v)


def frame(r, seed, errors=None):
    case = controllers.brief(r, {})
    case["camera_mount"] = controllers.MOUNT
    room = r["room"]
    if errors is None:
        return controllers.picture(case, room, seed)
    world = errors.world(room)
    with conditions.scene(errors, room, world):
        return controllers.picture(case, world, seed)


def seeds():
    """All 150 requests of dev150: the four hidden seeds, and what the error and the camera streams draw first."""
    salt, cases = sets.salt(sets.DEV), sets.read(sets.DEV)["cases"]
    s = {k: [conditions.hidden(salt, dict(set=sets.DEV, index=i), k) for i in range(len(cases))] for k in ("errors", "robot", "readings", "camera")}
    e = [conditions.Errors(conditions.CONDITIONS["firstbuild"], x) for x in s["errors"]]
    drawn = dict(cos=[np.cos(x.angle) for x in e], sin=[np.sin(x.angle) for x in e], **{f"zero{k}": [x.zero[k] for x in e] for k in range(12)})
    camera = np.array([np.random.default_rng([x, 153]).uniform(-1, 1, 6) for x in s["camera"]])
    own = np.array([np.random.default_rng([x, 9001]).uniform(-1, 1, 12) for x in s["robot"]])
    read = np.array([np.random.default_rng([x, 20261222]).normal(size=12) for x in s["readings"]])
    worst = {}
    for name, other in (("camera", camera), ("robot", own), ("readings", read)):
        c = [abs(np.corrcoef(d, o)[0, 1]) for d in drawn.values() for o in other.T]
        worst[name] = [float(max(c)), len(c), float(np.mean(np.array(c) > .160))]      # .160: 5 % level for 150 pairs
    rng, count = np.random.default_rng(7), lambda d, o: sum(abs(np.corrcoef(a, b)[0, 1]) > .160 for a in d for b in o.T)
    d = [np.array(x) for x in drawn.values()]
    real, chance = count(d, camera), []
    for _ in range(300):                            # the same draws, with the requests of the camera shuffled
        chance.append(count(d, camera[rng.permutation(len(cases))]))
    worst["camera_by_chance"] = dict(pairs_over=int(real), shuffled_mean=float(np.mean(chance)), shuffled_at_least_as_many=float(np.mean(np.array(chance) >= real)))
    flat = [x for v in s.values() for x in v]
    public = {c["seed"] for c in cases}
    raw = np.array([s[k] for k in s], dtype=float)
    return dict(requests=len(cases), seeds=len(flat), different=len(set(flat)), equal_to_a_request_seed=len(public & set(flat)),
                correlation_of_seeds=np.abs(np.corrcoef(raw) - np.eye(4)).max().item(), worst_correlation=worst)


def one(p):
    out = []
    salt = sets.salt(sets.DEV)
    for i in p["indices"]:
        r = sets.request(sets.DEV, i)
        seed = conditions.hidden(salt, r, "camera")
        cal, image = frame(r, seed)
        _, again = frame(r, seed)
        e = conditions.Errors(conditions.CONDITIONS["firstbuild"], conditions.hidden(salt, r, "errors"))
        _, moved = frame(r, seed, e)
        _, other = frame(r, seed + 1)
        both = (image > 0) & (moved > 0)
        before, after = clean(r), clean(r, e)
        near = {}
        for name, z in (("scene before the shift", before), ("scene after the shift", after)):
            ok = (image > 0) & (z > 0)
            near[name] = [float(np.median((image.astype(int) - z)[ok])), float(np.median(np.abs(image.astype(int) - z)[ok]))]
        z = State(dict(calibration=cal, image=image))
        out.append(dict(index=i, task=r["task"], cell=r["cell"], calibration=copy.deepcopy(cal.__dict__), types=z.types, dtype=str(image.dtype), own=image.base is None,
                        same_seed_same_picture=bool((again == image).all()), pixels=int((image > 0).sum()),
                        differs_from_shifted_scene=[int((image != moved).sum()), float(np.abs(image.astype(int) - moved)[both].mean())],
                        differs_with_another_noise_seed=int((image != other).sum()), mm_from_clean_view_median_and_median_abs=near))
    return dict(frames=[{k: (v if k != "calibration" else {a: np.asarray(b).ravel()[:12].tolist() for a, b in v.items()}) for k, v in z.items()} for z in out], seeds=seeds())
