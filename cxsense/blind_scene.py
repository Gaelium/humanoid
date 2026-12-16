"""cxblind01 simulator side. Distinct D loops on a common shell and saved depth pairs."""
from contextlib import contextmanager
from math import cos, radians, sin
import tempfile
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

from robot import depth, home, home_room, home_view

from . import angles, optics, raybench, raygeometry, study, transfer_checks

PROFILES = ("stock", "lower")
SIGNS = (-18, 18)
POSTS = {"R": "right", "R2": "right", "L": "left"}
NAMES = tuple("handle"+str(i) for i in range(4))
EPS = 1.e-8


def chain(room, profile, sign):
    """Local mug frame. Retain the visual shell's taper and nominal sign."""
    if profile not in PROFILES or sign not in SIGNS or room["item"] != "mug":
        raise ValueError("Expected a registered mug")
    a, _, h, _ = room["dims"]
    r = .5*a
    variant = room["shape"] == "variant"
    if profile == "stock":
        heights = (.18, .24, .62, .79, .80)
        radii = (r, r+.035, r+.043, r+.035, r)
    else:
        heights = (.12, .16, .41, .52, .54)

        def root(t):
            return r*(1.-(.13 if variant else 0.)*(1.-(h*t-.004)/(h-.004)))-.001

        radii = (root(.12), r+.025, r+.031, r+.025, root(.54))
    unit = (-1 if variant else 1)*np.array([cos(radians(sign)), sin(radians(sign))])
    return [(*tuple(rad*unit), h*t) for rad, t in zip(radii, heights, strict=True)]


@contextmanager
def loop(profile, sign):
    """Use only in the simulator or scorer, never during command selection."""
    original = home_room.vessel

    def vessel(room):
        parts = original(room)
        if [ET.fromstring(x).get("name") for x in parts[-4:]] != list(NAMES):
            raise ValueError("The ordinary D-loop topology changed")
        points = chain(room, profile, sign)
        rods = [home_room.rod(name, a, b, .006, home_room.BERRY)
                for name, a, b in zip(NAMES, points[:-1], points[1:], strict=True)]
        return parts[:-4]+rods

    with patch.object(home_room, "vessel", vessel):
        yield


def identity(xml, state):
    """Strip exactly the four D-loop geoms to verify identical non-loop geometry."""
    tree = ET.fromstring(xml)
    body = tree.find(".//body[@name='article']")
    for name in NAMES:
        geom, = body.findall(f"geom[@name='{name}']")
        body.remove(geom)
    return dict(model=study.digest(xml.encode()), shell=study.digest(ET.tostring(tree)),
                state=home.state_hash(state), robot=transfer_checks.robot_xml(xml))


def save(directory, pair):
    directory.mkdir(exist_ok=True)
    if directory.is_symlink():
        raise ValueError("Redirected archive")
    images = np.stack([[frames[k].image for k in POSTS] for frames in pair])
    with tempfile.NamedTemporaryFile(dir=directory, prefix="paired-", suffix=".npy", delete=False) as f:
        np.save(f, images, allow_pickle=False)
    path = directory/f.name
    return dict(file=path.name, sha256=study.digest(path.read_bytes()))


def load(directory, entry):
    ref = entry["archive"]
    path = directory/ref["file"]
    if (path.name != ref["file"] or directory.is_symlink() or path.is_symlink() or path.suffix != ".npy"
            or study.digest(path.read_bytes()) != ref["sha256"]):
        raise ValueError("Changed archive")
    images = np.load(path, allow_pickle=False)
    cam = home_view.calibration("right")
    if images.shape != (2, 3, cam.height, cam.width) or images.dtype != np.uint16:
        raise ValueError("Wrong exposure shape")
    result = []
    for i, stack in enumerate(images):
        frames = {k: optics.Frame(home_view.calibration(post), data)
                  for (k, post), data in zip(POSTS.items(), stack, strict=True)}
        if {k: v.digest for k, v in frames.items()} != entry["cases"][i]["images"]:
            raise ValueError("Changed optical pair order")
        result.append(frames)
    return result


def match(info, depths, aliases):
    """Only an in-range first-hit ambiguity survives this test. Dropout is insufficient."""
    records = []
    for key in ("R", "L"):
        a, b = [d[key] for d in depths]
        valid = (a > .28) & (a < 3.)
        other = (b > .28) & (b < 3.)
        error = float(abs(a[valid & other]-b[valid & other]).max(initial=0.))
        hit = [r["views"][key]["hits"] for r in info]
        masks = int(np.count_nonzero(valid != other))
        records.append(dict(different=masks, max_m=error, hits=hit,
                            occluded=not any(hit) and masks == 0 and error <= EPS))
    right, left = records
    return dict(hidden=right["occluded"] and aliases["R"] and aliases["R2"], aliases=aliases,
                right=right, left=left)


def capture(renderer, case, world, profile, sign):
    with loop(profile, sign):
        _, m, v, xml = home_view.initial(case, world)
    original = identity(xml, v)
    handle = np.zeros(m.ngeom, dtype=bool)
    handle[[m.geom(n).id for n in NAMES]] = True
    views, frames, z = {}, {}, {}
    for key in ("R", "L"):
        seed = case["seed"]+(13571 if key == "L" else 0)
        sensor = depth.Synthetic(home_view.calibration(POSTS[key]), seed)
        vectors = np.ascontiguousarray(sensor.vec)
        cpu, gpu, cost = raybench.matched(renderer, m, v, sensor, vectors, (sign < 0) == (key == "R"))
        result = raybench.compare(sensor, handle, cpu, gpu)
        z[key] = gpu.distance*sensor.cos
        good = (z[key] > .28) & (z[key] < 3.)
        hit = good & handle[gpu.geometry.clip(min=0)]
        slots = ("R", "R2") if key == "R" else ("L",)
        exact, measured = {}, {}
        for slot in slots:
            which = "R2" if slot == "R2" else "R"
            a, b = [raygeometry.exposure(sensor, cast.distance, seed, which, "nominal")
                    for cast in (cpu, gpu)]
            exact[slot] = a.digest == b.digest
            measured[slot] = int(np.count_nonzero(hit & (b.image.ravel() != 0)))
            frames[slot] = b
        ok = (all(exact.values()) and result["different_mask"] == result["different_article"] == 0
              and result["max_m"] <= EPS)
        views[key] = dict(result, **cost, exact=exact, measured=measured, hits=int(hit.sum()), matched=ok)
    if original != identity(xml, v):
        raise ValueError("Camera changed the scene")
    record = dict(**original, sign=sign, views=views, images={k: f.digest for k, f in frames.items()})
    return record, frames, z


def render(renderer, directory, layout, profile):
    case, world = angles.scene(layout, 0)
    rows = [capture(renderer, case, world, profile, sign) for sign in SIGNS]
    records, pair, depths = zip(*rows, strict=True)
    if (records[0]["model"] == records[1]["model"]
            or any(records[0][k] != records[1][k] for k in ("shell", "state", "robot"))):
        raise ValueError("Both headings require one common shell and reset")
    aliases = {k: pair[0][k].digest == pair[1][k].digest for k in POSTS}
    return dict(layout=layout, profile=profile, seed=case["seed"], cases=records,
                archive=save(directory, pair), **match(records, depths, aliases))
