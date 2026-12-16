"""Public development draws for paired household comparisons.

The same design can later receive frozen high-entropy input blocks from
a separate evaluator. No key loading, discovery or final split here.
"""
from dataclasses import dataclass
from hashlib import sha256
import json
from math import hypot, pi

from robot import home_layout as layout

CELLS = ("same", "room", "item", "both")
TASKS = layout.FULL + layout.SOFT
VERSION = "cxrooms01"
ROOM_TYPES = ("open", "corner", "galley", "low-return")
ROUND = (*layout.DISHES, "rack", "sink", "shelf", "palmbrush")


def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def fingerprint(obj):
    return sha256(canonical(obj)).hexdigest()


@dataclass(frozen=True)
class Stream:
    """Named, independent fields avoid coupling between draws or loop order."""
    root: bytes

    def word(self, field):
        digest = sha256(self.root+b"/"+field.encode("ascii")).digest()
        return int.from_bytes(digest[:8], "big") >> 12

    def u(self, field, lo, hi):
        return round(lo+(hi-lo)*(self.word(field)/2**52), 7)

    def choice(self, field, options):
        return options[(self.word(field)*len(options)) >> 52]

    def branch(self, field):
        return Stream(sha256(self.root+b"/"+field.encode("ascii")).digest())


def development(block):
    """Public fixture only, with no reserved entropy input."""
    if type(block) is not int or not 0 <= block < 16:
        raise ValueError("Use public development blocks 0 through 15")
    return Stream(sha256(f"{VERSION}/development/{block}".encode()).digest())


def article(task, root, changed):
    sensor = root.branch("article/"+task+("/changed" if changed else "/familiar"))
    a, b, h, m = layout.DIMS[task]
    if changed:
        s = sensor.choice("size", ((.805, .917), (1.11, 1.232)))
        scale = sensor.u("across", *s)
        aspect = sensor.u("aspect", .89, 1.12)
        ratio = sensor.u("vertical", .78, 1.165)
        density = sensor.u("weight", .74, 1.36)
        material, mu = sensor.choice("finish", (("slippery", (.21, .41)), ("grippy", (.78, .98))))
    else:
        scale = sensor.u("across", .965, 1.045)
        aspect = sensor.u("aspect", .97, 1.03)
        ratio = sensor.u("vertical", .96, 1.04)
        density = sensor.u("weight", .92, 1.08)
        material, mu = "dry", (.50, .74)
    width = a*scale
    depth = width if task in ROUND else b*scale*aspect
    if task in ("bin", "towel", "pile"):
        # Cap the support envelope independently of the sampled room.
        width, depth = min(width, 1.13*a), min(depth, 1.12*b)
    mm = m*density if task in layout.FURNITURE else m*density*width*depth/(a*b)
    yaw = sensor.u("yaw", -pi, pi) if changed else sensor.u("yaw", -.18, .18)
    if task in layout.FURNITURE:
        yaw = 0.
    if task == "bin":
        yaw = sensor.u("bin-angle", -.37, .37) if changed else 0.
    result = dict(dims=[round(v, 7) for v in (width, depth, h*ratio, mm)],
                  mu=sensor.u("mu", *mu), material=material, yaw=yaw,
                  shape="variant" if changed else "standard")
    if changed and task in (*layout.DISHES, "rack", "sink"):
        limits = {"plate": (.805, .915), "bowl": (.59, .73)}.get(task, (.805, .95))
        result.update(facets=sensor.choice("sides", (14, 18, 22, 24)),
                      base_fraction=sensor.u("bottom", *limits))
    if task == "palmbrush":
        result.update(brush_k=sensor.u("bristles", 1400., 3100.) if changed else 2450.)
    result["item_id"] = fingerprint(result)[:24]
    return result


def nearby(task, s, changed, lip):
    """Ordinary fixed canisters. No dependence on the realized object or grasp."""
    if task in (*layout.FURNITURE, *layout.SOFT):
        return []
    count = s.choice("clutter", (1, 2)) if changed else s.choice("clutter", (0, 1))
    sign = s.choice("edge", (-1, 1))
    if task in ("sink", "rack"):
        return [[round(sign*(-1)**j*s.u(f"dx{j}", .089, .133), 7),
                 s.u(f"dy{j}", -.365, -.265), lip] for j in range(count)]
    span = (.281, .318) if task == "bin" else (.163, .213)
    return [[s.u(f"dx{j}", -.094, .107),
             round(sign*(-1)**j*s.u(f"dy{j}", *span), 7), 0.] for j in range(count)]


def furnishing(task, root, changed, layout_index):
    """One common household profile, plus an independent workstation per family."""
    home = root.branch("home/"+("changed" if changed else "familiar"))
    s = home.branch(task)
    style = ROOM_TYPES[1+layout_index % 3] if changed else ROOM_TYPES[0]
    side = home.choice("handedness", (-1, 1))
    aisle = home.u("aisle", 1.21, 1.43) if changed else home.u("aisle", 1.54, 1.86)
    cabinet = home.u("height", .865, .971) if changed else home.u("height", .735, .826)
    depth = home.u("depth", .677, .759) if changed else home.u("depth", .647, .727)
    front = s.u("standoff", .324, .386)
    drive = s.u("approach", .182, .466)
    reach = s.u("reach", .307, .424) if changed else s.u("reach", .21, .286)
    z = cabinet
    y = s.u("lateral", .101, .184)
    lip = s.u("rim", .069, .132)
    if task == "sink":
        lip = s.u("basin-depth", .167, .231) if changed else s.u("basin-depth", .119, .16)
        z = cabinet-lip
    if task == "rack":
        lip = s.u("rail", .089, .177) if changed else s.u("rail", .062, .089)
        z = s.u("basket", .358, .508) if changed and layout_index % 2 == 0 else s.u("basket", .615, .743)
    if task in layout.FURNITURE:
        reach = s.u("recess", .201, .314)
        z = (cabinet-s.u("drop", .13, .23) if task == "drawer"
             else cabinet+s.u("rise", .135, .321))
    if task == "shelf":
        reach = max(.26, reach)
        z = cabinet+s.u("shelf", .136, .41)
    if task in ("bin", *layout.SOFT):
        reach = .338 if task in layout.SOFT else max(reach, .234)
        y = s.u("offset", -.035, .035)
        if task == "sock":
            z = 0.
    wall = round(front+depth, 7)
    neighbors = nearby(task, s, changed, lip)
    result = dict(layout=style, x=round(front+reach, 7), y=y, z=round(z, 7),
                  aisle=aisle, front=front, wall=wall, drive=drive,
                  floor_mu=home.u("support", .235, .6), tire=home.u("tire", .43, .79),
                  pull=s.u("pull", 2.0, 5.8) if task == "drawer" else s.u("pull", .22, .55),
                  lip=lip, headroom=s.u("opening", .187, .238) if changed else s.u("opening", .256, .36),
                  neighbors=neighbors, clutter=len(neighbors), skirt=0)
    if changed:
        sides = []
        for j in range(2 if style == "galley" else 1):
            # Coordinates are world positions and stay fixed when the chassis moves.
            near = drive+front-home.u(f"extension{j}", .071, .247)
            far = drive+wall-.35
            height = (home.u("low", .29, .508) if style == "low-return"
                      else home.u(f"top{j}", .777, 1.325))
            sides.append(dict(sign=side*(-1)**j, start=round(near, 7), end=round(far, 7),
                              height=height, clear=round(aisle*.5-.019, 7)))
        result["observed_sides"] = sides
        if task not in (*layout.FURNITURE, *layout.SOFT, "shelf"):
            result.update(overhang=home.u("upper", .189, .356),
                          under=home.u("under", .384, .581))
    result["room_id"] = fingerprint(result)[:24]
    return result


def case(task, block, cell):
    if task not in TASKS or cell not in CELLS:
        raise ValueError("Unknown development task or stratum")
    root = development(block)
    scene = dict(item=task, **furnishing(task, root, cell in ("room", "both"), block),
                 **article(task, root, cell in ("item", "both")))
    # Positive JSON-exact stream IDs. Hold stochastic controls fixed within the quartet.
    seed = (1 << 52) + root.word("noise/"+task)
    return dict(batch=VERSION, split="development", block=block, cell=cell, task=task,
                seed=seed, scene=scene, scene_sha256=fingerprint(scene))


def soft_margins(d):
    if d["item"] not in layout.SOFT:
        raise ValueError("Expected laundry")
    # Bound arbitrary planar orientation and the offset pieces of a pile.
    a, b, _, _ = d["dims"]
    radius = .5*hypot(a, b)
    if d["item"] == "pile":
        radius += .036
    if d["item"] == "sock":
        return [d["x"]-radius, d["wall"]-.096-d["x"]-radius,
                d["aisle"]*.5-.019-abs(d["y"])-radius]
    return [d["x"]-d["front"]-radius, d["wall"]-d["x"]-radius,
            min(.66, .5*d["aisle"]-.030)-abs(d["y"])-radius]
