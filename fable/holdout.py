"""Fresh held-out rooms of the Fable line, written in the inherited scene language.

``fresh(task, seed, family)`` returns one complete room dictionary of the shape
``robot.home_holdout.unseen`` returns, so the unchanged Codex controller and
the Fable planner can both be given exactly the same scene (``fable.cohort``).
The article comes from the inherited item stream (standard or "variant");
every room field is redrawn here from one of five household room families
that the G7 rooms ("open", "return", "alcove") do not contain.

The generator is blind to every controller: a draw is admitted on structure
only (``admit``), never on a plan, a reach test or a success rate. A rejected
draw is redrawn with the next sub-seed and the count is stored in the room
under ``fx_redraws``. Units are m, kg, radians. Room frame: x forward from
the parked base, y to the left; world x = room x + ``drive``.

    python -m fable.holdout --name fxNAME --per-task 100 --seed0 53200000 --created 2026-12-31
"""
import argparse
import hashlib
import json
from math import cos, hypot, sin
from pathlib import Path

import numpy as np

from robot import home_domain as domain
from robot import home_holdout as inherited
from robot import home_layout as layout
from robot import home_motion as motion

FAMILIES = ("kitchen", "island", "narrow", "lowhigh", "sidepanel")
TASKS = layout.FULL
# (family, task) pairs the scene language cannot express in an ordinary way.
EXCLUDED = {
    ("kitchen", "shelf"): "a wall unit over a shelf bay is not a kitchen run (the inherited cohort excludes it too)",
    ("lowhigh", "sink"): "plumbing fixes sink rims near 0.75-0.95 m; a 0.5 m or 1.1 m sink is not an ordinary home",
}
STREAM = 5309            # constant of this generator in every random stream
SEED_MIN = 53100000      # G7 used 12420000-12423999
MAX_REDRAWS = 200
DECIMALS = 7

CANISTER = .029          # radius of the inherited 58 mm canister (0.124 m tall)
TALL = .124
CLEAR = .025             # scored placement tolerance (robot.home.Task "place")
PAD = .004               # facet corners and rounding beyond the inherited bounding radius
LIFT = (.17, 1.30)       # carriage travel of the machine
AISLE_MIN = .929         # inherited minimum (robot.home_domain.generate)
BODY_HALF = .4455        # narrowest inherited clear half-width: 0.929/2 - 0.019 (partition half thickness)
# Stowed machine at the start (robot.home_motion.stowed, design outboard155), measured from the
# compiled inherited model: elbows reach |y| 0.631 between z 1.185 and 1.369, nothing beyond x 0.26.
STOW_HALF, STOW_FRONT = .631, .26
TOP_RISE = {"drawer": .115 + .046, "cupboard": .293 + .046}   # handle to the top of the lintel
FORE = {"sink": .184, "rack": .184, "shelf": .241, "plate": .203, "bowl": .203, "bin": .203}
AFT = {"sink": .234, "rack": .234, "plate": .218, "bowl": .218, "bin": .218}


def applies(task):
    return tuple(f for f in FAMILIES if (f, task) not in EXCLUDED)


def _plain(v):
    if isinstance(v, (bool, str)) or v is None:
        return v
    if isinstance(v, (float, np.floating)):
        return round(float(v), DECIMALS)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_plain(x) for x in v]
    raise TypeError(type(v))


def item(task, seed, variant):
    """The inherited article: ``home_holdout.unseen(task, seed, "item" or "same")`` without its room change.

    Written out instead of called because ``fable.cohort.install`` replaces that function in a process
    that serves a frozen cohort; ``fable/tests/test_holdout.py`` checks equality with the original.
    """
    d = domain.generate(task, seed, "item" if variant else "same")
    j = layout.ALL.index(task)
    if variant:
        rng = np.random.default_rng([seed + 700000, j, 2731])
        if task in (*layout.DISHES, "rack", "sink"):
            d["facets"] = int(rng.choice([12, 20]))
            limits = {"bowl": (.66, .745), "plate": (.815, .88)}.get(task, (.774, .846))
            d["base_fraction"] = rng.uniform(*limits)
        if task == "palmbrush":
            d["brush_k"] = rng.uniform(1550., 3350.)
    d["cohort"] = "unseen1"
    return {k: round(float(v), DECIMALS) if isinstance(v, (float, np.floating)) else v for k, v in d.items()}


def radius(d):
    """Bounding radius of the article in plan, as ``home_holdout.structural_margins`` uses it."""
    k = d["item"]
    a, b = d["dims"][:2]
    if k == "mug":
        return .5 * a + .049
    if k in (*layout.DISHES, "shelf", "palmbrush", "sink", "rack"):
        return .52 * a
    if k == "spoon":
        return hypot(.525 * a, .78 * b)
    return .5 * hypot(a, b)


def halves(d):
    """Axis-aligned half extents of the resting article, as ``home_domain.support`` uses them."""
    w, b = d["dims"][:2]
    if d["item"] in (*layout.DISHES, "rack", "sink", "shelf", "palmbrush"):
        return .51 * w, .51 * w
    u, v = abs(cos(d["yaw"])), abs(sin(d["yaw"]))
    return .5 * (u * w + v * b), .5 * (u * b + v * w)


def goal(d):
    """Scored destination of the article origin in the room frame, and the scored turn."""
    point, turn = motion.destination(d)
    return [float(v) for v in point], float(turn)


def half_width(d):
    return min(.66, .5 * d["aisle"] - .03)


def fixtures(d):
    """Boxes (name, x0, x1, y0, y1, z0, z1) of the task's own furniture in the room frame."""
    k = d["item"]
    x, y, z = d["x"], d["y"], d["z"]
    front, wall = d["front"], d["wall"]
    out = []
    if k == "shelf":
        h = d["headroom"]
        out.append(("upper_shelf", front + .05, wall, y - .295, y + .295, z + h, z + h + .032))
        for i in (-1, 1):
            out.append((f"shelf_side{i}", front + .05, wall, y + i * .28 - .013, y + i * .28 + .013, z, z + h))
    if k in ("sink", "rack"):
        r = d["lip"]
        out.append(("draining_board", front, wall, y - .485, y - .177, z, z + r))
        if k == "sink":
            for j in (-1, 1):
                out.append((f"lip_x{j}", x + .163 * j - .008, x + .163 * j + .008, y - .173, y + .173, z, z + r))
                out.append((f"lip_y{j}", x - .155, x + .155, y + .165 * j - .008, y + .165 * j + .008, z, z + r))
            out.append(("tap", x + .168, x + .206, y + .097, y + .135, z - .019, z + .339))
            out.append(("spout", x + .003, x + .206, y + .101, y + .131, z + .305, z + .335))
        else:
            # Rails are treated as walls down to the surface: nothing is placed under a rail.
            for j in (-1, 1):
                u, v = x + .155 * j, y + .153 * j
                out.append((f"basket_x{j}", u - .004, u + .004, y - .157, y + .157, z, z + r + .004))
                out.append((f"basket_y{j}", x - .159, x + .159, v - .004, v + .004, z, z + r + .004))
                for n in range(4):
                    u = x - .117 + .078 * n
                    lo, hi = sorted((y + j * .092, y + j * .094))
                    out.append((f"tine{j}_{n}", u - .004, u + .019, lo - .004, hi + .004, z - .004, z + r + .022))
    if k in layout.FURNITURE:
        h = TOP_RISE[k]
        out.append(("frame", x + .064, wall, y - .495, y + .305, 0., z + h))
        # Volume the front, tray or door sweeps through while it opens.
        if k == "drawer":
            out.append(("travel", x - .222 - .013, x + .073, y - .24, y + .24, z - .096, z + .096))
        else:
            out.append(("travel", x + .064 - .37, x + .073, y - .321, y + .048, z - .278, z + .278))
    return out


def panels(d):
    """Side panels of the room as (sign, face y, x0, x1, height) in the room frame."""
    return [(w["sign"], w["sign"] * w["clear"], w["start"] - d["drive"], w["end"] - d["drive"], w["height"])
            for w in d.get("observed_sides", ())]


def span(d):
    """Lateral interval occupied by the article, its destination and the task's own furniture."""
    r = radius(d) + PAD
    g, _ = goal(d)
    ys = [d["y"] - r, d["y"] + r, g[1] - r, g[1] + r]
    for _, _, _, y0, y1, _, _ in fixtures(d):
        ys.extend((y0, y1))
    return min(ys), max(ys)


def _gap(cx, cy, x0, x1, y0, y1):
    """Distance from a point to a rectangle in plan (0 inside)."""
    return hypot(max(x0 - cx, 0., cx - x1), max(y0 - cy, 0., cy - y1))


def _level(d, cx, cy):
    """Height of the support under a canister at (cx, cy) above z, or None if it straddles the draining board."""
    if d["item"] in ("sink", "rack"):
        y = d["y"]
        reach = CANISTER + .002
        box = (d["front"], d["wall"], y - .485, y - .177)
        if box[0] + reach <= cx <= box[1] - reach and box[2] + reach <= cy <= box[3] - reach:
            return d["lip"]
        if _gap(cx, cy, *box) < reach:
            return None
        if d["item"] == "sink" and abs(cx - d["x"]) < .171 and abs(cy - y) < .173:
            return .001    # the basin plate
    return 0.


def _corridor(d):
    """Strip the scored scrubbing stroke may use: 0.12 m of travel along x, either way (see notes)."""
    hx, hy = halves(d)
    x, y = d["x"], d["y"]
    return x - hx - .12 - CLEAR, x + hx + .12 + CLEAR, y - hy - CLEAR, y + hy + CLEAR


def canister_reasons(d, p, others=()):
    """Structural objections to one canister ``p = [u, v, level]`` (relative to the article)."""
    k = d["item"]
    x, y, z = d["x"], d["y"], d["z"]
    cx, cy, level = x + p[0], y + p[1], p[2]
    why = []
    if k in layout.FURNITURE:
        return ["the inherited builder draws no canister for furniture"]
    expected = _level(d, cx, cy)
    if expected is None:
        return ["straddles the draining board edge"]
    if abs(expected - level) > 1e-6:
        why.append("level does not match its support")
    reach = CANISTER + .002
    half = half_width(d)
    if not (d["front"] + reach <= cx <= d["wall"] - reach and abs(cy) <= half - reach):
        why.append("hangs off the support")
    keep = radius(d) + CANISTER + CLEAR + PAD
    g, _ = goal(d)
    if hypot(p[0], p[1]) < keep:
        why.append("within tolerance of the article")
    if hypot(cx - g[0], cy - g[1]) < keep:
        why.append("within tolerance of the destination")
    low, high = z + level, z + level + TALL
    for name, x0, x1, y0, y1, z0, z1 in fixtures(d):
        if name == "draining_board":
            continue
        if z0 < high + .004 and z1 > low and _gap(cx, cy, x0, x1, y0, y1) < CANISTER + .003:
            why.append("intersects " + name)
    if k in ("scrubber", "palmbrush") and _gap(cx, cy, *_corridor(d)) < CANISTER:
        why.append("stands in the scrubbing strip")
    for q in others:
        if hypot(p[0] - q[0], p[1] - q[1]) < 2 * CANISTER + .005 and abs(level - q[2]) < TALL:
            why.append("overlaps another canister")
    for sign, face, x0, x1, _ in panels(d):
        if x0 - reach < cx < x1 + reach and sign * (face - cy) < CANISTER + .003:
            why.append("intersects or lies behind a side panel")
    if d.get("overhang") and cx + CANISTER > d["wall"] - d["overhang"] and high + .002 > z + d["under"]:
        why.append("reaches the wall unit")
    return why


def admit(room):
    """(ok, reasons). Structure only: no plan, reach test or controller outcome is consulted."""
    d = room
    k = d["item"]
    why = []
    x, y, z = d["x"], d["y"], d["z"]
    h = d["dims"][2]
    furniture = k in layout.FURNITURE
    half = half_width(d)
    r = radius(d) + PAD
    g, _ = goal(d)
    # Geometry the inherited builder can compile.
    if d["aisle"] < AISLE_MIN:
        why.append("aisle below the inherited minimum")
    if furniture:
        if z - (TOP_RISE[k] - .046) < .02 or d["wall"] - x - .064 < .05:
            why.append("degenerate furniture frame")
    elif z - .145 < .02 or d["wall"] - d["front"] < .16 or half < .10:
        why.append("degenerate worktop")
    if why:
        return False, why
    margins = inherited.structural_margins(d)
    if min(margins) < 0.:
        why.append(f"inherited structural margin {1000. * min(margins):.1f} mm")
    # Lift range: the middle of the article (the handle for furniture), at rest and at the destination.
    for name, level in (("article", z), ("destination", g[2])):
        middle = level + (0. if furniture else .5 * h)
        if not LIFT[0] <= middle <= LIFT[1]:
            why.append(f"{name} outside the lift range")
    if not furniture:
        if k in ("sink", "rack"):
            if y + (.173 if k == "sink" else .157) > half - .002:
                why.append("basin or basket hangs off the support")
        elif not (d["front"] + CLEAR + .01 <= g[0] <= d["wall"] - CLEAR - .01 and abs(g[1]) <= half - CLEAR - .01):
            why.append("destination off the support")
        if k in ("scrubber", "palmbrush"):
            hx, _ = halves(d)
            if max(x - hx - d["front"], d["wall"] - x - hx) < .12:
                why.append("no 0.12 m of worktop for the scrubbing stroke")
    # Canisters.
    neighbors = d.get("neighbors", [])
    if d["clutter"] != len(neighbors):
        why.append("clutter count differs from the neighbour list")
    for j, p in enumerate(neighbors):
        why.extend(f"canister {j} {s}" for s in canister_reasons(d, p, neighbors[:j]))
    # Side panels.
    walls = d.get("observed_sides", [])
    if walls:
        if d.get("other_return") or d.get("skirt") != walls[0]["sign"]:
            why.append("panel keys inconsistent with the inherited convention")
    near = x + .064 if furniture else d["front"]
    for j, (sign, face, x0, x1, height) in enumerate(panels(d)):
        if not (x1 > x0 and height > 0. and sign in (-1, 1)):
            why.append(f"panel {j} degenerate")
            continue
        if sign * face > .5 * d["aisle"] - .019 + 1e-6:
            why.append(f"panel {j} outside the room")
        for name, c in (("article", (x, y)), ("destination", g[:2])):
            if x0 - r < c[0] < x1 + r and sign * (face - c[1]) - r < CLEAR:
                why.append(f"panel {j} within tolerance of the {name}")
        for name, a0, a1, y0, y1, z0, _ in fixtures(d):
            if a0 < x1 and a1 > x0 and z0 < height and sign * face - (y1 if sign > 0 else -y0) < .001:
                why.append(f"panel {j} intersects {name}")
        if abs(face) < STOW_HALF + .03 and x0 + d["drive"] < STOW_FRONT + .01:
            why.append(f"panel {j} overlaps the stowed machine at the start")
        if abs(face) < BODY_HALF - 1e-6 and x0 < near - 1e-6:
            why.append(f"panel {j} stands in the parking width in front of the furniture")
    # Wall unit.
    if d.get("overhang"):
        low = z + d["under"]
        tops = [z + h, g[2] + h, *(z + p[2] + TALL for p in neighbors)]
        tops.extend(z1 for _, x0, x1, _, _, _, z1 in fixtures(d) if x1 > d["wall"] - d["overhang"])
        if low < max(tops) + CLEAR:
            why.append("wall unit within tolerance of what stands below it")
        if any(height > low for _, _, _, _, height in panels(d)):
            why.append("wall unit meets a side panel")
    return not why, why


def _canisters(d, rng, count):
    """Uniform admissible positions in a window around the article and its destination."""
    placed = []
    if d["item"] in layout.FURNITURE:
        return placed
    g, _ = goal(d)
    reach = radius(d) + CANISTER + .20
    xs = (min(d["x"], g[0]) - reach, max(d["x"], g[0]) + reach)
    ys = (min(d["y"], g[1]) - reach, max(d["y"], g[1]) + reach)
    for _ in range(count):
        for _ in range(400):
            cx, cy = rng.uniform(*xs), rng.uniform(*ys)
            level = _level(d, cx, cy)
            if level is None:
                continue
            p = [round(cx - d["x"], DECIMALS), round(cy - d["y"], DECIMALS), round(level, DECIMALS)]
            if not canister_reasons(d, p, placed):
                placed.append(p)
                break
    return placed


def _draw(task, seed, family, sub):
    j = layout.ALL.index(task)
    variant = bool(seed & 1)
    option = (seed >> 1) & 1
    d = item(task, seed, variant)
    rng = np.random.default_rng([seed, j, STREAM, FAMILIES.index(family), sub])
    nominal = layout.nominal(task)
    furniture = task in layout.FURNITURE
    r = radius(d)
    hx, _ = halves(d)
    # Fields that are not a family feature: the union of the inherited ranges.
    front = rng.uniform(.30, .37)
    drive = rng.uniform(.16, .48)
    lip = rng.uniform(.085, .208)
    headroom = rng.uniform(.163, .36)
    tire = rng.uniform(.42, .80)
    floor_mu = rng.uniform(.22, .64)
    pull = nominal["pull"] * rng.uniform(.62, 1.34)
    y = nominal["y"] + rng.uniform(-.055, .055) - (.038 if furniture else 0.)
    # Height of the top the family describes, then the inherited z of the task.
    rise = lip if task in ("sink", "rack") else TOP_RISE.get(task, 0.)
    label = ""
    if family == "kitchen":
        z = rng.uniform(.85, .95) - rise
    elif family == "island":
        z = rng.uniform(.70, .78) - rise
    elif family == "lowhigh":
        label = "high" if option else "low"
        top = rng.uniform(1.00, 1.20) if option else rng.uniform(.45, .60)
        # For a drawer or door the family height is the handle itself.
        z = top if furniture else top - rise
    else:
        z = nominal["z"] + rng.uniform(-.065, .062)
    if family == "narrow":
        aisle = rng.uniform(.93, 1.0)
        if furniture:
            free = .5 * aisle - .421 - .003
            y = rng.uniform(max(.052, .095 - free), min(.162, .095 + free))
        if task == "shelf":
            y = rng.uniform(.108, min(.218, .5 * aisle - .325 - .003))
    else:
        aisle = rng.uniform(1.41, 1.96)
    if furniture:
        x = rng.uniform(.46, .805)
        body = {"kitchen": (.50, .62), "island": (.60, 1.00)}.get(family, (.30, .62))
        wall = x + .064 + rng.uniform(*body)
        near = x + .064
    else:
        depth = {"kitchen": (.58, .66), "island": (.80, 1.20)}.get(family, (.45, .70))
        wall = front + rng.uniform(*depth)
        fore = max(FORE.get(task, 0.), max(r, hx) + .012)
        aft = max(AFT.get(task, 0.), max(r, hx) + .012)
        lo, hi = max(.46, front + fore), min(.805, wall - aft)
        x = rng.uniform(lo, hi) if hi > lo else lo
        near = front
    for key in ("other_return", "overhang", "under", "observed_sides"):
        d.pop(key, None)
    d.update(x=x, y=y, z=z, front=front, wall=wall, aisle=aisle, drive=drive, lip=lip, headroom=headroom,
             tire=tire, floor_mu=floor_mu, pull=pull, skirt=0, clutter=0, neighbors=[],
             layout="fx-" + family, room_id=f"fx-{family}-{seed}")
    if family == "kitchen":
        d["overhang"] = rng.uniform(.30, .37)
        d["under"] = rise + rng.uniform(.42, .60)
    d = _plain(d)
    if family == "narrow":
        first = 1 if option else -1
        label = "left-first" if option else "right-first"
        start = d["drive"] + near - rng.uniform(0., .156)
        d["observed_sides"] = [dict(sign=s, start=start, end=d["drive"] + d["wall"], height=2.,
                                    clear=.5 * d["aisle"] - .019) for s in (first, -first)]
        d["skirt"] = first
    if family == "sidepanel":
        side = 1 if option else -1
        label = "left" if option else "right"
        clearance = rng.uniform(.03, .30)
        height = rng.uniform(1.40, 2.00)
        proud = rng.uniform(-.10, .156)
        lo, hi = span(d)
        reach = max(.10, (hi if side > 0 else -lo) + clearance)
        if furniture:
            reach = max(reach, BODY_HALF)
        reach = min(reach, .5 * d["aisle"] - .019)
        g, _ = goal(d)
        cover = min(d["x"], g[0]) - r - .03
        if furniture:
            cover = d["x"] - .222 - .03
        start = min(near - proud, cover)
        if reach < BODY_HALF:
            start = max(start, near)
        d["observed_sides"] = [dict(sign=side, start=d["drive"] + start, end=d["drive"] + d["wall"],
                                    height=height, clear=reach)]
        d["skirt"] = side
    d = _plain(d)
    count = 0 if furniture else int(rng.integers(0, 4 if family in ("kitchen", "island") else 3))
    d["neighbors"] = _canisters(d, rng, count)
    d["clutter"] = len(d["neighbors"])
    d["fx_option"] = label
    # Canisters drawn for which 400 uniform proposals found no admissible position.
    d["fx_dropped"] = count - d["clutter"]
    return _plain(d)


def fresh(task, seed, family):
    """One admitted room: a pure function of its arguments."""
    if task not in TASKS or family not in FAMILIES:
        raise ValueError("Unknown task or family")
    if (family, task) in EXCLUDED:
        raise ValueError(f"{family} does not apply to {task}: {EXCLUDED[(family, task)]}")
    reasons = []
    for sub in range(MAX_REDRAWS):
        room = _draw(task, seed, family, sub)
        ok, reasons = admit(room)
        if ok:
            room["fx_redraws"] = sub
            return room
    raise RuntimeError(f"No admissible {family} room for {task} {seed}: {reasons}")


def requests(per_task, seed0, tasks=None):
    """Balanced (task, family, seed) list. Consecutive seeds inside a (task, family) block."""
    if seed0 < SEED_MIN:
        raise ValueError(f"seed0 must be at least {SEED_MIN}")
    out = []
    for task in tasks or TASKS:
        t = TASKS.index(task)
        families = applies(task)
        each, extra = divmod(per_task, len(families))
        if each + 1 > 996:
            raise ValueError("At most 996 requests per task and family")
        for q, family in enumerate(families):
            f = FAMILIES.index(family)
            # The two low bits of the seed select the item stream and the family option:
            # rotate the first seed so that a short block still covers all four.
            first = seed0 + 10000 * t + 1000 * f + (t + 3 * f) % 4
            for i in range(each + ((q - t) % len(families) < extra)):
                out.append((task, family, first + i))
    return out


def generator_sha256():
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def assemble(name, per_task, seed0, created=None, tasks=None):
    """The cohort as a dictionary (nothing is written)."""
    cases = [dict(task=task, cell=family, seed=seed, room=fresh(task, seed, family))
             for task, family, seed in requests(per_task, seed0, tasks)]
    return dict(name=name, created=created, generator_sha256=generator_sha256(), families=list(FAMILIES),
                seed0=seed0, per_task=per_task, cases=cases)


def dumps(z):
    """One case per line, so that a frozen file diffs and hashes predictably."""
    head = {k: v for k, v in z.items() if k != "cases"}
    rows = ",\n".join(json.dumps(c, separators=(",", ":")) for c in z["cases"])
    return json.dumps(head, separators=(",", ":"))[:-1] + ',"cases":[\n' + rows + "\n]}\n"


def build(name, per_task, seed0, created=None, tasks=None, overwrite=False):
    """Write ``fable/scenes/<name>.json`` and return the cohort."""
    from . import cohort as store

    z = assemble(name, per_task, seed0, created, tasks)
    text = dumps(z)
    target = store.path(name)
    if target.exists() and target.read_text() != text and not overwrite:
        raise FileExistsError(f"{target} exists with other content: a frozen set is never regenerated")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text)
    return z


def statistics(z):
    """Structural statistics only."""
    table = {}
    redraws, margins, clutter, dropped = [], [], [], 0
    for c in z["cases"]:
        row = table.setdefault(c["task"], {})
        row[c["cell"]] = row.get(c["cell"], 0) + 1
        redraws.append(c["room"]["fx_redraws"])
        margins.append(1000. * min(inherited.structural_margins(c["room"])))
        clutter.append(c["room"]["clutter"])
        dropped += c["room"]["fx_dropped"]
    return dict(requests=len(z["cases"]), table=table,
                families={f: sum(row.get(f, 0) for row in table.values()) for f in z["families"]},
                variant=sum(c["room"]["shape"] == "variant" for c in z["cases"]),
                redraws=dict(total=int(sum(redraws)), max=int(max(redraws)),
                             scenes=int(sum(v > 0 for v in redraws))),
                margin_mm=dict(min=round(min(margins), 2), median=round(float(np.median(margins)), 2),
                               max=round(max(margins), 2)),
                canisters={str(n): clutter.count(n) for n in sorted(set(clutter))}, canisters_dropped=dropped,
                options={f: {o: sum(c["cell"] == f and c["room"]["fx_option"] == o for c in z["cases"])
                             for o in sorted({c["room"]["fx_option"] for c in z["cases"] if c["cell"] == f})}
                         for f in z["families"]})


# Model of the room without the machine and without a planner (tests and audits).

def mjcf(room):
    from robot import home_room

    return ('<mujoco model="fxroom"><compiler angle="radian" autolimits="true"/>'
            '<option gravity="0 0 -9.81"><flag multiccd="enable"/></option><worldbody>'
            '<geom name="floor" type="plane" size="4 4 .1"/>'
            + home_room.room(room) + home_room.furnishing(room) + home_room.article(room)
            + "</worldbody></mujoco>")


ADDED = ("neighbor", "observed_side", "upper_unit")
OWN = ("upper_shelf", "shelf_side", "draining_board", "basin", "lip_", "tap", "spout", "basket_", "wire",
       "tine", "sill", "lintel", "side-1", "side1", "inside_back")


def _hull(points):
    """Convex hull of plan points, counter-clockwise (monotone chain)."""
    pts = sorted(set(map(tuple, np.round(points, 9))))
    if len(pts) < 3:
        return pts

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0.:
                out.pop()
            out.append(p)
        return out[:-1]

    return half(pts) + half(pts[::-1])


def _segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / max(1e-18, ax * ax + ay * ay)
    t = min(1., max(0., t))
    return hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def _inside(p, poly):
    return all((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0.
               for a, b in zip(poly, poly[1:] + poly[:1]))


def _apart(first, second):
    """Distance between two convex polygons in plan; negative depth if a vertex of one is inside the other."""
    value = 1e9
    for poly, other in ((first, second), (second, first)):
        edges = list(zip(other, other[1:] + other[:1]))
        for p in poly:
            near = min(_segment(p, a, b) for a, b in edges)
            value = min(value, -near if _inside(p, other) else near)
    return value


def _outline(m, v, i, n=24):
    """Plan points and height interval that bound geom ``i`` (circles are circumscribed)."""
    import mujoco as mj

    kind, size = m.geom_type[i], m.geom_size[i]
    turn, centre = v.geom_xmat[i].reshape(3, 3), v.geom_xpos[i]
    ring = [(cos(2 * np.pi * q / n), sin(2 * np.pi * q / n)) for q in range(n)]
    grow = 1. / cos(np.pi / n)
    if kind == mj.mjtGeom.mjGEOM_BOX:
        local = [size * (a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
        local = [(grow * size[0] * a, grow * size[0] * b, c * size[1]) for a, b in ring for c in (-1, 1)]
    elif kind == mj.mjtGeom.mjGEOM_CAPSULE:
        ends = [centre + turn @ (0., 0., c * size[1]) for c in (-1, 1)]
        world = [(e[0] + grow * size[0] * a, e[1] + grow * size[0] * b, e[2] + c * size[0])
                 for e in ends for a, b in ring for c in (-1, 1)]
        return np.array(world)
    elif kind == mj.mjtGeom.mjGEOM_ELLIPSOID:
        # Bounding box of the ellipsoid in its own frame.
        local = [size * (a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    else:
        raise ValueError(f"Unexpected geom type {kind}")
    return np.array([centre + turn @ np.asarray(p, float) for p in local])


def rest_check(room):
    """Compile the room and measure the article and the added geometry (mm), without the machine.

    Nothing here uses ``fixtures``, ``radius`` or ``admit``: every number is read from the compiled model.
    ``article_overlap_mm``: deepest penetration of the resting article into anything (MuJoCo colliders).
    ``start_gap_mm`` / ``goal_gap_mm``: least distance from the convex outline of the article, at rest
    and at its scored destination (drawer or door: opened to the scored amount), to the canisters,
    side panels and wall unit this generator adds: the plan distance when the heights overlap,
    otherwise combined with the vertical gap.
    ``added_overlap``: added geometry whose bounding box meets the task's own furniture, other added
    geometry or (for a canister) any room geometry. A canister is tested as a cylinder. A side panel
    may pass through the plain worktop, which is not the task's own furniture.
    """
    import mujoco as mj

    d = room
    m = mj.MjModel.from_xml_string(mjcf(d))
    article = m.body("article").id
    names = [m.geom(i).name for i in range(m.ngeom)]
    mine = [i for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]] == article]
    added = [i for i in range(m.ngeom) if i not in mine and names[i].startswith(ADDED)]
    own = [i for i in range(m.ngeom) if i not in mine and names[i].startswith(OWN)]
    v = mj.MjData(m)
    mj.mj_forward(m, v)
    out = dict(article_overlap_mm=0., start_gap_mm=None, goal_gap_mm=None, added_overlap=[],
               geoms=m.ngeom, added=len(added))
    for (a, b), dist in zip(v.contact.geom, v.contact.dist):
        if (a in mine) != (b in mine) and dist < 0.:
            out["article_overlap_mm"] = max(out["article_overlap_mm"], float(-1000. * dist))

    def box(i):
        turn = v.geom_xmat[i].reshape(3, 3)
        centre = v.geom_xpos[i] + turn @ m.geom_aabb[i, :3]
        extent = np.abs(turn) @ m.geom_aabb[i, 3:]
        return centre - extent, centre + extent

    def gap():
        cloud = np.concatenate([_outline(m, v, i) for i in mine])
        shape = _hull(cloud[:, :2])
        low, high = cloud[:, 2].min(), cloud[:, 2].max()
        value = 1e9
        for i in added:
            a0, a1 = box(i)
            if names[i].startswith("neighbor"):
                ring = _outline(m, v, i)
                plan = _apart(shape, _hull(ring[:, :2]))
            else:
                plan = _apart(shape, [(a0[0], a0[1]), (a1[0], a0[1]), (a1[0], a1[1]), (a0[0], a1[1])])
            rise = max(a0[2] - high, low - a1[2], 0.)
            value = min(value, plan if rise == 0. else hypot(max(plan, 0.), rise))
        return round(1000. * value, 3) if added else None

    out["start_gap_mm"] = gap()

    def meet(i, j):
        (a0, a1), (b0, b1) = box(i), box(j)
        if a1[2] <= b0[2] + 1e-6 or b1[2] <= a0[2] + 1e-6:
            return False
        if names[j].startswith("neighbor"):
            i, j, a0, a1, b0, b1 = j, i, b0, b1, a0, a1
        if names[i].startswith("neighbor"):
            cx, cy = v.geom_xpos[i][:2]
            if names[j].startswith("neighbor"):
                return hypot(cx - v.geom_xpos[j][0], cy - v.geom_xpos[j][1]) < 2 * CANISTER - 1e-6
            return _gap(cx, cy, b0[0], b1[0], b0[1], b1[1]) < CANISTER - 1e-6
        return bool(np.all(a1[:2] > b0[:2] + 1e-6) and np.all(b1[:2] > a0[:2] + 1e-6))

    plain = [i for i in range(m.ngeom) if i not in mine and i not in added and names[i] != "floor"]
    for i in added:
        others = set(own) | set(added) | (set(plain) if names[i].startswith("neighbor") else set())
        hits = [names[j] for j in sorted(others - {i}) if meet(i, j)]
        if hits:
            out["added_overlap"].append([names[i], hits])
    point, turn = goal(d)
    if d["item"] in layout.FURNITURE:
        v.joint("opening").qpos[0] = motion.PULL if d["item"] == "drawer" else motion.ANGLE
    else:
        angle = d["yaw"] + turn
        start = .0011 if d["item"] == "sink" else .0001
        v.joint("object").qpos[:] = [point[0] + d["drive"], point[1], point[2] + start,
                                     cos(.5 * angle), 0., 0., sin(.5 * angle)]
    mj.mj_forward(m, v)
    out["goal_gap_mm"] = gap()
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--name", required=True)
    parser.add_argument("--per-task", type=int, required=True)
    parser.add_argument("--seed0", type=int, required=True)
    parser.add_argument("--created", required=True, help="date string stored in the file (the clock is not read)")
    parser.add_argument("--tasks", default="", help="comma-separated subset of the 15 rigid tasks")
    parser.add_argument("--overwrite", action="store_true", help="replace an existing file (pilots only)")
    args = parser.parse_args(argv)
    if not args.name.startswith("fx"):
        raise SystemExit("Fable batch and scene names start with fx")
    tasks = [t for t in args.tasks.split(",") if t] or None
    z = build(args.name, args.per_task, args.seed0, args.created, tasks, args.overwrite)
    from . import cohort as store
    print(json.dumps(dict(file=str(store.path(args.name)), sha256=store.sha256(args.name),
                          generator_sha256=z["generator_sha256"], **statistics(z)), indent=1))


if __name__ == "__main__":
    main()
