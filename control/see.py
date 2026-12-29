"""What else a depth frame shows of the room: the overhead cabinet, and the partitions beside the back wall.

The estimate of the camera controller (robot/depth_pose.py, robot/side_view.py) drops the points of a wall cabinet although the frame shows
it in most rooms. The arm then runs into it. Input here: frames (nominal camera pose in the start frame, uint16 mm image) and that
estimate. Output: the same estimate with keys that robot/home_room.py draws and the planner avoids. No true room, no label.

beside    a side return that shows only beside the worktop, not in front of it. The estimate leaves those out, and the arm then hits them.
cabinet   ``overhang`` and ``under``. The nearest flat upright face above the worktop with free space below it. When none shows, the lowest one that
          the frame does not rule out: 0.35 m deep, and as low as nothing was seen to pass below it. That guess can hang low in a room without one.
tops      the height of a side return: lower only where rays really pass above it, and as high as one whose top is out of sight where nothing shows its top.
          ASSUMED: its top is level over the first 40 to 440 mm beside the robot, which the picture does not show. A real return that steps up there would be hit, and so would
          most thin objects that stand on one: they are not seen. And its inner face: of several planes that could be it, the one next to the robot.
board     the opening of a shelf whose board hangs above the picture.
rears     a full-height partition beside the last 0.40 m before the back wall, on every side where a side return was found, or where
          a plane shows. That a return goes on as a partition holds for the generator of these rooms, not for every kitchen.

Written and measured in study_view/ on int-check3 (00cd80d) on the rooms of the development set; copied without its padding. The generator draws one flat
cabinet over the full width, 217 to 349 mm deep, and the simulated sensor knows no glass or gloss. Real cabinets are harder.
"""
import numpy as np

from robot import side_view
from robot.depth import Camera
from robot.depth_pose import peaks
from robot.home_layout import FURNITURE

LEFT = (.002, .235, 1.475)      # m, eye of the second camera on the left post, for obstacles alone. The first one sits at -0.235
AIM = -13., 20.                 # degrees: turned to the right, and below the horizon (the first one looks 36 degrees down)
HEAD = dict(cupboard=.36)   # m above z: below this a face belongs to the furniture in the estimate (the lintel ends at 0.339)
LOW = .29               # m, the same for every other task: counter, goods, shelf
DEEP = .35              # m, deepest wall cabinet assumed when none was seen (common ones are 0.30 to 0.35 with the door)
SLIM = .20              # m, shallowest wall cabinet assumed
SHALLOW = .12           # m, a face nearer to the wall than this is not a cabinet
STRIP = .04             # m, width of the strips across the counter
WIDE = .50              # m, half width of the zone where the hands work
EDGE = .0015            # m, half a pixel at one metre: the lowest return lies above the edge
TALL = 1.65             # m, a side return whose top does not show (robot/side_view.py)
SPARE = .021            # m above the top that was seen or passed (the same as there)
CONFIRMED = .010        # m: rays that pass so little above the seen top confirm it
BEHIND = .010           # m behind the face of a side return: here the noise of the camera cannot mistake a hit for a miss
STANDS = 1.4            # times the points of the next layer: ten shelf rooms of dev150 have 1.03 and 1.04 without a board in the picture, 1.8 to 9.8 with one
INSET = .05             # m, the front edge of a shelf board behind that of the worktop
REACH = .16             # m to each side of the article: here the hand goes in
SLACK = .010            # m below the highest ray
FAR, FARTHER = .70, .92  # m from the middle: here a partition is looked for on a side without a return, and with the switch walls (true half aisles of familiar rooms begin at 0.71)
FLAT = .0017            # m: the spread of the points of a plane that is met head on, within 5 mm of it. A cut through a level or slanting face spreads evenly, 2.9 mm (lowest one measured 2.05)
LATE = 55, .025, .030   # points, m along the counter and m of height that a return beside the worktop shows at least
RAYS = 20               # so many rays in a strip, or points on the upper edge, prove something
THINK = .10             # s of computing per frame, all steps together (median 0.093 s on a slow core of this laptop, 0.069 on a fast one). The robot stands still for it
AGAIN = .17             # s of computing per frame for the second reading (again): 0.02 to 0.16 s on a slow core for 8 requests that have no plan, the most for a guessed cabinet. Also where it finds nothing new


def second():
    """Nominal pose of the second camera. New hardware for the home robot, about 264 dollars, so an option of its own and scored apart."""
    yaw, down = np.radians(AIM)
    axis = np.array([np.cos(down) * np.cos(yaw), np.cos(down) * np.sin(yaw), -np.sin(down)])
    return Camera(LEFT, tuple(np.asarray(LEFT) + axis))


def cloud(frames):
    return np.concatenate([cam.cloud(im) for cam, im in frames])


def runs(strips):
    """The longest row of neighbouring strips. Edges of partitions stand apart at the two sides and drop out here."""
    parts = np.split(strips, np.flatnonzero(np.diff(strips) > 1) + 1)
    return max(parts, key=len)


def passed(frames, x, low, high, half):
    """Number of rays that cross the plane at x between two heights and return from behind it."""
    n = 0
    for cam, im in frames:
        depth = np.asarray(im, float).ravel() * .001
        s = (x - cam.eye[0]) / np.maximum(cam.rays[:, 0], 1e-6)
        at = np.asarray(cam.eye) + cam.rays * s[:, None]
        n += int(((depth > s + .06) & (cam.rays[:, 0] > 1e-3) & (at[:, 2] > low) & (at[:, 2] < high) & (np.abs(at[:, 1]) < half)).sum())
    return n


def faces(frames, d, minimum=150, row=5):
    """Upright faces towards the robot above the work surface, nearest first: dict(front, bottom, y, top, pixels, under).
    ``under``: rays that went below the face and came back from behind it. A cabinet has many, the back wall has none."""
    p = cloud(frames)
    wall, table, near = d["wall"] + d["drive"], d["z"], d["front"] + d["drive"]
    x, y, z = p.T
    pick = p[(z > table + HEAD.get(d["item"], LOW)) & (x > max(near + .10, wall - .60)) & (x < wall + .05) & (np.abs(y) < .70)]
    out = []
    for votes, at in peaks(pick[:, 0], minimum):
        face = pick[np.abs(pick[:, 0] - at) < .006]
        strip = np.floor(face[:, 1] / STRIP).astype(int)
        strips, n = np.unique(strip, return_counts=True)
        strips = strips[n >= 6]
        if not len(strips):
            continue
        strips = runs(strips)
        if len(strips) < row:
            continue
        face, strip = face[np.isin(strip, strips)], strip[np.isin(strip, strips)]
        lows = [np.partition(face[strip == s, 2], 1)[1] for s in strips]
        highs = [face[strip == s, 2].max() for s in strips]
        bottom = float(np.percentile(lows, 20)) - EDGE
        q = face[face[:, 2] > bottom - .003]
        top = float(np.max(highs))
        # A low face with free space above it is the edge of a board. One that the image cuts off may be a cabinet.
        if np.median(highs) - bottom < .045 and passed(frames, float(np.median(q[:, 0])), top + .008, top + .06, .5) >= 60:
            continue
        out.append(dict(front=float(np.median(q[:, 0])), bottom=bottom, y=[float(v) for v in np.percentile(q[:, 1], [.5, 99.5])],
                        top=top, pixels=int(len(q)), strips=int(len(strips)),
                        under=passed(frames, float(np.median(q[:, 0])), bottom - .10, bottom - .01, .5)))
    return sorted(out, key=lambda c: c["front"])


def find(frames, d, minimum=150):
    """The nearest face with free space below it, or None."""
    wall = d["wall"] + d["drive"]
    for c in faces(frames, d, minimum):
        if c["under"] >= 60 and c["front"] < wall - SHALLOW:
            return c
    return None


def rear(frames, d):
    """x of the back wall for drawers and cupboards, where the present estimate only guesses it (110 mm too deep)."""
    solid = [c for c in faces(frames, d) if c["under"] < 60]
    return max((c["front"] for c in solid), default=None)


def ceiling(frames, x):
    """{strip: highest z seen free where the plane at x is crossed}: a ray counts when its return lies behind the plane."""
    out = {}
    for cam, im in frames:
        depth = np.asarray(im, float).ravel() * .001
        s = (x - cam.eye[0]) / np.maximum(cam.rays[:, 0], 1e-6)     # rays have unit optical depth
        ok = (depth > s + .02) & (s > 0) & (cam.rays[:, 0] > 1e-3)
        at = np.asarray(cam.eye) + cam.rays[ok] * s[ok, None]
        for k, z in zip(np.floor(at[:, 1] / STRIP).astype(int), at[:, 2]):
            if z > out.get(k, 0.):
                out[k] = z
    return {int(k): float(v) for k, v in out.items()}


def default(frames, d, deep=DEEP, wide=WIDE, q=25):
    """The box that holds every cabinet the frames do not rule out: as deep as DEEP, and as low as the lowest one of any depth
    from SLIM to DEEP could hang. Rays fall towards the wall, so a shallow cabinet can hang lower than a deep one unseen.
    Strips behind the robot's own arms say little: the lowest quarter of the strips is left out."""
    wall = d["wall"] + d["drive"]
    strips = range(int(-wide / STRIP), int(wide / STRIP))
    low = []
    for x in np.arange(wall - deep, wall - SLIM + 1e-9, .03):
        top = ceiling(frames, x)
        low.append(np.percentile([top.get(k, d["z"]) for k in strips], q))
    return dict(front=wall - deep, bottom=float(min(low)))


def cabinet(d, frames):
    """-> (room estimate with a cabinet in it, note)."""
    note = {}
    if d["item"] in FURNITURE:
        x = rear(frames, d)
        if x is not None and .35 < x - d["drive"] - d["x"] < .60:
            note["wall_moved_mm"] = 1e3 * (x - d["drive"] - d["wall"])
            d = dict(d, wall=x - d["drive"])
    c = find(frames, d)
    note["found"] = c is not None
    if c is None:
        c = default(frames, d)
    note.update(front=c["front"], bottom=c["bottom"])
    over, under = d["wall"] + d["drive"] - c["front"], c["bottom"] - d["z"]
    if under < .02 or over <= 0:
        note["skipped"] = "no height"
        return d, note
    return dict(d, overhang=float(over), under=float(under)), note


def rears(d, frames, minimum=40, walls=False):
    """Full-height partitions beside the last 0.35 m before the back wall, which the present estimate lacks (it keeps the aisle of
    the category, 1.78 m). A side return that was found goes on in its own plane, full height, over the last 0.40 m. On a
    side without one a partition counts only where an upright plane along the counter shows: at least 100 mm long and high.
    ``walls``: where none shows up to FAR, it is looked for up to FARTHER. Such a partition only adds an obstacle that the picture shows. It is marked ``alone``: no side counter stands
    in front of it, and the end of the worktop can be felt for as if it had not been seen (control/edge.py). One nearer than FAR stands beside a narrower worktop and stays what it was.
    -> (estimate with further entries in observed_sides, note)"""
    if d["item"] in (*FURNITURE, "shelf"):                          # there the sides of the furniture stand in that region
        return d, {1: None, -1: None}
    wall = d["wall"] + d["drive"]
    p = cloud(frames)
    keep = (p[:, 0] > wall - .33) & (p[:, 0] < wall - .03) & (p[:, 2] > d["z"] + .16)
    if d.get("overhang"):                                           # not the cabinet: its face, its underside, its ends
        front, low = wall - d["overhang"], d["z"] + d["under"]
        keep &= ~((p[:, 0] > front - .012) & (p[:, 2] > low - .012))
    p = p[keep]
    old, new, note = list(d.get("observed_sides", ())), [], {}
    for sign in (1, -1):
        side = next((w for w in old if w["sign"] == sign), None)
        inner, note[sign] = (side["inner"], "continued") if side else (None, None)
        if inner is None:
            y = sign * p[:, 1]
            for zone, how in ((y > .38) & (y < FAR), "seen"), *([((y >= FAR) & (y < FARTHER), "seen farther out")] if walls else []):
                for votes, at in peaks(y[zone], minimum) if inner is None else ():
                    q = p[np.abs(y - at) < .005]
                    spread = [np.ptp(np.percentile(q[:, k], [5, 95])) for k in (0, 2)]
                    beside = (np.abs(np.abs(y - at) - .015) < .005).sum()   # a plane stands out from its surroundings
                    if min(spread) > .10 and len(q) > 4 * beside:
                        inner, note[sign] = at, how
                        break
        if inner is not None:
            new.append(dict(sign=sign, inner=float(inner), near=wall - .40, high=2., start=wall - .40, end=wall, bounded=False, height=2.,
                            clear=float(inner) - .006, points=0, partition=True, **(dict(alone=True) if inner >= FAR and side is None else {})))
    return (dict(d, observed_sides=old + new, skirt=(old + new)[0]["sign"]) if new else d), note


def above(frames, side):
    """[(x, z), ...] where rays pass above a side return: they cross its plane BEHIND its face and come back from farther out, from its upper edge at the least."""
    out = [np.empty((0, 2))]
    for cam, im in frames:
        depth, across = np.asarray(im, float).ravel() * .001, side["sign"] * cam.rays[:, 1]
        s = (side["inner"] + BEHIND - side["sign"] * cam.eye[1]) / np.maximum(across, 1e-6)
        ok = (across > 1e-3) & (depth * across > s * across + BEHIND)
        out.append((np.asarray(cam.eye) + cam.rays[ok] * s[ok, None])[:, [0, 2]])
    return np.concatenate(out)


def edge(p, side, end):
    """(height, first x, last x) of the level upper edge of a side return, or None."""
    out = side["sign"] * p[:, 1] - side["inner"]
    q = p[(out > .008) & (out < .050) & (p[:, 0] > side["near"]) & (p[:, 0] < end) & (p[:, 2] > .45)]
    for votes, z in peaks(q[:, 2], RAYS):
        x = q[np.abs(q[:, 2] - z) < .004, 0]
        if len(x) >= RAYS and np.ptp(x) > .034:
            return z, float(x.min()), float(x.max())
    return None


def proof(p, frames, side, end):
    """What the frames prove of the height of one side return: [(first x, last x, height)], one per strip along it. Nothing seen: no entry.
    A strip where the return itself shows higher than the rays, there or nearer to the robot, is left out: those rays pass in front of it or beside it."""
    x, z = above(frames, side).T
    on = p[np.abs(side["sign"] * p[:, 1] - side["inner"]) < .005]
    out, solid, cap = [], 0., edge(p, side, end)
    for a in np.arange(side["near"] - STRIP, end - 1e-9, STRIP):
        seen = on[(on[:, 0] >= a) & (on[:, 0] < a + STRIP), 2]
        solid = max([solid, *np.sort(seen)[-6:-5]])
        free = np.sort(z[(x >= a) & (x < a + STRIP)])
        low = [free[5]] if len(free) >= RAYS else []
        if cap and a + STRIP > cap[1] and a < cap[2]:
            low.append(cap[0])
        if a >= side["near"] and low and min(low) > solid - .008:
            out.append((float(a), float(a + STRIP), float(min(low))))
    return out


def tops(d, frames, flat=True):
    """The height of every side return from what the frames show above it (robot/side_view.py takes the highest point that it sees near the robot, and is
    satisfied with 18 points behind that. In 6 of 150 rooms those were its own upper edge farther back, and it seemed 97 to 239 mm too low).
    Lower than TALL only where rays pass: the lowest height that they prove, SPARE added, as far back as they prove it. Where nothing shows the top the return
    counts as TALL, also when the estimate had it lower. A top that the rays confirm stays as it was.
    ``flat``: the top is level. Beside the robot the picture ends below the top, so its first 40 to 440 mm are believed as high as the part that the rays pass. That holds for every
    room of the generator, not for every kitchen. Without it a strip that no ray passes stays TALL, and none of the refusals that tops wins is won (plant/returns.py, strip).
    -> (estimate, note)"""
    p, new, note = cloud(frames), [], {}
    for w in d.get("observed_sides", ()):
        if w.get("partition"):
            new.append(w)
            continue
        rays = proof(p, frames, w, w["end"])
        low = min((z for *_, z in rays), default=None)
        how = dict(was=w["height"], proved=low, strips=len(rays))
        note[str(w["sign"])] = how
        if low is not None and w["bounded"] and low < w["high"] + CONFIRMED:
            new.append(dict(w, proved=True))        # control/edge.py believes such a height, whatever few points the face has
        elif low is None or low + SPARE >= TALL:
            new.append(dict(w, height=TALL, bounded=False))
        elif w["bounded"]:
            new.append(dict(w, height=max(w["height"], low + SPARE), proved=True))
        else:
            boxes = [(w["start"], rays[-1][1], low)] if flat else rays
            at = w["start"]
            for a, b, z in boxes:
                if a > at:
                    new.append(dict(w, start=at, end=a))
                new.append(dict(w, start=a, end=b, height=z + SPARE, bounded=True, proved=True))
                at = b
            if at < w["end"]:
                new.append(dict(w, start=at))
        how["now"] = new[-1]["height"] if new[-1]["start"] == w["start"] else [round(v["height"], 4) for v in new if v["sign"] == w["sign"] and not v.get("partition")]
    return (dict(d, observed_sides=new) if new else d), note


def board(d, frames):
    """The opening of a shelf. robot/depth_pose.py takes the strongest level layer above the worktop for the board. When the board hangs above the picture that is a slice of the back
    wall, and the opening seems 0.16 m high. A board stands out: here the strongest layer needs STANDS times the points of the next one. Without a board
    the opening is as high as rays pass under its front edge into the shelf, beside and above the article; a strip that shows nothing free counts as the old height.
    -> (estimate, note)"""
    if d["item"] != "shelf":
        return d, None
    p, z = cloud(frames), d["z"]
    p = p[(p[:, 0] > .373) & (p[:, 0] < 1.83) & (np.abs(p[:, 1]) < .68) & (p[:, 2] > z + .155) & (p[:, 2] < z + .42)]
    votes = [n for n, _ in peaks(p[:, 2], 2)]
    note = dict(votes=votes[:2])
    if len(votes) < 2 or votes[0] >= STANDS * votes[1]:
        return d, note
    free = ceiling(frames, d["front"] + d["drive"] + INSET)
    low = min(free.get(k, 0.) for k in range(int(np.floor((d["y"] - REACH) / STRIP)), int(np.floor((d["y"] + REACH) / STRIP)) + 1)) - z - SLACK
    note.update(was=d["headroom"], proved=low)
    return (dict(d, headroom=float(low)) if low > d["headroom"] else d), note


CAN = .0588, .1255      # m, no wider and no higher: a canister as these kitchens have them (58 by 124 mm). The jar of a shelf is 60 to 75 mm wide and 117 to 154 high
JAR = .117, .155        # m
PROUD = .002            # m below the highest ray
SHOWN = .07             # m farther in than the middle of the jar that the worktop has to show. The fingers reach 40 mm beyond it


def again(d, frames):
    """The same frames read once more, for a request that no plan was found for (planner switch reread). -> (another estimate or None, note)

    steps     a cabinet that was not seen, but guessed: every depth from SLIM to DEEP keeps the height that the frame leaves it. Today's one box is as deep as the deepest and as low
              as the slimmest could hang, and nothing is both. Idea and numbers of study_seen/stairs.py (int-study8), where it took the place of the box and lost a request
    shelf     which of the round things is the jar, how high the opening is, and no guessed cabinet inside it, see below"""
    if d["item"] == "shelf":
        return shelf(d, frames)
    if not d.get("overhang") or find(frames, d) is not None:
        return None, dict(why="the cabinet was seen")
    wall = d["wall"] + d["drive"]
    if abs(d["overhang"] - DEEP) > 1e-6:
        return None, dict(why="no guess of a cabinet")
    strips, at = range(int(-WIDE / STRIP), int(WIDE / STRIP)), []
    for x in np.arange(wall - DEEP, wall - SLIM + 1e-9, .015):
        top = ceiling(frames, x)
        at.append((float(x), float(np.percentile([top.get(k, d["z"]) for k in strips], 25))))
    low = np.minimum.accumulate([z for _, z in at])
    steps = [(a, b, float(z)) for (a, _), b, z in zip(at, [x for x, _ in at[1:]] + [wall], [*low[1:], low[-1]])]      # as low as the depth at its far end leaves it
    if steps[-1][2] <= d["z"] + .02:
        return None, dict(why="no height")
    return dict(d, steps=steps), dict(steps=[[round(v, 4) for v in s] for s in steps])


def shelf(d, frames):
    """The jar stands deep under the board, with up to two canisters beside it, one of them nearer to the robot. robot/depth_pose.py likes what is near, and a canister passes for a jar: in 6 of
    the 8 unfamiliar shelves of four sets that have such a canister it took it. Here a round thing as slim and as low as a canister counts as one while something else could be the jar. All other
    round things are canisters. A jar that shows less than its least height has its top hidden and counts as tall as they get.

    The opening is as high as rays pass under the lowest point of the board's front edge that they hit, the lowest strip over the jar and the hand counting. robot/depth_pose.py goes by the
    strongest layer of points: that was a slice of the wall in 5 of 14 shelves, 25 to 30 mm too low, and it takes 273 mm where it finds none, 77 too much in once02 24.

    ASSUMED: nothing hangs under the board lower than its front edge. A guessed cabinet stays outside, for the board hides from the camera what cabinet() asks rays for."""
    from robot import depth_pose
    note, item = {}, None
    s = depth_pose.worktop("shelf", *frames[0])
    seen = []
    for p in depth_pose.pieces(s):
        if np.ptp(p[:, :2], axis=0).max() > .12 or len(p) < 60:
            continue
        try:
            (x, y), dims, _ = depth_pose.circular("shelf", p, s.table)
        except depth_pose.Unseen:
            continue
        if .045 < dims[0] < .095:
            seen.append((float(x), float(y), float(dims[0]), float(dims[2])))
    cans = [q for q in seen if q[2] < CAN[0] and q[3] < CAN[1]]
    jars = [q for q in seen if q not in cans]
    here = d["x"] + d["drive"], d["y"]
    if jars:
        item = min(jars, key=lambda q: np.hypot(q[0] - here[0], q[1] - here[1]))
        moved = float(np.hypot(item[0] - here[0], item[1] - here[1]))
        if moved > .02:                         # the estimate had taken a canister
            d = dict(d, x=item[0] - d["drive"], y=item[1], dims=[item[2], item[2], item[3], d["dims"][3]])
            note["jar_moved_mm"] = round(1e3 * moved, 1)
    top = s.cloud[np.abs(s.cloud[:, 2] - s.table) < .006]
    deep = [max(top[np.abs(top[:, 1] - y) < .01, 0], default=0.) - d["x"] - d["drive"] for y in d["y"] + np.arange(-.15, .151, .03)]
    if np.median(deep) < SHOWN:                 # once01 84: the jar shows its foot only, and a canister beside it would not show at all
        return None, dict(note, seen_behind_mm=round(1e3 * float(np.median(deep))), why="the board hides what stands beside the jar")
    others = [q for q in seen if q is not item and np.hypot(q[0] - d["x"] - d["drive"], q[1] - d["y"]) > .05]
    d = dict(d, neighbors=[[q[0] - d["x"] - d["drive"], q[1] - d["y"], 0.] for q in others], clutter=len(others))
    x, free, hit = d["front"] + d["drive"] + INSET, {}, {}
    for cam, im in frames:
        depth = np.asarray(im, float).ravel() * .001
        t = (x - cam.eye[0]) / np.maximum(cam.rays[:, 0], 1e-6)
        at = np.asarray(cam.eye) + cam.rays * t[:, None]
        ok = (cam.rays[:, 0] > 1e-3) & (np.abs(at[:, 1] - d["y"]) < .24) & (at[:, 2] > d["z"] + .10) & (depth > .1)
        for k, z, far in zip(np.floor(at[ok, 1] / STRIP).astype(int), at[ok, 2], (depth - t)[ok]):
            (free if far > .02 else hit).setdefault(int(k), []).append(z)
    tops, edges = {}, []
    for k in range(int(np.floor((d["y"] - .20) / STRIP)), int(np.floor((d["y"] + .20) / STRIP)) + 1):
        edge = min(hit.get(k, [np.inf]))
        tops[k] = max((z for z in free.get(k, ()) if z < edge), default=0.)
        edges += [tops[k]] * (edge - tops[k] < .006 and len(hit[k]) >= 3)
    high = min(tops.values())
    if len(edges) >= 3 and np.ptp(edges) < .004:        # its front edge shows in three strips or more and is level there: a board is straight, also where the picture ends
        high = min(edges)
    high += -d["z"] - PROUD
    note.update(opening_mm=round(1e3 * high, 1), was_mm=round(1e3 * d["headroom"], 1), canisters=len(others))
    if high < .12:
        return None, dict(note, why="no opening seen")
    a, b, h, mass = d["dims"]
    if h < JAR[0]:
        h = min(JAR[1], high - .004)
        note["top_hidden"] = True
    d = {k: v for k, v in d.items() if k not in ("overhang", "under", "steps")}
    return dict(d, headroom=float(high), dims=[a, b, h, mass]), note


def sides(d, frames, nearest=False):
    """The side returns once more, from all frames together (robot.side_view.include takes one). The article stays that of the first frame. ``nearest``: see robot.side_view.panels."""
    d = {k: x for k, x in d.items() if k != "observed_sides"}
    d["skirt"] = 0
    found = side_view.panels(cloud(frames), d["front"] + d["drive"], d["wall"] + d["drive"], nearest)
    return dict(d, observed_sides=found, skirt=found[0]["sign"]) if found else d


def beside(d, frames):
    """Side returns that the picture shows only beside the worktop. robot/side_view.py wants 26 points of the face in front of the counter. On the right, the side of the camera, the picture
    can begin farther back: 40 of the 289 unfamiliar rooms seen in four development sets have such a return, and its place counted as free. Here an upright plane counts wherever it stands
    beside the counter, when its points lie flat (FLAT) and not at the height of the worktop. As there, the return is taken to begin in front of the worktop, and to be as high as ``tops`` finds it.
    -> (estimate, note)"""
    if d["item"] in (*FURNITURE, "shelf"):                          # there the sides of the furniture stand in that region
        return d, None
    front, wall, new, note = d["front"] + d["drive"], d["wall"] + d["drive"], [], {}
    x, y, z = cloud(frames).T
    level = np.abs(z - d["z"]) < .010
    if d["item"] in ("sink", "rack"):
        level |= np.abs(z - d["z"] - d["lip"]) < .010
    for sign in (1, -1):
        if any(w["sign"] == sign for w in d.get("observed_sides", ())):
            continue
        side = sign * y
        ok = ~level & (x > front - .16) & (x < wall - .36) & (z > .23) & (z < 1.55) & (side > .41) & (side < .865)
        for votes, inner in sorted(peaks(side[ok], 30), key=lambda v: v[1]):
            q = ok & (np.abs(side - inner) < .005)
            (a, b), (low, high) = (np.percentile(v[q], [3, 97]) for v in (x, z))
            if q.sum() < LATE[0] or np.std(side[q] - inner) > FLAT or b - a < LATE[1] or high - low < LATE[2]:
                continue
            inner = float(np.median(side[q]))
            new.append(dict(sign=sign, inner=inner, near=float(a), high=float(np.percentile(z[q], 99.8)), start=float(max(.10, front - .175)), end=float(wall), bounded=False, height=TALL,
                            clear=inner - .006, points=int(q.sum()), late=True))
            note[str(sign)] = dict(inner=inner, points=int(q.sum()))
            break
    old = list(d.get("observed_sides", ()))
    return (dict(d, observed_sides=old + new, skirt=(old + new)[0]["sign"]) if new else d), note


def more(d, frames, look, flat=True):
    """``look``: names of the steps that are switched on. ``flat``: see tops. -> (estimate, note with the seconds it takes)"""
    note = dict(think_s=THINK * len(frames), frames=len(frames))
    if len(frames) > 1 or "tops" in look:       # before everything that goes by the face of a return
        d = sides(d, frames, "tops" in look)
    if "beside" in look:
        d, note["beside"] = beside(d, frames)
    if "cabinet" in look:
        d, note["cabinet"] = cabinet(d, frames)
    if "rears" in look:
        d, how = rears(d, frames, walls="walls" in look)
        note["rears"] = {str(k): v for k, v in how.items()}
    if "board" in look:
        d, note["board"] = board(d, frames)
    if "tops" in look:
        d, note["tops"] = tops(d, frames, **({} if flat else dict(flat=False)))
    return d, note
