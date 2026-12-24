"""What else a depth frame shows of the room: the overhead cabinet, and the partitions beside the back wall.

The estimate of the camera controller (robot/depth_pose.py, robot/side_view.py) drops the points of a wall cabinet although the frame shows
it in most rooms. The arm then runs into it. Input here: frames (nominal camera pose in the start frame, uint16 mm image) and that
estimate. Output: the same estimate with keys that robot/home_room.py draws and the planner avoids. No true room, no label.

cabinet   ``overhang`` and ``under``. The nearest flat upright face above the worktop with free space below it. When none shows, the lowest one that
          the frame does not rule out: 0.35 m deep, and as low as nothing was seen to pass below it. That guess can hang low in a room without one.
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
THINK = .10             # s of computing per frame (median 0.092 s on this laptop). The robot stands still for it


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


def rears(d, frames, minimum=40):
    """Full-height partitions beside the last 0.35 m before the back wall, which the present estimate lacks (it keeps the aisle of
    the category, 1.78 m). A side return that was found goes on in its own plane, full height, over the last 0.40 m. On a
    side without one a partition counts only where an upright plane along the counter shows: at least 100 mm long and high.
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
            for votes, at in peaks(y[(y > .38) & (y < .70)], minimum):
                q = p[np.abs(y - at) < .005]
                spread = [np.ptp(np.percentile(q[:, k], [5, 95])) for k in (0, 2)]
                beside = (np.abs(np.abs(y - at) - .015) < .005).sum()       # a plane stands out from its surroundings
                if min(spread) > .10 and len(q) > 4 * beside:
                    inner, note[sign] = at, "seen"
                    break
        if inner is not None:
            new.append(dict(sign=sign, inner=float(inner), near=wall - .40, high=2., start=wall - .40, end=wall, bounded=False, height=2.,
                            clear=float(inner) - .006, points=0, partition=True))
    return (dict(d, observed_sides=old + new, skirt=(old + new)[0]["sign"]) if new else d), note


def sides(d, frames):
    """The side returns once more, from all frames together (robot.side_view.include takes one). The article stays that of the first frame."""
    d = {k: x for k, x in d.items() if k != "observed_sides"}
    d["skirt"] = 0
    found = side_view.panels(cloud(frames), d["front"] + d["drive"], d["wall"] + d["drive"])
    return dict(d, observed_sides=found, skirt=found[0]["sign"]) if found else d


def more(d, frames, look):
    """``look``: names of the steps that are switched on. -> (estimate, note with the seconds it takes)"""
    note = dict(think_s=THINK * len(frames), frames=len(frames))
    if len(frames) > 1:
        d = sides(d, frames)
    if "cabinet" in look:
        d, note["cabinet"] = cabinet(d, frames)
    if "rears" in look:
        d, how = rears(d, frames)
        note["rears"] = {str(k): v for k, v in how.items()}
    return d, note
