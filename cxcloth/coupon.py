"""Unpowered height-screen dimensions and analysis. No device access.

All instrumentation input is supplied by a future, separately authorized
test. The command consumes a private CSV and prints aggregate geometry only.
"""
import argparse
from dataclasses import dataclass
import csv
import json
import math
from pathlib import Path


FOOT = 10.
HEAD = 18.
STEM = 1.6
RAMP = 4.4
DENSITY = 1.24          # g/cm³ estimate, superseded by actual weighing
G_PER_GRAM = .00981     # N per gram
MARGIN = .25            # mm geometric overlap at nominal settled thickness
HEIGHT = {"single": 4.-.85, "stack": 5.6+4.-.85}  # mm, relative to support
SITES = (6, 21, 27)
FIELDS = ("site_mm", "round", "condition", "puck", "status", "mass_g",
          "mass_bound_g", "left_mm", "right_mm", "height_bound_mm")


@dataclass(frozen=True)
class Puck:
    name: str
    cap_mm: float
    target_mN: int

    @property
    def height(self):
        return self.cap_mm+RAMP+STEM

    @property
    def volume(self):
        taper = RAMP*(HEAD**2 + FOOT*HEAD + FOOT**2)/3.
        return HEAD**2*self.cap_mm + taper + FOOT**2*STEM

    @property
    def mass(self):
        return self.volume*.001*DENSITY

    @property
    def reference_load(self):
        return self.mass*G_PER_GRAM*1000.


PUCKS = {p.name: p for p in (Puck("light", 1.8, 20), Puck("medium", 5.6, 35),
                             Puck("heavy", 9.4, 50))}


def schedule(site):
    if site not in SITES:
        raise ValueError("Unknown material position")
    for turn in range(5):
        names = list(PUCKS)
        offset = turn % len(names)
        for block, puck in enumerate(names[offset:]+names[:offset]):
            conditions = ["single", "stack"]
            if (turn+block) % 2:
                conditions.reverse()
            for condition in conditions:
                yield (str(site), str(turn+1), condition, puck)


def template(site, path):
    with path.open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for key in schedule(site):
            writer.writerow((*key, *[""]*(len(FIELDS)-len(key))))


def interval(row):
    """Conservative bound on height given optical differential measurements."""
    if row["status"] != "observed":
        return None
    try:
        mass, dm, left, right, dh = [float(row[name]) for name in FIELDS[5:]]
    except (ValueError, TypeError):
        return None
    if not all(math.isfinite(x) and x > 0. for x in (mass, dm, left, right, dh)):
        return None
    target = PUCKS[row["puck"]].target_mN
    if abs(mass*G_PER_GRAM*1000.-target)+dm*G_PER_GRAM*1000. > 2.5:
        return None
    # The bound covers calibration, repeatability and readout of the
    # differential, then adds half the observed tilt independently.
    if abs(left-right) > .10 or dh+.5*abs(left-right) > MARGIN/2:
        return None
    return min(left, right)-dh, max(left, right)+dh


def analyze(rows):
    if not rows:
        raise ValueError("No records")
    site = int(rows[0]["site_mm"])
    expected = list(schedule(site))
    keys = [tuple(row[field] for field in FIELDS[:4]) for row in rows]
    if keys != expected:
        raise ValueError("Preserve every scheduled row, including stops and missing readings")
    data = {key: interval(row) for key, row in zip(keys, rows)}
    result = {"site_mm": site, "scheduled": len(keys)}
    for condition, plane in HEIGHT.items():
        selected = [[data[str(site), str(i), condition, p] for p in PUCKS] for i in range(1, 6)]
        valid = sum(x is not None for group in selected for x in group)
        out = result[condition] = dict(usable=valid, plane_mm=plane, decision="unresolved")
        if valid != 15:
            continue
        # Under the monotonic-height hypothesis one can choose a point from
        # each interval with H_light >= H_medium >= H_heavy.
        if any(group[j][0] > group[i][1] for group in selected
               for i, j in ((0, 1), (0, 2), (1, 2))):
            out["decision"] = "reject_monotone_profile"
            continue
        heights = {name: [min(g[i][0] for g in selected), max(g[i][1] for g in selected)]
                   for i, name in enumerate(PUCKS)}
        out["height_envelopes_mm"] = heights
        out["heavy_minus_plane_mm"] = [x-plane for x in heights["heavy"]]
        if heights["heavy"][1] < plane:
            out["decision"] = "plane_above_heavy_surface"
        elif heights["heavy"][0] > plane:
            out["decision"] = "plane_below_heavy_surface"
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv", type=Path)
    args = ap.parse_args()
    with args.csv.open(newline="") as f:
        reader = csv.DictReader(f)
        if tuple(reader.fieldnames or []) != FIELDS:
            raise ValueError("Use the supplied measurement template")
        print(json.dumps(analyze(list(reader)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
