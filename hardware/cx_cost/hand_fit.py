"""Isolated G7 A-hand experiments. Run after the builder finalizes R2 MJCF.

All analytical dimensions here are millimetres. CAD mass and inertia units
are g and g mm². Only the XML boundary uses m, kg and kg m².
"""
from functools import lru_cache
from itertools import product
import json
from math import pi, radians, sqrt, tan
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from robot import cad_load, jaw_guide, package, rack, surface_data, tooth
from robot.wrist_load import TEETH

PROFILES = ((104, 64), (64, 64), (48, 48), (64, 48))
CAD = Path(__file__).resolve().parents[1] / "cad"
# F39w 1 mm wrap. G5a keeps the same material and effective core fill.
SKIN = 1.18
CORE = .6738790941541333


def profile(heel_mm, nose_mm):
    if (heel_mm, nose_mm) not in PROFILES:
        raise ValueError("Use a registered pair of R2 spans in mm")
    return float(heel_mm), float(nose_mm)


def cut_section(dz, remaining, area, x, y, vx, vy, density):
    """Signed material in both removed wings, symmetric across the z axis."""
    outer, inner = dz / 2, remaining / 2
    vz = (outer**2 + outer * inner + inner**2) / 3
    grams = density * area * (dz - remaining) * .001
    center = np.array([x, y, 0.])
    return grams, center, grams * np.diag([vy + vz, vx + vz, vx + vy])


def wings(heel_mm, nose_mm, side):
    """Remove skin-density volume, then correct for the lighter solid core.

    The contact toe is a 2 mm semicylinder. The 1 mm wrap changes both
    outside radius and the X location of the step on its rear face.
    """
    heel, nose = profile(heel_mm, nose_mm)
    if side not in (0, 1):
        raise ValueError("Unknown slide index")
    sign = 1 - 2 * side
    for t, rho in ((0., -SKIN), (1., SKIN - CORE)):
        join = 170 - t
        r = 2 - t
        for left, right, depth, height, span, trimmed in (
                (126., join, 16 - 2*t, 8., 104., heel),
                (join, 182., 4 - 2*t, 2., 64., nose)):
            width = right - left
            yield cut_section(span, trimmed, width * depth, (left + right)/2, sign * height,
                              width**2/12, depth**2/12, rho)
        offset = 4 * r / (3 * pi)
        yield cut_section(64., nose, pi*r*r/2, 182 + offset, sign * 2,
                          r*r/4 - offset**2, r*r/4, rho)


def metric(record, sign=1):
    return sign * record["g"], np.array(record["mm"]), sign * np.array(record["g_mm2"])


@lru_cache(maxsize=1)
def long_seat():
    # F45 modifies only the original bracket, mounting pocket and screws.
    # All changes are behind x=164.2 and inside |z|<=19.2 on the shoe.
    return json.loads((CAD / "seated.json").read_text())["designs"]["long"]["bodies"]


def slide(side, heel_mm, nose_mm, *, long=False):
    """Rigid slider including rack and holder. An optional F45 seat is a separate study."""
    if side not in (0, 1):
        raise ValueError("Unknown slide index")
    parts = [metric(surface_data.SLIDES[side]), *wings(heel_mm, nose_mm, side)]
    if long:
        name = f"slide{side}"
        parts += [metric(long_seat()[name]), metric(cad_load.MOMENTS["wrap"][name], -1)]
    return cad_load.combine(parts)


def check_numbers(node, attr, expected):
    if node is None or attr not in node.attrib:
        raise ValueError(f"Missing G7 field {attr}")
    observed = tuple(map(float, node.get(attr).split()))
    if len(observed) != len(expected) or not np.allclose(observed, expected, rtol=0., atol=1e-13):
        raise ValueError(f"Expected original G7 {node.get('name', node.tag)} {attr}")


def trim_a(xml, heel_mm, nose_mm, *, inertia=True):
    """Return new final MJCF for hand A only. False freezes baseline mass and moments.

    Accept only the G7 short_end R2, original guard and explicit slide tensors.
    No program, plan, initial conditions, B components or score changes here.
    """
    heel, nose = profile(heel_mm, nose_mm)
    if type(inertia) is not bool:
        raise ValueError("Declare whether to update inertia")
    root = ET.fromstring(xml)
    for name, half in (("apalm", (.024, .080, .024)), ("acarrier", (.0171, .082, .026)),
                       ("bpalm", (.024, .080, .024)), ("bguide", (.0171, .082, .026))):
        check_numbers(root.find(f".//geom[@name='{name}']"), "size", half)
    for key in ("bl", "br"):
        for part, half in (("pad", (.022, .008, .052)), ("strip", (.006, .002, .032)),
                           ("nose", (.002, .032))):
            check_numbers(root.find(f".//geom[@name='{key}{part}']"), "size", half)
    for i, key in enumerate(("al", "ar")):
        sign = 1 - 2*i
        node = root.find(f".//body[@name='{key}finger']")
        if node is None or node.find(f"geom[@name='{key}skin']") is not None:
            raise ValueError("Expected a visible R2 short end")
        old = node.find("inertial")
        g, p, t = metric(surface_data.SLIDES[i])
        check_numbers(old, "mass", [g*.001])
        check_numbers(old, "pos", p*.001)
        check_numbers(old, "fullinertia", t[(0,1,2,0,0,1), (0,1,2,1,2,2)] * 1e-9)
        for part, kind, x, y, half, width in (
                ("pad", "box", 148, 8, (22, 8, 52), heel),
                ("strip", "box", 176, 2, (6, 2, 32), nose),
                ("nose", "cylinder", 182, 2, (2, 32), nose)):
            geom = node.find(f"geom[@name='{key}{part}']")
            if geom is None or geom.get("type") != kind:
                raise ValueError("R2 collision geometry required")
            check_numbers(geom, "pos", np.array([x, sign*y, 0]) * .001)
            check_numbers(geom, "size", np.array(half) * .001)
            check_numbers(geom, "mass", [0])
            if width != half[-1]*2:
                values = geom.get("size").split()
                values[-1] = f"{width*.0005:.16g}"
                geom.set("size", " ".join(values))
        if inertia and (heel, nose) != PROFILES[0]:
            node.remove(old)
            cad_load.inertia(node, slide(i, heel, nose))
    return xml if (heel, nose) == PROFILES[0] else ET.tostring(root, encoding="unicode")


def package_bounds():
    """Necessary width checks. No credit for changing the gear centers or the guards."""
    volumes = {b.name: b for b in package.servos(remote=True)}
    case = {b.name: b for b in package.cases(remote=True)}["palm"]
    guard = np.array(cad_load.BOUND)
    roll = volumes["rolll"]
    jaw = volumes["jaw"]
    motor_width = 1000 * roll.size[1]
    fixed = 2 * motor_width + 1000 * jaw.size[1]
    wall = 1000 * (case.hi[1] - roll.hi[1])
    inner = [1000 * (roll.lo[1] + jaw.lo[1]), 1000 * (roll.lo[1] - jaw.hi[1])]
    wheel, pinion = TEETH["three"][2]
    radius = (wheel + pinion) / 2
    pinion_r = (pinion + 2) / 2
    # Zero enclosing wall around a hypothetical unrotated roll pinion sets
    # an optimistic limit on tilting the shaft-center line in YZ.
    high = 1000 * max(abs(case.lo[2]), case.hi[2]) - pinion_r
    axis_saving = radius - sqrt(radius**2 - high**2)
    return dict(drive_mm=motor_width, fixed_touch_mm=fixed, protected_touch_mm=fixed + 7,
                fixed_inner_gaps_mm=inner, protected_inner_gaps_mm=[x - 3.5 for x in inner],
                wall_mm=wall, original_matched_palm_mm=fixed + 2*wall + sum(inner),
                fixed_overhang_each_mm=1000*roll.hi[1] - 66, axis_radius_mm=radius,
                optimistic_axis_shift_mm=axis_saving,
                upper_wheel_reserve_mm=1000*case.hi[2] - (wheel + 2)/2,
                transfer_depth_mm=1000*(roll.lo[0] - case.lo[0]),
                guard_half_mm=guard[1, 1], rails_half_mm=75.,
                reference_guard_margin_mm=guard[1, 1] - 75.,
                slim_rail_overhang_each_mm=75. - 68.)


def travel(half_gap_mm):
    """Envelope relative to carrier. Does not subtract any additional outside wall."""
    q = half_gap_mm
    if not 0 <= q <= 60:
        raise ValueError("Outside the simulated finger joint range")
    rail_end = 75.
    # Positive block center y = q - 2, mirrored for the other side.
    half = jaw_guide.DATA["MGN9H"].longest / 2
    block_gap = min(q - 2 + 25, rail_end + 2 - q) - half
    racks = [np.array(limits)*pi + side*q for side, limits in tooth.LIMITS.items()]
    rack_edge = max(max(abs(y + jaw_guide.AXIS)) for y in racks)
    end = min(min(-y[0], y[1]) for y in racks) - sqrt(tooth.TIP**2 - 9**2)
    return dict(aperture_mm=2*q, outer_pad_mm=2*(q + 16), outer_stem_mm=2*(q + 17),
                rack_max_abs_mm=rack_edge, rail_end_mm=block_gap, engagement_mm=end,
                slim_guard_to_rack_mm=68 - rack_edge, audited_stroke=bool(q <= rack.TRAVEL * 1000))


def load(heel_mm, nose_mm, stop=184., normal=36.):
    """F39c simultaneous guide utilization for projected R2 Y-normal loads.

    Test extrema of grip positions, aperture and mesh offsets. For every
    sign of each normalized reaction, maximize over the tangent force disk.
    X and Z are transverse to the rail. Its roll axis is Y.
    """
    if not 170 <= stop <= 184 or not 0 < normal <= 36:
        raise ValueError("Load screen outside its stated design envelope")
    guide = jaw_guide.DATA["MGN9H"]
    contact = [(126., heel_mm/2), (170., heel_mm/2), (stop, nose_mm/2)]
    vertices = [(s, q, d, x, sign*z)
                for s, q, d, sign in product((-1, 1), (0, 54), (-3, 3), (-1, 1))
                for x, z in contact]
    s, q, d, x, z = np.array(vertices).T
    base = jaw_guide.BASE + guide.height/2
    grip = np.column_stack([x - base, np.full_like(q, 2), z + guide.offset]) * .001
    mesh = np.column_stack([np.full_like(q, jaw_guide.TOOTH - base),
                            s*jaw_guide.AXIS + d - q + 2, np.full_like(q, guide.offset - 10)]) * .001

    def normalized(force, m):
        f = np.array([force[0], force[2]])
        return np.column_stack([np.broadcast_to(f, (len(vertices), 2)), m]) / guide.scale

    axial = np.array([0., normal, 0.])
    tooth_force = np.array([0., -normal, -normal*tan(radians(20))])
    n = normalized(axial + tooth_force, np.cross(grip, axial) + np.cross(mesh, tooth_force))
    first = normalized([1, 0, 0], np.cross(grip, [1, 0, 0]))
    second = normalized([0, 0, 1], np.cross(grip, [0, 0, 1]))
    signs = np.array(list(product((-1., 1.), repeat=5))).T
    support = n @ signs + .85 * normal * np.hypot(first @ signs, second @ signs)
    i, j = np.unravel_index(support.argmax(), support.shape)
    use = float(support[i, j])
    return dict(use=use, factor=1/use, tripled=3*use, normal_at_tripled_limit_N=normal/(3*use),
                witness_side_q_d_x_z=vertices[i])


def results():
    from hardware.fea import seat_balance
    out = {}
    for h, n in PROFILES:
        masses = [slide(i, h, n)[0] for i in (0, 1)]
        moves = [slide(i, h, n, long=True)[0] for i in (0, 1)]
        contact = [(x, sign*z) for x, z in [(126, h/2), (170, h/2), (184, n/2)] for sign in (-1, 1)]
        area = 44*h + 12*n
        out[f"{h}_{n}"] = dict(
            short_slide_g=masses, long_slide_g=moves,
            saved_per_hand_g=sum(a["g"] for a in surface_data.SLIDES) - sum(masses),
            slot_to_edge_mm=h/2 - 19.2, flat_area_mm2=area, full_patch_mean_kPa=36_000/area,
            long_max_tension_lower_bound_N=max(seat_balance.lower("long", x, z, 36, True)
                                                 for x, z in contact),
            flat_load=load(h, n, 182), projected_tip_load=load(h, n))
    return dict(package=package_bounds(), travel=[travel(q) for q in (0, 46, 52, 54, 60)],
                profiles=out, qualified=False)


if __name__ == "__main__":
    print(json.dumps(results(), indent=2, allow_nan=False))
