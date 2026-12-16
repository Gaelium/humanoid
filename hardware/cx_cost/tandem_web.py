"""Analytic web, seating and cost sensitivities for the H50 jaw support.

X is reach, Y the sliding direction, Z the jaw span. Lengths and section
properties use mm. The four profiles are alternative cross sections of the
tail, up to the old root at Y=-12.5. The final rib runs through that root.
"""
from decimal import Decimal
import json
from math import pi, sqrt, tanh

import numpy as np

from . import audit, hand_fit
from .tandem import H50, HOLE_Z, external, maximize

WEB = (118.4, 121., -22.8, -.12)
ANGLES = {
    "flat": (WEB,),
    "short": (WEB, (108.8, 118.4, -22.8, -20.85)),
    "full": (WEB, (103.9, 118.4, -22.8, -20.85)),
    "rib": (WEB, (110., 118.4, -22.8, -20.85), (103.9, 110., -22.8, -17.4)),
}
BORE = 1.6
RECESS = 2.6
DEPTH = .5


def holes(t):
    """Generate x segments with radius linearly interpolated on each."""
    x0 = WEB[0]
    x3 = x0+t
    x2 = x3-DEPTH
    x1 = x2-(RECESS-BORE)
    if x1 <= x0:
        raise ValueError("No residual thickness")
    return [(x0, x1, BORE, BORE), (x1, x2, BORE, RECESS), (x2, x3, RECESS, RECESS)]


def section(shape, drilled):
    """Signed areas, centroidal second moment matrix and outside corners."""
    rows, vertices = [], []
    for x0, x1, z0, z1 in ANGLES[shape]:
        a, b = x1-x0, z1-z0
        rows.append((a*b, np.array([x0+x1, z0+z1])/2, np.diag([a*a, b*b])/12))
        vertices.extend((x, z) for x in (x0, x1) for z in (z0, z1))
    if drilled:
        # Cut at both hole centers. The required x integrands are at most
        # cubic even on the conical segment. Two-point Gauss is exact.
        for x0, x1, r0, r1 in holes(2.6):
            for u in (-1/sqrt(3), 1/sqrt(3)):
                x = (x0+x1+u*(x1-x0))/2
                r = (r0+r1+u*(r1-r0))/2
                for z in HOLE_Z:
                    rows.append((-(x1-x0)*r, np.array([x, z]), np.diag([0., r*r/3])))
    area = sum(w for w, _, _ in rows)
    cg = sum(w*p for w, p, _ in rows)/area
    moment = sum(w*(v + np.outer(p-cg, p-cg)) for w, p, v in rows)
    return area, moment, np.array(vertices)-cg


def beam(shape, drilled, heel, nose, layout=H50):
    """Simply supported strip loaded by the leading end couple.

    Use the same equivalent section along the entire unsupported span.
    No local stress concentration, joint or torsional compliance included.
    """
    area, moment, vertices = section(shape, drilled)
    loads = external(heel, nose, layout.front)
    # For traction along Y, first moments in X,Z are Mz, -Mx.
    rhs = 1000*np.array([[0., 0., 0., 0., 1.], [0., 0., -1., 0., 0.]])
    curvature = np.linalg.solve(moment, rhs)
    v = curvature.T @ vertices.T
    stress, _ = maximize(loads, np.hstack((v, -v)))
    # Midpoint X deflection = M L²/(16 E I) for simply supported end couple.
    flex, _ = maximize(loads, np.column_stack([curvature[0], -curvature[0]]))
    return dict(area_mm2=area, weak_mm4=np.linalg.eigvalsh(moment)[0],
                peak_bending_MPa=stress, tripled_bending_MPa=3*stress,
                midpoint_x_mm_at_69GPa=flex * layout.pitch**2 / (16 * 69000.),
                E_GPa_for_point_2mm=flex * layout.pitch**2 / (16 * .2 * 1000))


def torsion_rectangle(w, h):
    """Saint-Venant torsion constant of a solid rectangle, 32 odd terms."""
    a, b = max(w, h), min(w, h)
    series = sum(tanh(n*pi*a/(2*b))/n**5 for n in range(1, 64, 2))
    return a*b**3/3 * (1 - 192*b*series/(a*pi**5))


def twist(shape, heel, nose, layout=H50):
    """Roll-only sensitivity with isolated solid rectangles in parallel.

    All rectangles see the same twist. No shear offsets, fillets, holes,
    warping restraint, joints, or claimed lower bound on actual stiffness.
    """
    axis = np.array([0., 0., 0., 1., 0.])
    torque, _ = maximize(external(heel, nose, layout.front), np.column_stack((axis, -axis)))
    j = sum(torsion_rectangle(x1-x0, z1-z0) for x0, x1, z0, z1 in ANGLES[shape])
    angle = 1000*torque*layout.pitch/(26000*j)
    edge = angle * (WEB[3] - WEB[2])
    return dict(J_parallel_mm4=j, peak_roll_Nm=torque, full_roll_rad=angle,
                full_roll_edge_mm=edge, fraction_at_point_2mm=.2/edge)


def seat():
    """Ideal 90 degree seat at the shank intersection. Tolerances unknown."""
    recess = DEPTH + (RECESS-1.5) - 1.30
    penetration = [5 + recess - t for t in (2.6, 3.)]
    return dict(recess_mm=recess, nominal_penetration_mm=penetration,
                minimum_bottom_reserve_mm=3-max(penetration),
                thread_pitch_counts=[x/.5 for x in penetration],
                upper_ligament_mm=WEB[3]-max(HOLE_Z)-RECESS,
                rear_ligament_mm=H50.rows[0]-H50.tail-RECESS,
                web_to_web_mm=-2*WEB[3], web_to_stem_mm=121.4-WEB[1],
                rib_to_block_mm=110.4-110, rib_to_spine_mm=17.4-17,
                tab_to_block_mm=20.85-20.5, tab_to_shield_mm=23.2-22.8)


def frustum(length, r, s):
    return pi*length*(r*r+r*s+s*s)/3


def volume_delta(shape, layout=H50):
    """Delta vs one F45 long stem. The 3 mm positive web is preserved."""
    old = 1.8*pi*BORE**2 + frustum(1.2, BORE, 2.8)
    new = sum(sum(frustum(b-a, r, s) for a, b, r, s in holes(t))
              for t in (2.6,)*6 + (3.,)*2)
    delta = (-layout.tail*2.6 - 14*3)*(WEB[3]-WEB[2])
    for x0, x1, z0, z1 in ANGLES[shape][1:]:
        delta += (-layout.tail-12.5)*(x1-x0)*(z1-z0)
    if shape == "rib":
        delta += (14.5+12.5)*(110-103.9)*(20.85-17.4)
    return delta + 4*old - new


def mass(shape, heel, nose, layout=H50):
    """Whole A mass increment, excluding unweighed fasteners and new guards."""
    saved = sum(hand_fit.slide(i, 104, 64)[0] - hand_fit.slide(i, heel, nose, long=True)[0]
                for i in (0, 1))
    old = json.loads((hand_fit.CAD / "seated.json").read_text())["designs"]["long"]
    volume = old["files"]["stem"]["check"]["volume_mm3"]  # archived mesh
    new = volume + volume_delta(shape, layout)
    delta = 2*(new*.00270 - volume*.00124)
    guides = layout.geometry()["guide_delta_g"]
    return dict(one_stem_estimated_mm3=new, one_stem_estimated_g=new*.00270,
                two_stem_delta_g=delta, guide_delta_g=guides, long_trim_delta_g=-saved,
                hand_delta_g=delta+guides-saved)


def cost():
    """Family ceiling sensitivity for one A hand. No comparable rated quote."""
    lean = audit.resolve(audit.read("bom.csv"), audit.read("substitutions.csv"), "lean")
    scenario = audit.scenario(lean)
    phases = scenario["phases"]
    # Two rail sets replace two original A sets. B stays unchanged.
    d = Decimal
    delta = dict(guide_family_proxy=2*d("74.95"), removed_guides=-2*d(lean["guide"]["usd"]),
                 stock=d("112.79"), reduced_screws=16*d(".20"), extra_anchors=6*d(".20"),
                 added_shop=2*d(lean["finish_hand"]["usd"]))
    goods = phases["repeat"] + phases["mobile"] + sum(delta.values())
    test = audit.delivered(goods, phases["freight"]+30)
    return dict(changes_usd=delta, added_freight_usd=30, dry_cradle_usd=test,
                delta_usd=test["total"]-scenario["cradle"]["total"],
                qualified_delivered_usd=None)


def summary():
    shapes = {shape: dict(gross=beam(shape, False, 64, 48), net=beam(shape, True, 64, 48),
                          roll=twist(shape, 64, 48), mass=mass(shape, 64, 48))
              for shape in ANGLES}
    return dict(layout="H50", heel_nose_mm=(64, 48), seats=seat(), shapes=shapes,
                cost=json.loads(json.dumps(cost(), default=str)))
