"""cxloom03. Independent static limits outside the recorded task envelope."""
from math import acos, asin, atan2, cos, hypot, pi, sin
import json
import numpy as np

from . import harness_proxy as proxy, loom_guard as guard, loom_motion as motion

LINK = 365.
SHOULDER = np.array([40., 235., 0.])
PREVIOUS = [-92, 209, 100, -38, 261, 1365]


def upper(theta, lift, box, radius=41.):
    origin = SHOULDER + [0., 0., lift]
    elbow = origin + LINK*np.array([cos(theta), sin(theta), 0.])
    a, b = np.array(box[:3]), np.array(box[3:])
    center = (a+b)/2
    return proxy.segment_distance(origin-center, elbow-center, (b-a)/2)-radius


def limit(name, box, radius, height):
    """First contact turning the A shoulder inward from forward in the Z slab."""
    dx = SHOULDER[0]-box[3]
    if name == "compact_flat":
        # First graze at the front outer corner.
        dy = SHOULDER[1]-box[4]
        theta = -(atan2(dy, -dx)-asin(radius/hypot(dx, dy)))
    elif name == "portrait":
        # Distal endpoint reaches the right-hand plane first.
        theta = -pi/2 - asin((dx-radius)/LINK)
    else:
        # On rear obstacles the medial front corner is reached first.
        dy = SHOULDER[1]-box[1]
        theta = -pi/2 - acos(radius/hypot(dx, dy)) + atan2(dy, dx)
    if (abs(upper(theta, height, box, radius)) > 1.e-7 or
            upper(theta+1.e-5, height, box, radius) <= 0 or
            upper(theta-1.e-5, height, box, radius) >= 0):
        raise ArithmeticError("Check first-contact feature")
    return float(theta)


def report():
    obstacles = dict(original_post=PREVIOUS, protected_post=guard.GUARDS["post"],
                     cover=guard.GUARDS["cover"], **motion.LAPTOP)
    names = {k:{str(r):limit(k, box, r, 260. if k == "compact_flat" else 440.)
                for r in (26, 41)} for k, box in obstacles.items()}
    # Counterexamples for the hanging motor alone. The deck and tires are
    # unchanged from the reference chassis. Arm A only. No path assertion.
    wheel = np.array([160., 215., 85.])
    motor = np.array(motion.ELBOW["motor"])
    corner = np.r_[SHOULDER, SHOULDER] + motor
    corner[[2, 5]] = 250.-motor[[5, 2]]
    wheel_gap = float(np.linalg.norm(wheel-np.clip(wheel, corner[:3], corner[3:]))-85.)
    deck = motion.DECK["deck"]
    inboard = np.array([40., 35., 350.-112.])
    half = (motor[3:]-motor[:3])/2
    return dict(
        inward_first_contact_rad=names, radii_mm=[26, 41],
        inboard_lift_350_shoulder_minus_halfpi=dict(
            original_padded_link_mm=upper(-pi/2, 350., deck),
            proposed_motor_box_mm=float(guard.fit.margins(np.r_[inboard-half, inboard+half],
                                                            np.array(deck)))),
        upright_lift_250_shoulder_zero=dict(
            original_padded_link_mm=hypot(250.-85., 235.-215.)-41.-85.,
            proposed_motor_box_mm=wheel_gap),
        nominal_minimum_floor_gap_mm=170.-motor[5],
        minimum_no_overlap_at_laptop_plan_mm=motion.LAPTOP["compact_flat"][5]+motor[5],
        minimum_no_overlap_at_deck_plan_mm=deck[5]+motor[5])


if __name__ == "__main__":
    print(json.dumps(report(), indent=2))
