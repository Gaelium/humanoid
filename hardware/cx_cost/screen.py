"""Static screens, using only dimensions and assumptions in README.md.

These are rejection checks on proposed envelopes, not plant or safety tests.
Units are SI unless the result key specifies another unit.
"""
import json
from math import pi

G = 9.81
LB_KG = .45359237


def palm_screen():
    # robot/package.py at protected travel. These three servo boxes share x,z.
    roll_span = 74.2 - 28.8
    swept_jaw = 24.2 + 21.2 + 2 * 3.5
    required = 2 * roll_span + swept_jaw
    # Frozen flat_forearm moves the case but keeps the belt case x extent.
    belt_start = 365 - 263
    old_case_end = 365 - 208
    new_case_end = -10
    return {
        "swept_jaw_mm": swept_jaw,
        "checkpoint_worst_outer_margin_mm": 80 - 74.2,
        "slim_overhang_each_mm": 74.2 - 66,
        "zero_clearance_width_mm": required,
        "slim_width_deficit_mm": required - 2 * 66,
        "reference_belt_overlap_mm": old_case_end - belt_start,
        "flat_belt_gap_mm": belt_start - new_case_end,
    }


def stroke(low_mm, high_mm, spacer_mm):
    half = 61.4 + spacer_mm / 2   # two HGH15CA-sized blocks
    return {
        "stack_mm": 2 * half,
        "bottom_margin_mm": 170 - half - low_mm,
        "top_margin_mm": high_mm - 1300 - half,
    }


def post(ix_cm4, iy_cm4, kg_m, length=1.265, palm_kg=1.05):
    # Same lever arms as FABLE_COST §4.2, no composite action from the rail.
    moment = G * (1.93 * .18 + .7 * .55 + palm_kg * .80 + .6 * .85)
    def droop(inertia_cm4):
        rotation = moment * 1.1 / (69e9 * inertia_cm4 * 1e-8)
        return 1000 * .85 * rotation
    return {
        "arm_moment_Nm": moment,
        "hand_droop_x_mm": droop(ix_cm4),
        "hand_droop_y_mm": droop(iy_cm4),
        "post_plus_rail_kg": (kg_m + 1.45) * length,
    }


def structure():
    tube = (50.8**4 - (50.8 - 2 * 3.175)**4) / 12 / 1e4
    return {
        "original_stroke": stroke(100, 1365, 0),
        "extended_stroke": stroke(75, 1395, 8),
        "20-2040": post(4.5357, 1.2133, .0428 * LB_KG / .0254),
        "40-4040": post(13.787, 13.787, .1321 * LB_KG / .0254),
        "40-4040C": post(13.478, 13.478, 2.417, 1.32),
        "40-4040C_with_heavier_hand": post(13.478, 13.478, 2.417, 1.32, 1.455),
        "two_inch_tube": post(tube, tube, 1.12 * LB_KG / .3048, 1.32),
    }


def deck():
    # Test a single layer inside a 30 mm perimeter on the outboard base.
    opening = (492 - 60) * (360 - 60)
    batteries = 2 * 5.94 * 3.86 * 25.4**2
    motors = 2 * 57 * (76 + 116.5)
    converter = 88 * 160
    other = batteries + motors + converter
    return {
        "opening_mm2": opening,
        "remaining_broad_face_mm2": opening - other - 8 * 118 * 75.5,
        "remaining_edge_with_12mm_each_mm2": opening - other - 8 * 118 * (25.5 + 12),
    }


def free_drop_mm(delay_ms):
    """No arrest or counterweight, starting at the provisional descent limit."""
    t = delay_ms / 1000
    return 1000 * (.12 * t + .5 * G * t**2)


def electrical():
    per_arm = 7 * .9
    hot = 1 - .03 * (55 - 40)
    # Assumed cold copper without connectors, 10 ft one-way.
    loop = .0175 * 2 * 10 * .3048 / 2.5
    radius = 20 * .005 / (2 * pi)
    return {
        "factory_over_servo_limit_V": 13.2 - 12.6,
        "servo_rated_sum_A": 2 * per_arm,
        "servo_stall_sum_A": 14 * 2.7,
        "legacy_55C_continuous_A": 25 * hot,
        "successor_55C_continuous_A": 30 * hot,
        "drop_per_arm_at_rated_V": per_arm * loop,
        "loss_per_arm_at_rated_W": per_arm**2 * loop,
        "drop_per_arm_at_stall_V": 7 * 2.7 * loop,
        "lift_duty_Nm": 74 * radius / (2 * .85),
        "lift_peak_Nm": 106 * radius / (2 * .85),
        "lift_motor_rpm": 60 * 2 * .18 / (2 * pi * radius),
        "free_30ms_mm": free_drop_mm(30),
        "free_50ms_mm": free_drop_mm(50),
        "lean_dynamic_radius_mm": max(.30 * 1.1 * 6.8, .339 * 7.5, 2.9) * 25.4,
        "lean_cable_stock_kg": (52 * .06 + 20 * .102 + 20 * .043) * LB_KG,
    }


def screens():
    return dict(palm=palm_screen(), structure=structure(), deck=deck(), electrical=electrical())


if __name__ == "__main__":
    print(json.dumps(screens(), indent=2))
