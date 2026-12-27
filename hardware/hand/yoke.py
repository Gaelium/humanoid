"""The rest of the wrist: yoke, teeth, yaw joint, belt and cables, drawn in wristcad.py. A CONCEPT, all calculated, nothing measured. The unit with the force sensor stands in cell.py.

  python -m hardware.hand.yoke              every part with its load and its limit, the play of the joints, the cables, and what nobody knows

FROM THE PITCH AXIS UP. The M6 of the unit turns in two bearings 609, one in each arm. The arms are sheets of .250 inch, tied by two cross plates whose tabs sit in slots of the arms: the tabs carry what goes
along the sheet, two M5 on each side what bends it outwards. A tube of 20 mm is glued into both cross plates and is the spindle of the yaw joint. It turns in two bearings 6804 in a
printed block on the end of the forearm tube. All cables go through it.
LOADS. The cases of cell.py, moved up from the seat of the axle. The largest side force, bending, twist and push of different runs are taken together and in the worst directions, so the moment at the yaw joint is
strict: 47 N m for the largest loads of the runs, where a push of 343 N alone gives 35.
TORQUE FOR THE M5 OF THE ARMS: 3 N m and not more. Their nuts press on the edge of a 6061 sheet, 16 mm2, and 3 N m already ask 188 to 245 MPa of it.
TEETH. Bending by Lewis, all load on one tooth, no factor for speed or wear. In a crash the teeth feel more than the servo gives: the arm turns the servo backwards. SHARE of the moment goes to the more
loaded side. Module 1, 20 degrees, cut by a laser: the shop holds +-.13 mm, so PLAY is cut into the flanks. Nobody has let such a pair run.
ONE SERVO AT EACH SIDE OF THE PITCH. If both pull in the same direction, the play shows at every change of direction. If they pull a little against each other it does not, for the price of that
torque. The simulated robot has 3.5 mrad of play in each wrist joint, play() says what these parts give. No one has simulated the larger number for pitch, roll and yaw together.
CABLES. The wires of the roll servos and of the jaw servo lie as a loose coil of COIL turns around the four spacers, between the spool and the roll wheel: coil() gives its radius at both ends of the roll. The wires
of the bar, its converter and of that coil pass the pitch axis in a loop of about 125 mm beside the unit, NOT DRAWN, and go up through the spindle and into the forearm tube through its slot.
HOW FAR UP. The simulated pitch joint turns from 58 degrees up to 103 down whatever the roll is. Here the palm or a roll servo meets the arms first, after 19 to 29 degrees: manifest.json, swing. A program
that lifts the hand further can not be driven by this wrist as drawn. In the 56 runs of pkg5-unit60 no hand
pointed up by more than 1.4 degrees, simulated.
"""
from math import cos, hypot, pi, radians

from . import cell, joint, params as P, wristparams as W

SHARE = .6                  # of a joint's torque on the more loaded of its two servos, as robot/wrist_load.py takes it
LEWIS = {20: .322, 34: .371, 44: .398}                  # form factor of a tooth of 20 degrees, full depth, from tables read by a study
STEEL_YIELD = 360.          # MPa, 4130 sheet as bought, annealed, from memory
BALL609, BALL6804 = 1400., 2320.                        # N standing still: Koyo 609, 1.40 kN; SKF 6804, 2.32 kN, 123bearing.com. Cheap 6804 name 1500 to 2460. Search results of 27 December 2026
ARMS = 3.                   # N m on the M5 of the arms, see above
BELT = 585.                 # N allowed in one strand of an HTD 5M belt 9 mm wide, by the catalogue that a study read
LASH = .5, 1.3              # degrees of play at the horn of an STS3215: its data sheet, and a published bench test under one-sided load, both as a study read them
ROLL_TURN = 136.9           # degrees by which the simulated roll joint turns to either side, robot/wrist_load.py
SPINDLE_LOW = W.YAW_Z[0] + W.YAW_BALL[2] / 2.
SPAN = W.YAW_Z[1] - W.YAW_Z[0]


def at_yaw(name):
    """(N m across the spindle at the lower yaw bearing, N across it)"""
    c = cell.cases()[name]
    force = hypot(c["side"], cell.PUSH)
    return c["bend"] + 1e-3 * c["side"] * P.AXLE_SEAT + 1e-3 * force * SPINDLE_LOW, force


def tooth(pair, joint_Nmm, wide):
    """{wheel or pinion: MPa} at the root of one tooth that takes SHARE of a joint's torque."""
    big, small = W.TEETH[pair]
    force = SHARE * joint_Nmm / (big / 2.)
    return {n: force / (wide * LEWIS[z]) for n, z in (("wheel", big), ("pinion", small))}


def margins(name="palm"):
    """Like cell.margins(): (part, what is asked, value, limit, unit)."""
    c, (moment, across) = cell.cases()[name], at_yaw(name)
    low = 1e3 * c["bend"] + c["side"] * P.AXLE_SEAT                 # N mm at the pitch axis
    mid = W.ARM[0] + W.BALL[2] / 2.                                 # |y| of the bearings in the arms
    pull = low / (2. * mid) + cell.PUSH / 2.                        # N on one arm, along the forearm
    stall = W.STALL_NM * 1e3 / (W.TEETH["pitch"][1] / 2.) / cos(radians(20.))
    a6, wide, t = joint.YIELD["6061-T6"], W.ARM_WIDE, W.SHEET4
    side, z = W.ARM_WIDE - 11.8, W.CROSS[0][0]                      # what stays beside the hole for the horn; root of the arm
    hole = 6. * (pull / 2. * 5.) / (t * side**2) + pull * W.AXIS / (11.8 + wide) / (t * side) + 6. * c["side"] * (z - W.AXIS) / (2. * side * t**2)
    root = 6. * c["side"] * z / (26. * t**2) + 6. * pull * z / (t * 42.**2)
    bolt = joint.tension(cell.WEAK, ARMS, 5.)
    turn = pull * sum(W.CROSS[0] + W.CROSS[1]) / 4.                 # N mm that turn one arm on its four tabs
    spot = hypot(W.SLOTS[0], .5 * (W.CROSS[1][0] - W.CROSS[0][0]))
    tab = turn / (4. * spot) + pull / 4.
    r, d = (v / 2. for v in W.SPINDLE)
    m = 1e3 * moment
    yaw = m / SPAN + across
    top, block = W.BLOCK["z"][1] - W.FORE_TUBE["z"] - W.FORE_TUBE["size"] / 2., W.YAW_BALL
    pitch = max(low, W.STALL_NM * 1e3 * W.TEETH["pitch"][0] / W.TEETH["pitch"][1] / SHARE)
    roll = max(1e3 * c["twist"], W.STALL_NM * 1e3 * W.TEETH["roll"][0] / W.TEETH["roll"][1] / SHARE)
    a, b = tooth("pitch", pitch, min(W.GEAR_Y[1], W.PINION[1]) - max(W.GEAR_Y[0], W.PINION[0])), tooth("roll", roll, W.SHEET19)
    belt = 2. * W.STALL_NM * 1e3 / (W.PULLEY["servo"] * W.PULLEY["pitch"] / (2. * pi)) + 60.
    return [("bearings 609", "one of them, with a servo at stall", hypot(pull, c["side"] / 2.) + stall, BALL609, "N"),
            ("arms", "stress beside the hole for the horn", hole, a6, "MPa"),
            ("arms", "stress at the cross plates, all side force on one arm", root, a6, "MPa"),
            ("arms on cross plates", "pull on the upper M5", c["side"] * z / (W.CROSS[1][0] - W.CROSS[0][0]), bolt, "N"),
            ("arms on cross plates", "nut on the edge of the sheet, 30 % too tight", joint.tension(1.3, ARMS, 5.) / (2.5 * t), a6, "MPa"),
            ("arms on cross plates", "pressure at one tab", tab / t**2, a6, "MPa"),
            ("cross plates", "twist of one plate, shear", 2. * tab * mid / (.3 * 36. * t**2), .577 * a6, "MPa"),
            ("spindle", "bending below the lower bearing", m / (pi * (r**4 - d**4) / (4. * r)), a6, "MPa"),
            ("spindle", "pressure in the two cross plates", m / (W.CROSS[1][0] - W.CROSS[0][0]) / (2. * r * t), a6, "MPa"),
            ("spindle", "glue, all of a push along it", cell.PUSH / (4. * pi * r * t), 5., "MPa"),
            ("yaw bearings 6804", "the lower one, standing still", yaw, BALL6804, "N"),
            ("yaw pulley", "its two set screws carry the hand and a side force", (c["side"] + 15.) / (2. * 3. * 7.6), joint.WORST[0], "MPa"),
            ("block", "seat of a bearing presses the plastic", yaw / (block[1] * block[2]), joint.WORST[0], "MPa"),
            ("block", "bending beside the bearings", 6. * m / ((2. * W.BLOCK["wide"] - block[1] + 0.) * (W.BLOCK["z"][1] - W.BLOCK["low"])**2), joint.WORST[1], "MPa"),
            ("block", "wall above the forearm tube", 6. * (1.5 * m / 56.) * W.FORE_TUBE["size"] / 12. / (28. * top**2), joint.WORST[1], "MPa"),
            ("pitch wheels", "root of a tooth, aluminium", a["wheel"], joint.YIELD["7075-T6"], "MPa"),
            ("pitch pinions", "root of a tooth, steel", a["pinion"], STEEL_YIELD, "MPa"),
            ("roll wheel", "root of a tooth, aluminium", b["wheel"], joint.YIELD["7075-T6"], "MPa"),
            ("roll pinions", "root of a tooth, aluminium", b["pinion"], joint.YIELD["7075-T6"], "MPa"),
            ("horn screws", "four M3 of a pitch pinion, shear", (W.STALL_NM * 1e3 / (4. * P.HORN) + stall / 4.) / 4.49, .577 * cell.YIELD["screw"], "MPa"),
            ("yaw belt", "one strand, both servos at stall", belt, BELT, "N")]


OPEN = {
    "shaft of the pitch servo": f"the teeth push it sideways with {W.STALL_NM * 1e3 / 10. / cos(radians(20.)):.0f} N at stall. No page names a limit, and the idle side of the servo is not held",
    "case of the pitch servo": "three 2 mm screws in plastic hold the same force. The hand holds its servos in the same way, with less",
    "teeth": "wear of laser-cut aluminium on steel and on aluminium",
    "brake": "hardware/BOM.md has a spring brake for each pitch joint. There is no place for it here. Without power the hand drops, slowed by the servos alone",
    "belt": "at stall of both servos it is near the end of its catalogue. Its cover is not drawn",
    "loop at the pitch axis": "about 125 mm of cable, not drawn",
    "tabs": f"cut with +-{W.CUT_TOL} mm they may have .1 to .2 mm of play in their slots. The M5 hold them by friction up to about 6 N m for each arm. Fill the slots with epoxy at the end",
    "a blow on the servo case": "the pitch servos stand outside the arms and are hit first"}


def play():
    """mrad of play at each joint: (least, most) of teeth and servo together, without one servo pulling against the other."""
    out = {}
    for name, ratio in (("pitch", W.TEETH["pitch"][0] / W.TEETH["pitch"][1]), ("roll", W.TEETH["roll"][0] / W.TEETH["roll"][1]), ("yaw", W.PULLEY["yaw"] / W.PULLEY["servo"])):
        teeth = 0. if name == "yaw" else 1e3 * W.PLAY / (W.TEETH[name][0] / 2.)
        out[name] = tuple(round(teeth + 1e3 * radians(v) / ratio, 1) for v in LASH)
    return out


def coil():
    """(mm of each wire in the coil at the roll joint, so that it just lies on the spool when it is wound up; radius outside when it is let loose; mm that its turns need side by side)"""
    turns, more, thick = 2. * pi * W.COIL["turns"], radians(ROLL_TURN), max(W.COIL["wires"])
    long = (W.COIL["r"][0] + thick / 2.) * (turns + more)
    return long, long / (turns - more) + thick / 2., W.COIL["turns"] * sum(W.COIL["wires"])


def main():
    print("CONCEPT of the yoke, the drives and the yaw joint. Calculated, nothing built or measured.")
    for name, text in (("x 1.5", "1.5 times the largest load of a robot that never tips over, with a push of 343 N"), ("palm", "all that the printed palm holds, with a push of 343 N")):
        print(f"\n{text}: {at_yaw(name)[0]:.0f} N m at the yaw joint")
        cell.show(margins(name))
    print("\nPlay in mrad: " + ", ".join(f"{k} {a:.0f} to {b:.0f}" for k, (a, b) in play().items()) + ". The simulated robot has 3.5.")
    long, loose, wide = coil()
    print(f"Coil at the roll joint: {long:.0f} mm of each wire. Wound up it lies on the spool, let loose it reaches a radius of {loose:.1f} mm, room for {W.COIL['r'][1]}. "
          f"Side by side its turns need {wide:.1f} mm, room for {W.COIL['x'][1] - W.COIL['x'][0]:.1f}.")
    print("\nNOT KNOWN, so the drives stay a concept:")
    for k, v in OPEN.items():
        print(f"  {k}: {v}.")


if __name__ == "__main__":
    main()