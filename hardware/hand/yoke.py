"""The rest of the wrist: yoke, teeth, yaw joint, belt and cables, drawn in wristcad.py. A CONCEPT, all calculated, nothing measured. The unit with the force sensor stands in cell.py.

  python -m hardware.hand.yoke              every part with its load and its limit, the play of the joints, the cables, and what nobody knows

FROM THE PITCH AXIS UP. The M6 of the unit turns in two bearings 609, one in each arm. The arms are sheets of .250 inch, tied by two cross plates whose tabs sit in slots of the arms: the tabs carry what goes
along the sheet, two M5 on each side what bends it outwards. A tube of 20 mm is glued into both cross plates and is the spindle of the yaw joint. It turns in two bearings, 6904 below and 6804 above, in a
printed block on the end of the forearm tube. All cables go through it. The arms pass 1.2 mm under the block when the hand turns around z: manifest.json, swing. In the first drawing of 27 December they ran
into it after 11 degrees; a separate reader saw it, the check of that day never turned this joint.
LOADS. The cases of cell.py, moved up from the seat of the axle. The largest side force, bending, twist and push of different runs are taken together and in the worst directions, so the moment at the yaw joint is
strict: 70 N m at 1.5 times the largest loads of the runs, where a push of 343 N alone gives 35.
THE YAW BELT DOES NOT HOLD ALL OF THAT. about_yaw() is what turns the hand around the spindle, by the same rule as at the pitch teeth: a crash turns the servos backwards. At the largest load of
the runs the belt is asked for just what its catalogue allows. At 1.5 times that load it is one and a half times as much and a third of what breaks it, so it may jump a tooth. Then the hand swings aside and the zero of the yaw joint is lost, but nothing
falls: spindle and bearings carry the hand, not the belt. GIVES names this row. With both servos at stall the belt is at two thirds. A belt 15 mm wide would hold at 1.5 times the largest load, and stand
6 mm higher, where cabinets were hit in the simulation.
THE PRINTED BLOCK is the part with the least to spare. Finite elements, bricks of 1.25 mm, push of both bearings on their seats in five directions at all that the palm holds, the forearm tube a stiff
body that only presses: 29.4 of 30 MPa along the layers and 14.6 of 15 across them, so nothing to spare. The formulas of the first drawing said 18 and never asked what pulls the layers apart: that block
held the tube on 56 mm and had 23 to 33 MPa across the layers at a sharp edge, at 1.5 times the largest load. Now it is 104 mm and the edges beside and in front of the tube are round. Four upright screws
through the layers did not help, on paper: the peak is too narrow for them. Nobody has pulled at a print like this one: a trial has to come first.
TORQUE FOR THE M5 OF THE ARMS: 3 N m and not more. Their nuts press on the edge of a 6061 sheet, 16 mm2, and 3 N m already ask 188 to 245 MPa of it.
TEETH. teeth.root(): bending of the tooth as it is drawn, but thinner by the .127 mm that the shop may miss, all load on the tip of one tooth, no factor for speed or wear. In a crash the teeth feel more than
the servo gives: the arm turns the servo backwards. SHARE of the moment goes to the more loaded side. Plane finite elements of the pinion, squares of .03 to .05 mm, show 1.6 times as much in the round
corner itself, so at all that the palm holds the steel yields there. Once is no harm. How often it may happen nobody has calculated.
The first drawing of 27 December had pinions of two loose sheets with sharp corners, and this file said 346 MPa. The same reader found 479 to 546 for the tooth that was drawn. Now one sheet of .250 inch
carries, its teeth stand further out, W.SHIFT, and the yield strength is that of the shop's page. PLAY is cut into the flanks. Nobody has let such a pair run.
ONE SERVO AT EACH SIDE OF THE PITCH. If both pull in the same direction, the play shows at every change of direction. If they pull a little against each other it does not, for the price of that
torque. The simulated robot has 3.5 mrad of play in each joint by design and 15 in the condition firstbuild. play() says what these parts give.
CABLES. The wires of the roll servos and of the jaw servo lie as a loose coil of COIL turns around the four spacers, between the spool and the roll wheel: coil() gives its radius at both ends of the roll and
the width of the three turns that lie side by side over a part of the way round. The wires of the bar, its converter and of that coil pass the pitch axis in a loop of about 125 mm beside the unit, NOT DRAWN,
and go up through the spindle and into the forearm tube through its slot. That loop pulls and pushes a little at the foot, past the sensor: some tenths of a newton that change with the pitch angle, a
guess, and in no figure of cell.py.
HOW FAR UP. The simulated pitch joint turns from 58 degrees up to 103 down whatever the roll is. Here the palm, a roll servo or the coil meets the arms or a pinion first, after 19 to 21 degrees: manifest.json, swing. A program
that lifts the hand further can not be driven by this wrist as drawn. In the 56 runs of pkg5-unit60 no hand pointed up by more than 1.4 degrees, simulated.
"""
from math import ceil, cos, hypot, pi, radians

from . import cell, joint, params as P, teeth, wristparams as W

SHARE = .6                  # of a joint's torque on the more loaded of its two servos, as robot/wrist_load.py takes it
STEEL_YIELD = 435.          # MPa, 4130 sheet, annealed: sendcutsend.com/materials/4130-chromoly, read 27 December 2026
BALL609, BALL6804, BALL6904 = 1400., 2320., 3550.       # N standing still. Koyo 609, 1.40 kN; SKF 6804, 2.32 kN, 123bearing.com, search results; 6904-2RS, 800 lbf, bearingsdirect.com, its page. SKF gives its own
                            # 61904 3.65 kN. All 27 December 2026. A cheap 6804 with 1500 N would do above
ARMS = 3.                   # N m on the M5 of the arms, see above
BELT, BREAKS = 585., 2340.  # N in one strand of an HTD 5M belt 9 mm wide, allowed and where it breaks: 650 and 2600 N for 10 mm, neoprene with glass cords, zzr-parts.com/timing-belt/htd/5m-neoprene,
                            # read 27 December 2026. Another catalogue allows 190 to 300 N, as a study read it in a search result
TIGHT = 60.                 # N with which the belt is laid on
GLUE = 5.                   # MPa asked of epoxy at most. Its sheets promise 15 and more on clean metal
LASH = .5, 1.3              # degrees of play at the horn of an STS3215: its data sheet, and a published bench test under one-sided load, both as a study read them
ROLL_TURN = 136.9           # degrees by which the simulated roll joint turns to either side, robot/wrist_load.py
SPINDLE_LOW = W.YAW_Z[0] + W.YAW_BALL[0][2] / 2.
SPAN = W.YAW_Z[1] + W.YAW_BALL[1][2] / 2. - SPINDLE_LOW
BLOCK_NM = .384, .191       # MPa in the worst brick of the printed block for 1 N m across the spindle, along and across its layers: see THE PRINTED BLOCK
GIVES = "yaw belt",         # rows that are over their limit in a crash, see above. The test knows no other


def at_yaw(name):
    """(N m across the spindle at the lower yaw bearing, N across it)"""
    c = cell.cases()[name]
    force = hypot(c["side"], c["push"])
    return c["bend"] + 1e-3 * c["side"] * P.AXLE_SEAT + 1e-3 * force * SPINDLE_LOW, force


def about_yaw(name):
    """N mm around the spindle: both yaw servos at stall, or bending and side force of a crash, if that is more."""
    c = cell.cases()[name]
    return max(1e3 * c["bend"] + c["side"] * P.AXLE_SEAT, 2e3 * W.STALL_NM * W.PULLEY["yaw"] / W.PULLEY["servo"])


def about_pitch(name):
    """The same around the pitch axis, for both servos together."""
    c = cell.cases()[name]
    return max(1e3 * c["bend"] + c["side"] * P.AXLE_SEAT, W.STALL_NM * 1e3 * W.TEETH["pitch"][0] / W.TEETH["pitch"][1] / SHARE)


def tooth(pair, joint_Nmm, wide):
    """{wheel or pinion: MPa} at the root of one tooth that takes SHARE of a joint's torque and was cut CUT_TOL too thin."""
    force = SHARE * joint_Nmm / (W.TEETH[pair][0] / 2.)
    return {n: force / wide * teeth.root(z, W.PLAY + 2. * W.CUT_TOL, s * W.SHIFT[pair], W.CORNER[pair])[0] for n, z, s in zip(("wheel", "pinion"), W.TEETH[pair], (-1., 1.))}


def margins(name="palm"):
    """Like cell.margins(): (part, what is asked, value, limit, unit)."""
    c, (moment, across) = cell.cases()[name], at_yaw(name)
    low = 1e3 * c["bend"] + c["side"] * P.AXLE_SEAT                 # N mm at the pitch axis
    mid = W.ARM[0] + W.BALL[2] / 2.                                 # |y| of the bearings in the arms
    pull = low / (2. * mid) + c["push"] / 2.                        # N on one arm, along the forearm
    stall = W.STALL_NM * 1e3 / (W.TEETH["pitch"][1] / 2.) / cos(radians(20.))
    a6, a7, wide, t = joint.YIELD["6061-T6"], joint.YIELD["7075-T6"], W.ARM_WIDE, W.SHEET4
    side, z = W.ARM_WIDE - 11.8, W.CROSS[0][0]                      # what stays beside the hole for the horn; root of the arm
    hole = 6. * (pull / 2. * 5.) / (t * side**2) + pull * W.AXIS / (11.8 + wide) / (t * side) + 6. * c["side"] * (z - W.AXIS) / (2. * side * t**2)
    root = 6. * c["side"] * z / (26. * t**2) + 6. * pull * z / (t * 42.**2)
    bolt = joint.tension(cell.WEAK, ARMS, 5.)
    turn = pull * sum(W.CROSS[0] + W.CROSS[1]) / 4.                 # N mm that turn one arm on its four tabs
    spot = hypot(W.SLOTS[0], .5 * (W.CROSS[1][0] - W.CROSS[0][0]))
    tab = turn / (4. * spot) + pull / 4.
    r, d = (v / 2. for v in W.SPINDLE)
    m, about = 1e3 * moment, about_yaw(name)
    yaw, high = m / SPAN + across, m / SPAN
    (_, big, deep), (_, small, thin) = W.YAW_BALL
    pitch, one = about_pitch(name), SHARE * about_pitch(name) * W.TEETH["pitch"][1] / W.TEETH["pitch"][0]            # N mm on the pinion of the more loaded side
    push_ = one / (W.TEETH["pitch"][1] / 2.) / cos(radians(20.))
    roll = max(1e3 * c["twist"], W.STALL_NM * 1e3 * W.TEETH["roll"][0] / W.TEETH["roll"][1] / SHARE)
    a, b = tooth("pitch", pitch, W.mesh()), tooth("roll", roll, W.SHEET19)
    strand = about / (W.PULLEY["yaw"] * W.PULLEY["pitch"] / (2. * pi)) + TIGHT
    pin = about * W.PULLEY["servo"] / W.PULLEY["yaw"] / 2. / (4. * P.HORN)              # N on one set screw of a yaw servo's horn
    return [("bearings 609", "one of them, with a servo at stall", hypot(pull, c["side"] / 2.) + stall, BALL609, "N"),
            ("arms", "stress beside the hole for the horn", hole, a6, "MPa"),
            ("arms", "stress at the cross plates, all side force on one arm", root, a6, "MPa"),
            ("arms on cross plates", "pull on the upper M5", c["side"] * z / (W.CROSS[1][0] - W.CROSS[0][0]), bolt, "N"),
            ("arms on cross plates", "nut on the edge of the sheet, 30 % too tight", joint.tension(1.3, ARMS, 5.) / (2.5 * t), a6, "MPa"),
            ("arms on cross plates", "pressure at one tab", tab / t**2, a6, "MPa"),
            ("cross plates", "twist of one plate, shear", 2. * tab * mid / (.3 * 36. * t**2), .577 * a6, "MPa"),
            ("spindle", "bending below the lower bearing", m / (pi * (r**4 - d**4) / (4. * r)), a6, "MPa"),
            ("spindle", "pressure in the two cross plates", m / (W.CROSS[1][0] - W.CROSS[0][0]) / (2. * r * t), a6, "MPa"),
            ("spindle", "glue in the cross plates, a push and the yaw torque", hypot(c["push"], about / r) / (4. * pi * r * t), GLUE, "MPa"),
            ("yaw bearing 6904", "the lower one, standing still", yaw, BALL6904, "N"),
            ("yaw bearing 6804", "the upper one, standing still", high, BALL6804, "N"),
            ("yaw ring", "a push presses it on the lower bearing", c["push"] / (pi * (12.**2 - 10.1**2)), joint.WORST[0], "MPa"),
            ("yaw pulley", "glue on the spindle, all the yaw torque", about / r / (4. * pi * r * W.SHEET19), GLUE, "MPa"),
            ("block", "seat of a bearing presses the plastic", max(yaw / (big * deep), high / (small * thin)), joint.WORST[0], "MPa"),
            ("block", "finite elements, pull along the layers", BLOCK_NM[0] * moment, joint.WORST[1], "MPa"),
            ("block", "finite elements, pull across the layers", BLOCK_NM[1] * moment, joint.WORST[0], "MPa"),
            ("pitch wheels", "root of a tooth, aluminium", a["wheel"], a7, "MPa"),
            ("pitch pinions", "root of a tooth, steel", a["pinion"], STEEL_YIELD, "MPa"),
            ("roll wheel", "root of a tooth, aluminium", b["wheel"], a7, "MPa"),
            ("roll pinions", "root of a tooth, aluminium", b["pinion"], a7, "MPa"),
            ("horn screws", "four M3 of a pitch servo, shear", (one / (4. * P.HORN) + push_ / 4.) / 4.49, .577 * cell.YIELD["screw"], "MPa"),
            ("pins of a pitch pinion", "press on the disc", (one / (2. * W.DOWEL[0]) + push_ / 2.) / (W.DOWEL[1] * W.SHEET8), a6, "MPa"),
            ("yaw servo pulleys", "four set screws of the horn press the plastic", pin / (3. * W.PULLEY["pins"]), joint.WORST[0], "MPa"),
            ("yaw belt", "one strand, what the catalogue allows", strand, BELT, "N"),
            ("yaw belt", "one strand, where it breaks", strand, BREAKS, "N")]


OPEN = {
    "shaft of the pitch servo": f"the teeth push it sideways with {W.STALL_NM * 1e3 / 10. / cos(radians(20.)):.0f} N at stall, and with more when a crash turns it backwards. No page names a limit, and the idle side of the servo is not held",
    "case of the pitch servo": "three 2 mm screws in plastic hold the same force. The hand holds its servos in the same way, with less",
    "teeth": "wear of laser-cut aluminium on steel and on aluminium, and how even the laser cuts gaps of 1.1 to 1.2 mm in sheets of 4.8 and 6.35 mm",
    "brake": "hardware/BOM.md has a spring brake for each pitch joint. There is no place for it here. Without power the hand drops, slowed by the servos alone",
    "belt": "in a crash it gets more than its catalogue allows and may jump a tooth, see above. At what force a belt this loose jumps nobody has looked up. Its cover is not drawn",
    "loop at the pitch axis": "about 125 mm of cable, not drawn, and its small pull on the force reading",
    "tube": "how much the bought tube is thicker or thinner than 20 mm. It has to slide into both yaw bearings: emery cloth if it is too thick",
    "a blow on the servo case": "the pitch servos stand outside the arms and are hit first"}


def play():
    """mrad of play at each joint, teeth and servo together, without one servo pulling against the other: {joint: (teeth as drawn, the better servo; the worse servo; teeth and distance as far off as
    CUT_TOL allows, the worse servo; with the best of the three pinions of the first order, W.PLAYS, if the shop cuts exactly, the better servo)}. Not in it: the .2 mm that pins and set screws have in
    their holes. The M3 in the middle holds a pinion by friction up to about half of the stall torque, epoxy beyond that, wristcad.BY_HAND."""
    out = {}
    more = 2. * W.CUT_TOL + 2. * .364 * W.CUT_TOL                   # mm between the flanks: two teeth too thin, wheels too far apart, tan 20
    for name, ratio in (("pitch", W.TEETH["pitch"][0] / W.TEETH["pitch"][1]), ("roll", W.TEETH["roll"][0] / W.TEETH["roll"][1]), ("yaw", W.PULLEY["yaw"] / W.PULLEY["servo"])):
        per_mm = 0. if name == "yaw" else 1e3 / (W.TEETH[name][0] / 2.)
        out[name] = tuple(round(per_mm * mm + 1e3 * radians(v) / ratio, 1) for mm, v in ((W.PLAY, LASH[0]), (W.PLAY, LASH[1]), (W.PLAY + more, LASH[1]), (.5 * (W.PLAY + min(W.PLAYS)), LASH[0])))
    return out


def coil():
    """(mm of each wire in the coil at the roll joint, so that it just lies on the spool when it is wound up; radius outside when it is let loose; mm that its turns need side by side). COIL turns are not a
    whole number, so over a part of the way round one turn more lies beside the others, at every angle of the roll."""
    turns, more, thick = 2. * pi * W.COIL["turns"], radians(ROLL_TURN), max(W.COIL["wires"])
    long = (W.COIL["r"][0] + thick / 2.) * (turns + more)
    return long, long / (turns - more) + thick / 2., ceil((turns + more) / (2. * pi)) * sum(W.COIL["wires"])


def main():
    print("CONCEPT of the yoke, the drives and the yaw joint. Calculated, nothing built or measured.")
    for name, text in cell.CASES.items():
        print(f"\n{text}: {at_yaw(name)[0]:.0f} N m across the yaw joint, {1e-3 * about_yaw(name):.0f} around it")
        cell.show(margins(name))
        over = [f"{part}, {what}" for part, what, value, limit, _ in margins(name) if value > limit]
        print("  OVER ITS LIMIT: " + "; ".join(over) + ". What happens then stands above OPEN, in GIVES." if over else "  Nothing is over its limit.")
    print("\nPlay in mrad: " + ", ".join(f"{k} {a:.0f} to {b:.0f}, at worst {c:.0f}, with the tightest pinion {d:.0f}" for k, (a, b, c, d) in play().items()) + ". The simulated robot has 3.5, in the condition firstbuild 15.")
    long, loose, wide = coil()
    print(f"Coil at the roll joint: {long:.0f} mm of each wire. Wound up it lies on the spool, let loose it reaches a radius of {loose:.1f} mm, room for {W.COIL['r'][1]}. "
          f"Side by side its turns need {wide:.1f} mm, room for {W.COIL['x'][1] - W.COIL['x'][0]:.1f}.")
    print("\nNOT KNOWN, so the drives stay a concept:")
    for k, v in OPEN.items():
        print(f"  {k}: {v}.")


if __name__ == "__main__":
    main()
