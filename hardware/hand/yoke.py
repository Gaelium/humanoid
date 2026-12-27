"""The rest of the wrist: yoke, teeth, yaw joint, belt and cables, drawn in wristcad.py. A CONCEPT, all calculated, nothing measured. The unit with the force sensor stands in cell.py.

  python -m hardware.hand.yoke              loads and limits of the parts that have a formula, the play of the joints, the cables, and what nobody knows or has no row: OPEN

FROM THE PITCH AXIS UP. The M6 of the unit turns in two bearings 609, one in each arm. The arms are sheets of .250 inch, tied by two cross plates whose tabs sit in slots of the arms: the tabs carry what goes
along the sheet, two M5 on each side what bends it outwards. A tube of 20 mm is glued into both cross plates and is the spindle of the yaw joint. It turns in two bearings, 6904 below and 6804 above, in a
printed block on the end of the forearm tube. All cables go through it. The arms pass 1.2 mm under the block when the hand turns around z: manifest.json, swing. In the first drawing of 27 December they ran
into it after 11 degrees; a separate reader saw it, the check of that day never turned this joint.
LOADS. The cases of cell.py, moved up from the seat of the axle. The largest side force, bending, twist and push of different runs are taken together and in the worst directions, so the moment at the yaw joint is
strict: 70 N m at 1.5 times the largest loads of the runs, where a push of 343 N alone gives 35.
THE YAW BELT DOES NOT HOLD ALL OF THAT. about_yaw() is what turns the hand around the spindle, by the same rule as at the pitch teeth: a crash turns the servos backwards. At the largest load of
the runs the belt is asked for just what its catalogue allows. At 1.5 times that load it is one and a half times as much and a third of what breaks it, so it may jump a tooth. Then the hand swings aside and the zero of the yaw joint is lost, but nothing
falls: spindle and bearings carry the hand, not the belt. GIVES names this row and the next. With both servos at stall the belt is at two thirds. Another catalogue allows only 190 to 300 N for such a belt: by that
one stall alone is too much. And it is laid on with 60 N only: its slack side is empty from 2.6 N m around the joint on, a third of stall, and from there on it can jump. A belt 15 mm wide would hold at 1.5 times the largest load, and stand
6 mm higher, where cabinets were hit in the simulation.
NOR DO THE PRINTED PULLEYS OF THE YAW SERVOS. Their row counted the torque alone until 27 December. The belt also pulls each pulley sideways off its four set screws: with that they press the plastic with 9 MPa
at stall, 14 at the largest load of the runs, and 20 and 27 of 15 in the two crashes of the table. Then their holes grow wide and the joint gets play. A metal disc between horn and pulley, as at the
roll servos, would carry it. It is not drawn.
WHAT HOLDS THE YAW SERVOS. The belt pulls their plate towards the spindle: 456 N at stall, 646 at the largest load, 909 at 1.5 times that, 1,166 at all that the palm holds. Until 27 December two M5 in slots
held it by friction alone, a separate reader saw that. Now two long screws W.JACK press from the plate on the back of the printed block, so nothing can slide, and turning them sets the belt. stop() has the
rows. The two upright M5 only hold the plate down and take the yaw torque from the side: 1.5 N m and not more, the tube has walls of 2 mm. The two through the block are pins: .35 N m, lock nuts.
THE BELT PULLS AT THE SPINDLE TOO. The strict rows of the yaw bearings leave it out. with_belt() has it with its direction: a crash pushes the hand back, and against that the belt helps the upper bearing. A
PULL on the hand as strong as the push of a crash would ask more of the upper bearing than it holds: OPEN. The runs have 29 N of pull at most.
THE PRINTED BLOCK is the part with the least to spare. Finite elements, bricks of 1.25 mm, push of both bearings on their seats in five directions at all that the palm holds, the forearm tube a stiff
body that only presses: 29.4 of 30 MPa along the layers and 14.6 of 15 across them, so nothing to spare. The formulas of the first drawing said 18 and never asked what pulls the layers apart: that block
held the tube on 56 mm and had 23 to 33 MPa across the layers at a sharp edge, at 1.5 times the largest load. Now it is 104 mm and the edges beside and in front of the tube are round. Four upright screws
through the layers did not help, on paper: the peak is too narrow for them. That was without the belt. With its 1,166 N on the spindle and the same on the back of the block, a push to the back asks 11 and 9 MPa,
one to the side 28 and 14. Only a pull forwards and to the side, as strong as the push of a crash, asks more, 31 and 16. Nobody has pulled at a print like this one: a trial has to come first.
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
from functools import lru_cache
from math import ceil, cos, hypot, pi, radians, sin

import numpy as np

from . import cell, joint, params as P, teeth, wristparams as W

SHARE = .6                  # of a joint's torque on the more loaded of its two servos, as robot/wrist_load.py takes it
STEEL_YIELD = 435.          # MPa, 4130 sheet, annealed: sendcutsend.com/materials/4130-chromoly, read 27 December 2026
BALL609, BALL6804, BALL6904 = 1400., 2320., 3550.       # N standing still. Koyo 609, 1.40 kN; SKF 6804, 2.32 kN, 123bearing.com, search results; 6904-2RS, 800 lbf, bearingsdirect.com, its page. SKF gives its own
                            # 61904 3.65 kN. All 27 December 2026. A cheap 6804 with 1500 N would do above
ARMS = 3.                   # N m on the M5 of the arms, see above
BELT, BREAKS = 585., 2340.  # N in one strand of an HTD 5M belt 9 mm wide, allowed and where it breaks: 650 and 2600 N for 10 mm, neoprene with glass cords, zzr-parts.com/timing-belt/htd/5m-neoprene,
                            # read 27 December 2026. Another catalogue allows 190 to 300 N, as a study read it in a search result
CAREFUL = 190.              # N, what that other catalogue allows at least
TIGHT = 60.                 # N in each strand with which the belt is laid on: 5 N in the middle of a long strand push it in by W.SAG
DISC_YIELD = 193.           # MPa, 5052-H32: 28,000 psi, sendcutsend.com/materials/5052-aluminum, read 27 December 2026
WALL_YIELD = 145.           # MPa of the forearm tube, if it is the soft 6063-T5 of a hardware store. 6061-T6 has 276
HOLD, EVEN = 1.5, .35       # N m on the two M5 that hold the servo plate down on the tube, and on the two that hold the printed block: more bends the wall of the tube, or presses the plastic flat
GLUE = 5.                   # MPa asked of epoxy at most. Its sheets promise 15 and more on clean metal
LASH = .5, 1.3              # degrees of play at the horn of an STS3215: its data sheet, and a published bench test under one-sided load, both as a study read them
ROLL_TURN = 136.9           # degrees by which the simulated roll joint turns to either side, robot/wrist_load.py
RADIUS = W.PULLEY["yaw"] * W.PULLEY["pitch"] / (2. * pi)            # mm, of the yaw pulley at the cords of the belt
SPINDLE_LOW = W.YAW_Z[0] + W.YAW_BALL[0][2] / 2.
SPAN = W.YAW_Z[1] + W.YAW_BALL[1][2] / 2. - SPINDLE_LOW
BLOCK_NM = .384, .191       # MPa in the worst brick of the printed block for 1 N m across the spindle, along and across its layers: see THE PRINTED BLOCK
GIVES = "yaw belt", "yaw servo pulleys"         # rows that are over their limit in a crash, see above. The test knows no other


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


def belt_pull(name):
    """N with which the belt pulls yaw pulley and servo plate towards each other."""
    return about_yaw(name) / RADIUS + 2. * TIGHT


def yaw_shaft(name=None):
    """N from the side on the shaft of the yaw servo whose strand is the tight one: that strand and the one between the servos, at right angles. Without a name: both servos at stall."""
    turn = (about_yaw(name) if name else 2e3 * W.STALL_NM * W.PULLEY["yaw"] / W.PULLEY["servo"]) / RADIUS
    return hypot(turn + TIGHT, turn / 2. + TIGHT)


@lru_cache(maxsize=None)
def with_belt(name, pull=None):
    """(N on the upper yaw bearing, on the lower one) with the pull of the belt, which margins() leaves out of its strict rows: loads of the hand in all directions of cell.directions(), the hand hanging from 20
    degrees above level to 90 below, a push of the case but only the PULL of the runs, or ``pull``. The belt pulls the spindle back, and so does a push on the hand, but on the other side of the lower bearing."""
    c = cell.cases()[name]
    pushes = -c["push"], c["push"] / cell.PUSH * cell.PULL if pull is None else pull, 0.
    q = np.array([cell.at_axis(p, c["side"], c["bend"], s * c["twist"], way, lean) for p in pushes for s in (1., -1.) for way in range(0, 360, 15) for lean in range(0, 360, 15)]).T
    out = [0., 0.]
    for nose in range(-20, 95, 5):
        a = radians(nose)
        to = np.array([[cos(a), 0., sin(a)], [0., 1., 0.], [-sin(a), 0., cos(a)]])
        f, m = to @ q[:3], to @ q[3:]
        m = m + np.cross([0., 0., -SPINDLE_LOW], f.T).T             # at the lower bearing
        for idle in (0., 2e3 * W.STALL_NM * W.PULLEY["yaw"] / W.PULLEY["servo"]):
            back = np.maximum(abs(m[2]), idle) / RADIUS + 2. * TIGHT
            my = m[1] - (.5 * sum(W.PULLEY["belt"]) - SPINDLE_LOW) * back
            up = np.array([my / SPAN, -m[0] / SPAN])                # N of the spindle on the upper bearing, x and y
            low = np.array([f[0] - back - up[0], f[1] - up[1]])
            out = [max(v, float(np.hypot(*w).max())) for v, w in zip(out, (up, low))]
    return tuple(out)


def dents(yield_=WALL_YIELD):
    """N with which a nut M5 may press on the middle of a wall of the forearm tube before the wall gives way: a round plate held at its rim, plastic, the load on the ring of the nut."""
    t, a, c = W.FORE_TUBE["wall"], W.FORE_TUBE["size"] / 2. - W.FORE_TUBE["wall"], 4.
    return 4. * pi * yield_ * t**2 / 4. / (1. - 2. * c / (3. * a))


def stop(name):
    """Rows of what holds the servo plate against the belt, and of the screws in the printed block. In the worst case one of the two long screws takes all of the pull and the other nothing."""
    pull, about = belt_pull(name), about_yaw(name)
    (half, z0, _), high = W.JACK["heel"], W.BLOCK["z"][1]
    tall, off = high - z0, .5 * sum(W.SERVO_PLATE) - .5 * (high + z0)            # the face where the heel meets the block, and how far above its middle the screws press
    wide = 3. * (half - W.JACK["y"])                                # one screw alone: the heel presses on a triangle
    long = W.BLOCK["x"] - W.SHEET4 - W.JACK["nut"]
    apart = abs(W.PLATE_BOLTS[0] - W.PLATE_BOLTS[1])
    ring = pi / 4. * (8.5**2 - W.HOLES[5.][0]**2)
    return [("stop of servo plate", "one nut presses on the edge of its pocket", pull / (2. * (4. - W.JACK["slot"]) * W.SHEET8), joint.YIELD["6061-T6"], "MPa"),
            ("stop of servo plate", "one screw M5 buckles", pull, pi**2 * cell.STEEL * pi * cell.CORE[5.]**4 / 64. / long**2, "N"),
            ("stop of servo plate", "heel on the printed block, one screw alone", 2. * pull / (wide * tall) * (1. + 6. * off / tall), joint.WORST[0], "MPa"),
            ("M5 of the servo plate", "yaw torque across them, bending", about / apart * (W.SHEET8 * 1.5 + W.FORE_TUBE["wall"] / 2.) / (pi * cell.CORE[5.]**3 / 32.), cell.YIELD["screw8"], "MPa"),
            ("M5 of the servo plate", "wall of a tube of 6063, 30 % too tight", joint.tension(1.3, HOLD, 5.), dents(), "N"),
            ("M5 of the block", "heads and nuts press the plastic, 30 % too tight", joint.tension(1.3, EVEN, 5.) / ring, joint.WORST[0], "MPa"),
            ("M5 of the block", "a push along the forearm presses the plastic", at_yaw(name)[1] / (4. * 5. * (W.BLOCK["wide"] - W.FORE_TUBE["size"] / 2.)), joint.WORST[0], "MPa")]


def margins(name="palm"):
    """Like cell.margins(): (part, what is asked, value, limit, unit). What has no row stands in OPEN."""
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
    strand = about / RADIUS + TIGHT
    up_, low_ = with_belt(name)
    mine = SHARE * roll * W.TEETH["roll"][1] / W.TEETH["roll"][0]   # N mm on the more loaded roll pinion
    set_ = mine / (4. * P.HORN) + mine / (W.TEETH["roll"][1] / 2.) / cos(radians(20.)) / 4.                    # N on one set screw of its horn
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
            ("yaw bearing 6904", "with the belt, push and pull as in the runs", low_, BALL6904, "N"),
            ("yaw bearing 6804", "with the belt, push and pull as in the runs", up_, BALL6804, "N"),
            ("yaw ring", "a push presses it on the lower bearing", c["push"] / (pi * (12.**2 - 10.1**2)), joint.WORST[0], "MPa"),
            ("yaw pulley", "glue on the spindle, all the yaw torque", about / r / (4. * pi * r * W.SHEET19), GLUE, "MPa"),
            ("block", "seat of a bearing presses the plastic", max(yaw / (big * deep), high / (small * thin)), joint.WORST[0], "MPa"),
            ("block", "finite elements, pull along the layers", BLOCK_NM[0] * moment, joint.WORST[1], "MPa"),
            ("block", "finite elements, pull across the layers", BLOCK_NM[1] * moment, joint.WORST[0], "MPa"),
            ("pitch wheels", "root of a tooth, aluminium", a["wheel"], a7, "MPa"),
            ("pitch pinions", "root of a tooth, steel", a["pinion"], STEEL_YIELD, "MPa"),
            ("roll wheel", "root of a tooth, aluminium", b["wheel"], a7, "MPa"),
            ("roll pinions", "root of a tooth, aluminium", b["pinion"], a7, "MPa"),
            ("roll horn set screws", "four M3, shear", set_ / 4.49, .577 * cell.YIELD["screw"], "MPa"),
            ("roll horn set screws", "press on the disc", set_ / (3. * W.DISC), DISC_YIELD, "MPa"),
            ("pitch horn set screws", "four M3, shear", (one / (4. * P.HORN) + push_ / 4.) / 4.49, .577 * cell.YIELD["screw"], "MPa"),
            ("pins of a pitch pinion", "press on the disc", (one / (2. * W.DOWEL[0]) + push_ / 2.) / (W.DOWEL[1] * W.SHEET8), a6, "MPa"),
            ("yaw servo pulleys", "set screws of the horn press, torque and side pull", (pin + yaw_shaft(name) / 4.) / (3. * W.PULLEY["pins"]), joint.WORST[0], "MPa"),
            ("yaw belt", "one strand, what the catalogue allows", strand, BELT, "N"),
            ("yaw belt", "one strand, where it breaks", strand, BREAKS, "N")] + stop(name)


OPEN = {
    "shaft of the pitch servo": f"the teeth push it sideways with {W.STALL_NM * 1e3 / 10. / cos(radians(20.)):.0f} N at stall, and with more when a crash turns it backwards. No page names a limit, and the idle side of the servo is not held",
    "case of the pitch servo": "three 2 mm screws in plastic hold the same force. The hand holds its servos in the same way, with less",
    "teeth": "wear of laser-cut aluminium on steel and on aluminium, and how even the laser cuts gaps of 1.1 to 1.2 mm in sheets of 4.8 and 6.35 mm",
    "brake": "hardware/BOM.md has a spring brake for each pitch joint. There is no place for it here. Without power the hand drops, slowed by the servos alone",
    "shaft of the yaw servos": f"the belt pulls it sideways with {yaw_shaft():.0f} N at stall and {yaw_shaft('largest'):.0f} to {yaw_shaft('palm'):.0f} in the crashes of the table, more than the teeth ask of the pitch servo, 8 mm in front of the "
                               "horn. No page names a limit, nothing holds the other end, and no row has it",
    "case of the yaw servos": "three 2 mm screws in plastic take that force, nothing else is drawn to help them. No row",
    "belt": f"in a crash it gets more than its catalogue allows and may jump a tooth, see above. Another catalogue allows {CAREFUL:.0f} to 300 N, less than the {2e3 * W.STALL_NM * W.PULLEY['yaw'] / W.PULLEY['servo'] / RADIUS + TIGHT:.0f} N of both servos at "
            f"stall. Its slack side is empty from {2e-3 * TIGHT * RADIUS:.1f} N m on, {TIGHT * RADIUS / 1e3 / W.STALL_NM * W.PULLEY['servo'] / W.PULLEY['yaw']:.0%} of stall. At what force a belt this loose jumps nobody has looked up. Its cover is not drawn",
    "a strong pull on the hand": f"with the belt it goes to the upper yaw bearing: {with_belt('x 1.5', 1.5 * cell.PUSH)[0]:.0f} N if a pull were as large as the largest push times 1.5, where {BALL6804:.0f} are allowed, and the printed block gets 31 of 30 MPa at all that the palm holds. The runs had {cell.PULL:.0f} N of pull",
    "printed pulleys of the yaw servos": "over their limit in a crash, see above, and the set screws bend a little, so the plastic gets more than that near the horn. The middle screw may only be tightened with .15 N m, it presses plastic: it does not "
                                         "keep the pulley from tilting under a strong pull",
    "horns": "the set screws of all three drives reach 3 to 4 mm into the horn, whose thickness is 4.5 mm in the maker's STEP file. Another servo's horn was measured with 2.1: measure one before ordering screws",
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
    print("\nNOT KNOWN OR WITHOUT A ROW ABOVE, so pitch drive, yaw joint and cables stay a concept:")
    for k, v in OPEN.items():
        print(f"  {k}: {v}.")


if __name__ == "__main__":
    main()
