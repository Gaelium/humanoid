"""The rest of the wrist: yoke, teeth, yaw joint, belt and cables, drawn in wristcad.py. A CONCEPT, all calculated, nothing measured. The unit with the force sensor stands in cell.py, the cable at the pitch axis in loop.py.

  python -m hardware.hand.yoke              loads and limits of the parts that have a formula, ways() to drive the yaw joint, the hand without power, the play of the joints, the cables, and what nobody knows or has no row: OPEN

FROM THE PITCH AXIS UP. The M6 of the unit turns in two bearings 609, one in each arm. The arms are sheets of .250 inch, tied by two cross plates whose tabs sit in slots of the arms: the tabs carry what goes
along the sheet, two M5 on each side what bends it outwards. A tube of 20 mm is glued into both cross plates and is the spindle of the yaw joint. It turns in two bearings 6904 in a cage of four sheets that is
screwed round the end of the forearm tube. All cables go through it. The arms pass 2.7 mm under the cage when the hand turns around z: manifest.json, swing.
LOADS. The cases of cell.py, moved up from the seat of the axle. The largest side force, bending, twist and push of different runs are taken together and in the worst directions, so the moment at the yaw joint is
strict: 70 N m at 1.5 times the largest loads of the runs, where a push of 343 N alone gives 35.
MASS AND PRICE. Against the drawing with the printed block the yoke weighs 571 g instead of 413, servos with it, what sits on the forearm 638 as before. Yoke and drives of two wrists cost 842 dollars instead of 392, parts.csv, and
nearly all of that is a guess: one wrist has 43 cut pieces instead of 17, at 6 dollars each.
WORK AND CRASH. In work a servo gives WORK, 2 N m, and held fast at 12 V W.STALL_NM, 2.9. Everything has to hold both servos held fast for as long as somebody lets them. In a crash the arm turns the servos backwards, and
then the hand asks for more: 11 N m around the spindle at the largest load of the runs, 17 at 1.5 times that, 22 at all that the palm holds. That must break nothing and let nothing fall. It may move.
THE CLUTCH. Until this drawing those 22 N m went through belt, pulleys, printed block, servo plate and into gears, shaft and case of the servos: belt and pulleys were over their limits, shaft and case had no row at all.
Now the toothed rim of the yaw pulley sits between two rings of brake lining, and six M3 with four disc springs each, two side by side against two more, press them together. It lets go between W.SLIP, 8.2 and
10.5 N m: 13 % above what both servos can hold, so it never slips in work. In the wrist it takes a little more, because the belt presses the rim on its tape: 11.0 to 11.7 N m, lets_go(). Nothing behind it feels more than that, and the
rows count with 11.7. In front of it, from the hand to the spindle and the cage, everything still has to hold all, and does.
WHAT THE LININGS BEAR IS NOT SETTLED. Friction and pressure come from sources that do not fit together. The table with the friction of .30 to .45 allows that lining, woven and without asbestos, .55 to .83 MPa. Set to 10.5 N m the springs
press with 1.64 MPa if the friction is .30, and still with 1.09 if it is .45: twice, or a third, over it. The same table has another woven lining, organic, with the same friction and only .35 to .55 MPa, so .83 is not the lowest number
that was found: over .55 it is three times. Other makers write 1.4 and 1.7, one writes 3.0. By the table that the friction comes from the row is OVER ITS LIMIT, GIVES, and only the trial CLUTCH can say
whether it holds. It slips a few times in its life and not at every start, which speaks for it, but that is no number. The way out, if the trial fails: 38 teeth at the spindle and 31 at the servos with a belt of 725 mm
make the rings so wide that it is .66 MPa. The wheels stand 5 mm wider then and the servo side has to be drawn again. More teeth at the spindle alone do not go: the servo would turn by more than once round.
WHAT THE HAND DOES THEN. It turns aside against 8 to 12 N m, that is 45 to 64 N sideways at the finger tips, and stays where it was pushed. It does not fall and does not swing: the weight hangs on the bearings. THE PROGRAM
DOES NOT NOTICE. It reads the angle in the servos, and they stood still. From then on the hand points aside by as much as it slipped, and every grasp misses. The only sign is a stripe of paint across lid and flange, for the eye.
Nothing in the program looks for it: neither a turn against a stop before work nor a look at the load of the yaw servos exists. A magnet and a Hall switch would tell at once, they are not drawn either.
WHICH GIVES FIRST. Somebody who pushes slowly turns the servos and not the clutch: they give way at stall, 7.2 N m, and without power at .5, and the program sees that. In a knock they can not follow: both rotors weigh .085 kg m2
around the spindle, measured by others on one such servo, robot/pendulum.py, ten times what hand and wrist weigh there. Then the clutch lets go. So it can not be turned back by hand unless something holds the belt:
W.LOCK, a pin of 3 mm that is dropped through the bridge into a servo pulley, power off. The page says how, WHEN THE CLUTCH HAS SLIPPED.
WHAT TURNS HAS ROOM. On the drawing before this one the outer cheeks lay on the inner ring and the seal of the neck bearings and the servo pulleys turned .025 mm over their plate, less than any sheet is flat. Rings of spring steel
.38 mm thick lie there now, 'cheek_shim' and 'pulley_shim', and 'ball_ring' beside the bearings of the pitch axis. export.rubs() takes every bearing apart into inner ring, outer ring and seal, turns them with what holds them, and names
every pair that turns against each other within .35 mm. That is the drawing, not the sheet: how flat .125 inch comes from the shop the first order shows.
WAYS THAT WERE COMPARED: ways() has the numbers. A belt of 15 mm and metal pulleys hold the crash too, but hand it on to the servos, 11 N m where the motor gives 3, and stand 6 mm higher again, where cabinets were hit in the simulation. Cut gears at
the spindle do the same, need no belt, and put both servos beside the cage. A shaft held on both sides helps the shaft and nothing else. A clutch in each servo pulley would do as well as the one that is drawn, with twice the parts
and a play of each its own. A ball detent finds its place again after a slip, but is a bought part of 100 g and more. So one clutch, and the servo pulleys are held on their far side as well.
THE SERVO PULLEYS TURN ON THEIR OWN BEARING now, a 608 in the middle of the belt on a pin that hangs from a bridge above. The horn only turns them. So the belt no longer pulls at shaft and set screws, 404 N at stall. One strand pulls harder
than the other, which turns the bridge on its three M5 as well: on_bridge(), 385 of 640 MPa, and 539 while the lock pin holds the belt. No page names what
the shaft may bear. For a servo of the same size with a published limit it is 40 N, robotis.com, XM430-W350, read 27 December 2026.
THE CAGE: two plates of 7075 .190 inch with the seats, two sides of 6061 .125 with tabs, four M5 beside the tube, a pin through it. The printed block of the last drawing is gone with all its rows. It stood at 98 to 99 % with its layers pulled
apart and pressed at the same time, and that row left something out: a pull forwards and to the side as strong as the push of a crash asked 31 to 37 of 30 MPa along the layers and 16 to 25 of 15 across them, over the limit
and not just at it. Two bearings 6904 instead of 6904 and 6804: with the belt, a pull as strong as the push of a crash asks 2,800 to 3,000 N of the upper one, which held 2,320. It has a row now.
WHAT HOLDS THE YAW SERVOS. The belt pulls their plate towards the spindle: 404 N at stall, 579 when the clutch slips. Two long screws W.JACK stand with their heads against the rear edges of the cage and their nuts in pockets of the plate, so
nothing can slide. The nut touches the edge of its pocket with its ROUND face, not with its flats: 4 mm2. stop() has the rows. The two upright M5 hold the plate down and take the yaw torque from the side: 1.5 N m and not more, the
tube has walls of 2 mm.
THE BELT PULLS AT THE SPINDLE TOO: with_belt() has it with its direction. Its slack side is empty from 3.1 N m around the joint on, two fifths of stall, see OPEN.
THE GAP UNDER A CRASH. leans(): bearings, play and spindle let the yoke tilt by 5 to 7 mrad, and arms and plates bend, so the arms come up by .3 to .5 mm
of the 2.8 mm that are drawn above them. The screws of the cage hang lower and stand farther back, where the arms do not pass. The narrowest place is beside the pitch pinions, .52 mm to the hub: aside() lets it move by .2 to .4 mm
there, both arms together. Should it touch all the same, two flat sides rub on each other for a moment.
TORQUE FOR THE M5 OF THE ARMS: 3 N m and not more. Without a ring their nuts would press on 4 mm2 of the edge of the sheet with their round face, and 970 MPa. With a ring of 10 x 1 mm it is 24 mm2 and 162 MPa at 30 % too much torque.
THE PITCH PINIONS HAVE THEIR OWN BEARING now, a 3804 in the cheeks of each arm, glued on: two sheets of .125 inch. Their teeth push them aside with 313 N at stall and 650 at all that the palm holds, and until this drawing the shaft of the servo
alone held against that. On the far side of the pinion, towards the hand, there is no room: 1.1 mm stay there beside the wheel, and the unit sweeps past. So the neck of the pinion is held between pinion and horn, close to the teeth,
8.5 mm from their middle, and the horn only turns it. For that the pitch servos stand 6.7 mm farther out and the yoke is heavier.
WITHOUT POWER THE HAND FALLS. Nothing in this drawing holds it. falls(): pointing forward and empty it weighs .55 N m at the pitch joint, and the friction of both unpowered servos holds about .9, by numbers that others measured on such servos. So
an empty hand may just stay, or sink when somebody touches the arm. With half a kilogram between the pads it sinks to 60 or 70 degrees, with one kilogram it hangs straight down after 1.3 s, tips at .3 m/s. Without any friction, the
worst there can be, for example when the horns slip on both sides: a fifth of a second, tips at 2.4 m/s, .5 J empty and 2.2 J with a kilogram. What that does to somebody's hand is not known here: no limit was read at its source. And the fingers may hold something hot, sharp or full, and the pads let go
too. FOR A PERSON NEARBY: nobody holds a hand or a head under the raised hand, and nobody takes the power away while it carries something. The rest of the arm falls as well, that is not in these numbers. Pulling at the hand turns the joint.
TEETH. teeth.root(): bending of the tooth as it is drawn, but thinner by the .127 mm that the shop may miss, all load on the tip of one tooth, no factor for speed or wear. In a crash the teeth feel more than
the servo gives: the arm turns the servo backwards. SHARE of the moment goes to the more loaded side. Plane finite elements of the pinion, squares of .03 to .05 mm, show 1.6 times as much in the round
corner itself, so at all that the palm holds the steel yields there. Once is no harm. How often it may happen nobody has calculated.
The first drawing of 27 December had pinions of two loose sheets with sharp corners, and this file said 346 MPa. The same reader found 479 to 546 for the tooth that was drawn. Now one sheet of .250 inch
carries, its teeth stand further out, W.SHIFT, and the yield strength is that of the shop's page. PLAY is cut into the flanks. Nobody has let such a pair run.
ONE SERVO AT EACH SIDE OF THE PITCH. If both pull in the same direction, the play shows at every change of direction. If they pull a little against each other it does not, for the price of that
torque. The simulated robot has 3.5 mrad of play in each joint by design and 15 in the condition firstbuild. play() says what these parts give.
CABLES. The wires of the roll servos and of the jaw servo lie as a loose coil of COIL turns around the four spacers, between the spool and the roll wheel: coil() gives its radius at both ends of the roll and
the width of the three turns that lie side by side over a part of the way round. They leave it under the foot, meet the four thin wires of the converter at the mast of 'tray', and all pass the pitch axis in one free loop of 130 mm behind the
unit, up through the spindle, over the clutch and down into the forearm tube through its slot. loop.py has the loop through the whole travel: its smallest radius is 18 mm with the hand level and 10 with the hand straight down, five
times the thickest wire, where makers ask for six to eight. So only wires with the finest strands, and the first trial of all is to nod a bare bundle. It pushes at the foot, past the sensor, with .1 to .3 N that change with
the pitch angle, ten times that if the strands stick: the zero has to be taken at more than one angle.
HOW FAR UP. The simulated pitch joint turns from 58 degrees up to 103 down whatever the roll is. Here the palm, a roll servo or the coil meets the arms or a pinion first, after 19 to 20 degrees: manifest.json, swing. A program
that lifts the hand further can not be driven by this wrist as drawn. In the 56 runs of pkg5-unit60 no hand pointed up by more than 1.4 degrees, simulated.
"""
import json
from functools import lru_cache
from pathlib import Path
from math import asin, atan2, ceil, cos, hypot, log, pi, radians, sin, sqrt

import numpy as np

from . import cell, joint, loop, params as P, teeth, wristparams as W

SHARE = .6                  # of a joint's torque on the more loaded of its two servos, as robot/wrist_load.py takes it
WORK = 2.                   # N m that robot/wrist_load.py lets one servo give in work. Held fast at 12 V it gives W.STALL_NM
STEEL_YIELD = 435.          # MPa, 4130 sheet, annealed: sendcutsend.com/materials/4130-chromoly, read 27 December 2026
BALL609, BALL6904 = 1400., 3550.       # N standing still. Koyo 609, 1.40 kN, a search result; 6904-2RS, 800 lbf, bearingsdirect.com, its page. SKF gives its own 61904 3.65 kN. All 27 December 2026
BALL3804, BALL608 = 4750., 1160.        # the same: 3804-B-2RS-TVH, 4.75 kN for both rows, tradebearings.com, others say 4.8; 608, gmn.de, its data sheet, others say 1370. Search results, 27 December 2026
ROWS = 15.                  # mm between the points where the two rows of a 3804 press on its axis: 5 between the balls and 26 tan(alpha) more, taken small
ARMS = 3.                   # N m on the M5 of the arms, see above
BELT, BREAKS = 585., 2340.  # N in one strand of an HTD 5M belt 9 mm wide, allowed and where it breaks: 650 and 2600 N for 10 mm, neoprene with glass cords, zzr-parts.com/timing-belt/htd/5m-neoprene,
                            # read 27 December 2026
ALL_DAY = 40.9 * .112985    # N m that another maker allows on a 26-tooth pulley with the same belt, for running all day at up to 200 turns a minute: Gates Light Power and Precision manual, page 43,
                            # dunbelt.com, read 27 December 2026
TIGHT = 60.                 # N in each strand with which the belt is laid on: a scale pulls the servo plate back with twice that
LINING = .30, .45           # friction of a woven lining without asbestos on dry cast iron, least and most: mechcodex.com, a search result, 27 December 2026. Nobody was found who gives it on 7075
ORGANIC = .55               # MPa: what the same table allows another woven lining, organic, with the same friction: .35 to .55. So .83 below belongs to the lining that is meant, and is not the strictest number that was found
PRESSED = .83, 1.4, 3.      # MPa that a lining may work with. The first belongs to the friction above: the same table has .55 to .83 for that lining. The second: 200 psi, woven and moulded linings of three makers, protecfriction.com
                            # TF600, scanpac.com A-Block, robco.com GGW; 250 psi in mcmaster.com and talfri.en.made-in-china.com. The third: talfri-brake.com, TL2003, woven. Search results, 27 and 28 December 2026. They do not agree,
                            # and none is for a lining of .8 mm
TAPE = .10                  # friction of the PTFE tape between hub and rim, .04 to .10 for PTFE on metal in handbooks, taken high. The belt presses the rim on it
DISC_YIELD = 193.           # MPa, 5052-H32: 28,000 psi, sendcutsend.com/materials/5052-aluminum, read 27 December 2026
WALL_YIELD = 145.           # MPa of the forearm tube, if it is the soft 6063-T5 of a hardware store. 6061-T6 has 276
CASE = 30.                  # MPa that a 2 mm screw may press the plastic case of a servo with: that of printed PETG along its layers, for want of a page
HOLD, CAGED = 1.5, 2.5      # N m on the two M5 that hold the servo plate down on the tube, more bends its wall; and on the four beside the tube
GLUE = 5.                   # MPa asked of epoxy at most. Its sheets promise 15 and more on clean metal
NUT_FACE = 6.9 / 2.         # mm, radius of the round face of an M5 nut at the least, ISO 4032
LASH = .5, 1.3              # degrees of play at the horn of an STS3215: its data sheet, and a published bench test under one-sided load, both as a study read them
ROLL_TURN = 136.9           # degrees by which the simulated roll joint turns to either side, robot/wrist_load.py
RADIUS, SMALL = (W.PULLEY[k] * W.PULLEY["pitch"] / (2. * pi) for k in ("yaw", "servo"))            # mm, of the yaw pulley and of a servo pulley at the cords of the belt
STALL = 2e3 * W.STALL_NM * RADIUS / SMALL               # N mm around the spindle, both yaw servos held fast
SPINDLE_LOW = W.YAW_Z[0] + W.YAW_BALL[0][2] / 2.
SPAN = W.YAW_Z[1] + W.YAW_BALL[1][2] / 2. - SPINDLE_LOW
GIVES = ("clutch", "pressure on the linings, by the table that their friction comes from"),            # rows that are over their limit. The test knows no other. Only the trial CLUTCH can settle this one


def at_yaw(name):
    """(N m across the spindle at the lower yaw bearing, N across it)"""
    c = cell.cases()[name]
    force = hypot(c["side"], c["push"])
    return c["bend"] + 1e-3 * c["side"] * P.AXLE_SEAT + 1e-3 * force * SPINDLE_LOW, force


def about_yaw(name):
    """N mm around the spindle: both yaw servos at stall, or bending and side force of a crash, if that is more."""
    c = cell.cases()[name]
    return max(1e3 * c["bend"] + c["side"] * P.AXLE_SEAT, STALL)


def lets_go():
    """N mm around the spindle at which the hand turns against the belt at the most: W.SLIP[1] in the linings, as the trial sets them, and beside that the friction of the rim on its tape, on which the belt presses it. The trial
    CLUTCH pulls at the belt with 40 N and feels nearly nothing of the second part. A servo that is held fast can not help the hand, so nothing behind the clutch gets more than this."""
    r = W.CLUTCH["hub"]
    return (1e3 * W.SLIP[1] + TAPE * r * 2. * TIGHT) / (1. - TAPE * r / RADIUS)


def behind_clutch(name):
    """What of it reaches pulley, belt, servos and their plate."""
    return min(about_yaw(name), lets_go())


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
    return behind_clutch(name) / RADIUS + 2. * TIGHT


def yaw_shaft(name=None):
    """N from the side on the pin of the servo pulley whose strand is the tight one: that strand and the one between the servos, at right angles. Without a name: both servos at stall."""
    turn = (behind_clutch(name) if name else STALL) / RADIUS
    return hypot(turn + TIGHT, turn / 2. + TIGHT)


def on_bridge(name, pin=False):
    """N across the most loaded of the three M5 that hold the bridge. The strand that turns the spindle is tighter than the other, so the belt does not only pull at the bridge but turns it too. The servos hold the torque of
    their pulleys below the plate, and the bridge feels each strand in the middle of its pulley. With the lock ``pin`` in, power off, the bridge holds that torque as well: it feels the strands where they run."""
    lean = atan2(W.PULLEY["y"], -W.PULLEY["x"]) - asin((RADIUS - SMALL) / hypot(W.PULLEY["x"], W.PULLEY["y"]))                # of a strand against x
    force, couple = np.zeros(2), 0.
    for s, pull in ((1., behind_clutch(name) / RADIUS + TIGHT), (-1., TIGHT)):
        f = pull * np.array([cos(lean), -s * sin(lean)])
        at = np.array([W.PULLEY["x"], s * W.PULLEY["y"]]) + pin * SMALL * np.array([sin(lean), s * cos(lean)])
        force, couple = force + f, couple + at[0] * f[1] - at[1] * f[0]
    return float(cell.on_screws([(W.PULLEY["x"] + x, y) for x, y in W.STAND["at"]], force[:, None], np.array([couple]))[0])


def neck(name):
    """(N of the teeth on the pinion of the more loaded pitch servo, N on the worse of the two ball rows of its neck bearing)"""
    push = SHARE * about_pitch(name) * W.TEETH["pitch"][1] / W.TEETH["pitch"][0] / (W.TEETH["pitch"][1] / 2.) / cos(radians(20.))
    return push, push / 2. + push * (.5 * sum(W.NECK_Y) - .5 * (W.PINION[0] + W.GEAR_Y[1])) / ROWS


def clutch():
    """(mm at which the linings rub on average, mm2 of one lining, N of the springs that hold W.SLIP[1] when the lining is as smooth as its page says at the least, N of one spring at three quarters of its way)"""
    a, b = W.CLUTCH["inner"], min(W.CLUTCH["outer"], W.CLUTCH["hub"])
    mean = 2. / 3. * (b**3 - a**3) / (b**2 - a**2)
    outer, inner, t, cone = W.CLUTCH["spring"]                     # DIN 2093, Almen and Laszlo
    d = outer / inner
    k = 1. / pi * ((d - 1.) / d)**2 / ((d + 1.) / (d - 1.) - 2. / log(d))
    s = .75 * cone
    one = 4. * cell.STEEL / (1. - .3**2) * t**4 / (k * outer**2) * s / t * ((cone - s) / t * (cone - s / 2.) / t + 1.)
    return mean, pi * (b**2 - a**2), 1e3 * W.SLIP[1] / (2. * LINING[0] * mean), one


def wider(teeth=38, slip=W.SLIP[1]):
    """MPa on the linings of a clutch in a yaw pulley with more teeth, everything else as drawn: the way out if the trial CLUTCH fails. The servo pulleys get 31 teeth then, so that a servo still turns less than once round, and that is not drawn."""
    out = teeth * W.PULLEY["pitch"] / (2. * pi) - (RADIUS - W.CLUTCH["hub"])
    a = W.CLUTCH["inner"]
    return 1e3 * slip / (2. * LINING[0] * 2. / 3. * (out**3 - a**3) / (out**2 - a**2)) / (pi * (out**2 - a**2))


def idle():
    """N m around the spindle that turn both yaw servos without power, by the friction that somebody measured on one of them, robot/pendulum.py."""
    from robot import pendulum
    return 2. * RADIUS / SMALL * pendulum.MODELS["m1"].dry(0., 1., 0.)


def settles():
    """mm that the linings may wear or settle, set to W.SLIP[1], until the clutch lets go at W.SLIP[0]: two pairs of springs one above the other under each M3."""
    force, one = clutch()[2:]
    return (1. - W.SLIP[0] / W.SLIP[1]) * force / W.CLUTCH["screws"] / (one / (.75 * W.CLUTCH["spring"][3]))


def bridged(force, gap):
    """MPa in an M3 set screw that carries ``force`` N across a gap between a horn and what it turns, held in both: bending and shear together."""
    return hypot(force * gap / 2. / (pi * cell.CORE[3.]**3 / 32.), sqrt(3.) * force / (pi * cell.CORE[3.]**2 / 4.))


def case(torque, grip):
    """MPa with which the worst of the three 2 mm screws in the front of a servo presses its case, when they alone hold it against N mm around its shaft. ``grip``: mm of thread in the case."""
    q = np.array(P.SERVO_HOLES) - np.mean(P.SERVO_HOLES, 0)
    r = np.hypot(*q.T)
    return torque * r.max() / (r @ r) / (2. * grip)


def face(slot, thick, r):
    """mm2 on which a round face of radius r rests on the edge of a sheet, on both sides of a slot of half width ``slot``."""
    z = np.linspace(0., min(thick / 2., sqrt(r**2 - slot**2)), 400)
    w = np.sqrt(r**2 - z**2) - slot
    return 4. * float(((w[1:] + w[:-1]) / 2. * np.diff(z)).sum())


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
        for idle in (0., STALL):
            back = np.minimum(np.maximum(abs(m[2]), idle), lets_go()) / RADIUS + 2. * TIGHT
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
    """Rows of what holds the servo plate against the belt. In the worst case one of the two long screws takes all of the pull and the other nothing."""
    pull, about = belt_pull(name), behind_clutch(name)
    long = W.CAGE["prong"][0] - W.JACK["nut"]
    apart = abs(W.PLATE_BOLTS[0] - W.PLATE_BOLTS[1])
    low = .5 * sum(W.SERVO_PLATE) - W.CAGE["top"][1]                # the head presses with its lower part only: from here down
    z = np.linspace(-NUT_FACE, -low, 400)
    w = 2. * np.sqrt(np.maximum(0., NUT_FACE**2 - z**2))
    area, off = float(w.mean() * (z[-1] - z[0])), float(-(w * z).sum() / w.sum())
    return [("stop of servo plate", "the round face of one nut on the edge of its pocket", pull / face(W.JACK["slot"], W.SHEET8, NUT_FACE), joint.YIELD["6061-T6"], "MPa"),
            ("stop of servo plate", "one screw M5 buckles", pull, pi**2 * cell.STEEL * pi * cell.CORE[5.]**4 / 64. / long**2, "N"),
            ("stop of servo plate", "one head on the edge of the cage", pull / area, joint.YIELD["7075-T6"], "MPa"),
            ("stop of servo plate", "that bends the screw", pull * off / (pi * cell.CORE[5.]**3 / 32.), cell.YIELD["screw8"], "MPa"),
            ("M5 of the servo plate", "yaw torque across them, bending", about / apart * (W.SHEET8 * 1.5 + W.FORE_TUBE["wall"] / 2.) / (pi * cell.CORE[5.]**3 / 32.), cell.YIELD["screw8"], "MPa"),
            ("M5 of the servo plate", "wall of a tube of 6063, 30 % too tight", joint.tension(1.3, HOLD, 5.), dents(), "N")]


def cage(name):
    """Rows of the plates that hold both yaw bearings and of their seat on the tube, by hand: no glue and no friction counted where a row does not say so."""
    c, (moment, across) = cell.cases()[name], at_yaw(name)
    m, k, t, a6, a7 = 1e3 * moment, W.CAGE, W.SHEET19, joint.YIELD["6061-T6"], joint.YIELD["7075-T6"]
    high, low = m / SPAN, m / SPAN + across
    seat = W.YAW_BALL[0][1] / 2.
    beside = (k["wide"] - k["window"][2]) - (k["side"][1] - k["side"][0] + 2. * W.TAB_AIR)         # of a plate on one side of its window, without the slot
    on = W.FORE_TUBE["front"] - k["back"]                           # mm of the tube in the cage
    a, b = (abs(k["back"] - x) for x in k["bolts"])                 # from the rear edge
    return [("cage", "lower plate beside the seat of its bearing, three times the mean", 3. * low / (2. * (k["wide"] - seat) * t), a7, "MPa"),
            ("cage", "side force at the spindle bends a plate beside its window", low * abs(k["window"][0]) / (k["wide"] + k["window"][2]) / (beside * t), a7, "MPa"),
            ("cage", "two of the four tabs of a plate carry what the other plate pulls back", high / 2. / (W.SHEET8 * (t - .1)), a6, "MPa"),
            ("cage", "presses on two walls of a tube of 6063", m / (2. / 3. * on) / (2. * W.FORE_TUBE["wall"] * on / 2.) * 2., WALL_YIELD, "MPa"),
            ("M5 of the cage", "two of them hold all of the moment", m * max(a, b) / (2. * (a * a + b * b)), joint.tension(cell.WEAK, CAGED, 5.), "N"),
            ("cage", "a push along the spindle on the outer ring of the lower bearing: only its glue holds it", c["push"] / (pi * W.YAW_BALL[0][1] * t), GLUE, "MPa"),
            ("pin of the cage", "a push along the forearm on two walls of the tube", c["push"] / (2. * 5. * W.FORE_TUBE["wall"]), WALL_YIELD, "MPa")]


def drive(name):
    """Rows of the clutch and of the pulleys on their pins. Nothing here gets more than lets_go(), whatever the crash."""
    about, k = behind_clutch(name), W.CLUTCH
    mean, lining, force, spring = clutch()
    each, t = force / k["screws"], W.LID_Z[1] - W.LID_Z[0]
    across = .5 * about / k["at"] / k["screws"]                    # N on one M3 across the clutch: the half that goes through the lid
    free = W.LID_Z[0] - W.HUB_Z[1]
    ring = pi * ((RADIUS - 1.02 - 1.6)**2 - k["bore"]**2)
    part = (W.WEB_Z[0] - W.PULLEY["belt"][0]) / (W.PULLEY["belt"][1] - W.PULLEY["belt"][0])
    one = SHARE * about * SMALL / RADIUS                            # N mm at the more loaded servo
    side, d, h = yaw_shaft(name), W.BALL608[0], W.BRIDGE[1] - W.BRIDGE[0]
    high = .5 * sum(W.BRIDGE) - .5 * sum(W.PULLEY["belt"])
    bent = (W.BRIDGE[0] - W.SERVO_PLATE[1]) / 2. / (pi * cell.CORE[5.]**3 / 32.)                # MPa in an M5 for each N across it, both its ends held upright
    m3 = pi * cell.CORE[3.]**3 / 32.
    (pin, _), gap = W.LOCK["pin"], W.BRIDGE[0] - W.PULLEY_Z[1] - 2. * W.SHEET19
    hold = lets_go() * SMALL / RADIUS / W.LOCK["at"]                # N on the lock pin when the clutch is turned back against it. It presses on 3 mm of each side
    return [("clutch", "both servos at stall, against the least at which it may slip", 1e-3 * STALL, W.SLIP[0], "N m"),
            ("clutch", "pressure on the linings, by the table that their friction comes from", force / lining, PRESSED[0], "MPa"),
            ("clutch", "the same by the maker of a woven lining", force / lining, PRESSED[2], "MPa"),
            ("clutch", "one spring of the two that work side by side, at three quarters of its way", each / 2., spring, "N"),
            ("clutch", "lid bends between screws and lining", 6. * force * (mean - k["at"]) / (2. * pi * k["at"]) / t**2, DISC_YIELD, "MPa"),
            ("clutch", "M3 across it, bending and tension", across * free / 2. / m3 + each / 4.49, cell.YIELD["screw"], "MPa"),
            ("yaw pulley", "glue of the hub on the spindle", about / (W.SPINDLE[0] / 2.) / (pi * W.SPINDLE[0] * W.SHEET19), GLUE, "MPa"),
            ("yaw pulley", "glue between its lower and its middle sheet", part * about / (.5 * (RADIUS - 2.62 + k["bore"]) * ring), GLUE, "MPa"),
            ("yaw servo pulleys", "bearing 608, standing still", side, BALL608, "N"),
            ("yaw servo pulleys", "the pin presses and tilts in the bridge", side / (d * h) + 6. * side * high / (d * h**2), joint.YIELD["7075-T6"], "MPa"),
            ("yaw servo pulleys", "glue of the disc", one / (.5 * (SMALL - 2.62 + W.BALL608[1] / 2.) * pi * ((SMALL - 2.62)**2 - (W.BALL608[1] / 2.)**2)), GLUE, "MPa"),
            ("yaw servo pulleys", "set screws of the horn press on the disc", one / (4. * P.HORN) / (3. * W.DISC), DISC_YIELD, "MPa"),
            ("yaw servo pulleys", "set screws of the horn across the ring under the disc", bridged(one / (4. * P.HORN), W.AIR), cell.YIELD["screw"], "MPa"),
            ("lock pin", "it bends when the clutch is turned back, limit of a screw", hold * (gap + pin / 2.) / (pi * pin**3 / 32.), cell.YIELD["screw"], "MPa"),
            ("lock pin", "it presses and tilts in the bridge", hold / (pin * h) + 6. * hold * (h / 2. + gap + pin / 2.) / (pin * h**2), joint.YIELD["7075-T6"], "MPa"),
            ("bridge", "the worst of three M5 bends, their spacers not counted", on_bridge(name) * bent, cell.YIELD["screw8"], "MPa"),
            ("bridge", "the same with the lock pin in, when the clutch is turned back", on_bridge("palm", True) * bent, cell.YIELD["screw8"], "MPa"),
            ("case of a yaw servo", "three 2 mm screws hold its torque alone", case(one, 6. - W.SHEET8), CASE, "MPa"),
            ("yaw belt", "one strand, what the catalogue allows", about / RADIUS + TIGHT, BELT, "N"),
            ("yaw belt", "one strand, where it breaks", about / RADIUS + TIGHT, BREAKS, "N"),
            ("yaw belt", "in work, pull of both servos against another maker's rating for all day", 2e3 * WORK / SMALL, 1e3 * ALL_DAY / SMALL, "N")]


def margins(name="palm"):
    """Like cell.margins(): (part, what is asked, value, limit, unit). What has no row stands in OPEN."""
    c, (moment, across) = cell.cases()[name], at_yaw(name)
    low = 1e3 * c["bend"] + c["side"] * P.AXLE_SEAT                 # N mm at the pitch axis
    mid = W.ARM[0] + W.BALL[2] / 2.                                 # |y| of the bearings in the arms
    pull = low / (2. * mid) + c["push"] / 2.                        # N on one arm, along the forearm
    stall = W.STALL_NM * 1e3 / (W.TEETH["pitch"][1] / 2.) / cos(radians(20.))
    a6, a7, t = joint.YIELD["6061-T6"], joint.YIELD["7075-T6"], W.SHEET4
    seat, z = (W.NECK_BALL[1] + W.GLUED) / 2., W.CROSS[0][0]             # radius of the hole for the neck bearing; root of the arm
    side = W.HEAD_WIDE - seat                                       # what stays beside it. The cheeks that are glued on are not counted
    hole = 6. * (pull / 2. * .42 * seat) / (t * side**2) + pull * W.AXIS / (seat + W.HEAD_WIDE) / (t * side) + 6. * c["side"] * (z - W.AXIS) / (2. * side * t**2)
    root = 6. * c["side"] * z / (26. * t**2) + 6. * pull * z / (t * 42.**2)
    bolt = joint.tension(cell.WEAK, ARMS, 5.)
    turn = pull * sum(W.CROSS[0] + W.CROSS[1]) / 4.                 # N mm that turn one arm on its four tabs
    spot = hypot(W.SLOTS[0], .5 * (W.CROSS[1][0] - W.CROSS[0][0]))
    tab = turn / (4. * spot) + pull / 4.
    r, d = (v / 2. for v in W.SPINDLE)
    m, about = 1e3 * moment, about_yaw(name)
    yaw, high = m / SPAN + across, m / SPAN
    pitch, one = about_pitch(name), SHARE * about_pitch(name) * W.TEETH["pitch"][1] / W.TEETH["pitch"][0]            # N mm on the pinion of the more loaded side
    push_, row_ = neck(name)
    roll = max(1e3 * c["twist"], W.STALL_NM * 1e3 * W.TEETH["roll"][0] / W.TEETH["roll"][1] / SHARE)
    a, b = tooth("pitch", pitch, W.mesh()), tooth("roll", roll, W.SHEET19)
    low_ = with_belt(name)[1]
    mine = SHARE * roll * W.TEETH["roll"][1] / W.TEETH["roll"][0]   # N mm on the more loaded roll pinion
    set_ = mine / (4. * P.HORN) + mine / (W.TEETH["roll"][1] / 2.) / cos(radians(20.)) / 4.                    # N on one set screw of its horn
    out = W.NECK_Y[0] - .5 * (W.PINION[0] + W.GEAR_Y[1])            # mm from the middle of the teeth to the face on which the pinion is glued
    n = W.NECK_BALL[0] / 2.
    q = np.array(W.CHEEK_M3) - np.mean(W.CHEEK_M3, 0) * [0., 1.]    # the M3 of the cheeks, from their middle
    return [("bearings 609", "one of them, with a servo at stall", hypot(pull, c["side"] / 2.) + stall, BALL609, "N"),
            ("arms", "stress beside the hole for the neck bearing", hole, a6, "MPa"),
            ("arms", "stress at the cross plates, all side force on one arm", root, a6, "MPa"),
            ("arms", "all forces at once, at one point beside an M3, bricks.py", BRICKS[name]["arms"], a6, "MPa"),
            ("arms on cross plates", "pull on the upper M5", c["side"] * z / (W.CROSS[1][0] - W.CROSS[0][0]), bolt, "N"),
            ("arms on cross plates", "washer on the edge of the sheet, 30 % too tight", joint.tension(1.3, ARMS, 5.) / face(2.75, t, W.NUT_WASHER[0] / 2.), a6, "MPa"),
            ("arms on cross plates", "pressure at one tab", tab / t**2, a6, "MPa"),
            ("cross plates", "twist of one plate, shear", 2. * tab * mid / (.3 * 36. * t**2), .577 * a6, "MPa"),
            ("cross plates", "all forces at once, at one point beside a tab, bricks.py", BRICKS[name]["plates"], a6, "MPa"),
            ("spindle", "all forces at once, where it leaves the upper plate, mean over 10 mm3, bricks.py", BRICKS[name]["spindle"], a6, "MPa"),
            ("spindle", "bending below the lower bearing", m / (pi * (r**4 - d**4) / (4. * r)), a6, "MPa"),
            ("spindle", "pressure in the two cross plates", m / (W.CROSS[1][0] - W.CROSS[0][0]) / (2. * r * t), a6, "MPa"),
            ("spindle", "glue in the cross plates, a push and the yaw torque", hypot(c["push"], behind_clutch(name) / r) / (4. * pi * r * t), GLUE, "MPa"),
            ("yaw bearings 6904", "the lower one, standing still", yaw, BALL6904, "N"),
            ("yaw bearings 6904", "the upper one, standing still", high, BALL6904, "N"),
            ("yaw bearings 6904", "the lower one with the belt, push and pull as in the runs", low_, BALL6904, "N"),
            ("yaw bearings 6904", "the upper one with the belt, a pull as strong as the push", with_belt(name, c["push"])[0], BALL6904, "N"),
            ("yaw ring", "a push presses it on the lower bearing", c["push"] / (pi * (W.YAW_RINGS**2 / 4. - 10.1**2)), joint.WORST[0], "MPa"),
            ("pitch wheels", "root of a tooth, aluminium", a["wheel"], a7, "MPa"),
            ("pitch pinions", "root of a tooth, steel", a["pinion"], STEEL_YIELD, "MPa"),
            ("pitch neck", "worse row of a bearing 3804, standing still", row_, BALL3804 / 2., "N"),
            ("pitch neck", "glue of the pinion, its side force bends the joint", hypot(push_ * out / (pi * (n**4 - 3.**4) / (4. * n)), push_ / (pi * (n**2 - 9.))), GLUE, "MPa"),
            ("pitch neck", "two pins 3 x 16 press on its sheets", (one / (2. * W.DOWEL[0]) + push_ / 2.) / (W.DOWEL[1] * 2. * W.SHEET19), a7, "MPa"),
            ("pitch horn set screws", "four M3 across the gap behind the neck, torque alone", bridged(one / (4. * P.HORN), W.PITCH_HORN - W.NECK_Y[0] - 2. * W.SHEET19), cell.YIELD["screw"], "MPa"),
            ("case of a pitch servo", "three 2 mm screws hold its torque alone", case(one, 8. - W.SHEET8), CASE, "MPa"),
            ("cheeks", "four M3 hold that torque on the arm, press on the sheet", one * float(np.hypot(*q.T).max()) / (2. * float((q**2).sum())) / (3. * W.SHEET8), a6, "MPa"),
            ("roll wheel", "root of a tooth, aluminium", b["wheel"], a7, "MPa"),
            ("roll pinions", "root of a tooth, aluminium", b["pinion"], a7, "MPa"),
            ("roll horn set screws", "four M3, shear", set_ / 4.49, .577 * cell.YIELD["screw"], "MPa"),
            ("roll horn set screws", "press on the disc", set_ / (3. * W.DISC), DISC_YIELD, "MPa")] + cage(name) + drive(name) + stop(name)


# what python -m hardware.hand.bricks calculates with six bricks through a sheet of .250: MPa at the worst point of arms and cross plates, MPa in the spindle as a mean over 10 mm3, mm by which the hub comes closer to a
# pinion and mm by which the tops of the arms come up
BRICKS = {"largest": dict(arms=109., plates=165., spindle=93., aside=.14, up=.16), "x 1.5": dict(arms=153., plates=214., spindle=129., aside=.21, up=.23), "palm": dict(arms=203., plates=239., spindle=143., aside=.33, up=.26)}


def leans(name):
    """(mrad by which the spindle leans in the cage when a crash bends it, mm that the tops of the arms come up by then, mm of air drawn above them). The spindle's own bending is in both parts of the second number."""
    m, force = 1e3 * at_yaw(name)[0], at_yaw(name)[1]
    deep = lambda f, balls, ball: 4.36e-4 * ((5. * f / balls)**2 / ball)**(1. / 3.)         # Palmgren, mm for a ball bearing
    sag = deep(m / SPAN, 11, 4.76) + deep(m / SPAN + force, 11, 4.76) + 2. * .02            # and .02 mm of play in each, a guess
    bend = 69e3 * pi / 64. * (W.SPINDLE[0]**4 - W.SPINDLE[1]**4)
    angle = sag / SPAN + m * SPAN / (3. * bend) + m * (SPINDLE_LOW - W.CROSS[1][1]) / bend
    return 1e3 * angle, angle * hypot(W.HEAD_WIDE, W.ARM[1]) + BRICKS[name]["up"], W.CAGE["low"][0] - W.CROSS[1][1] - 3.


def aside(name):
    """(mm by which the hub comes closer to a pitch pinion from the side, .1 of it that the rings beside the wheels leave, mm of air drawn between them)."""
    return BRICKS[name]["aside"] + .1, W.PINION[0] - W.HUB_WIDE


def falls(load=0., model="m1", hand="broad"):
    """What happens at the pitch joint when the power goes while the hand points forward: {start: N m of its weight, holds: N m that the servos hold it back with, s until it hangs straight down, m/s of the tips at
    the most, joules then}. The hand and the front of the wrist from manifest.json, and a ``load`` in kg between the pads. model: friction of an STS3215 without power, as somebody measured it, robot/pendulum.py; None: no friction,
    as if the horns on both sides slipped."""
    data = json.loads(Path(__file__).with_name("manifest.json").read_text())
    unit, bodies = data["wrist"]["pitching"], data["hands"][hand]["bodies"].values()
    rows = [(1e-3 * b["g"], 1e-3 * b["mm"][0], 1e-3 * b["mm"][2], 1e-9 * b["g_mm2"][1][1]) for b in bodies] + [(1e-3 * unit["g"], 1e-3 * unit["mm"][0], 1e-3 * unit["mm"][2], 4e-4), (load, 1e-3 * (P.TIP - 15.), 0., 0.)]
    inertia = sum(m * (x * x + z * z) + i for m, x, z, i in rows)
    weight = cell.G * sum(m * x for m, x, _, _ in rows)
    ratio, motor = W.TEETH["pitch"][0] / W.TEETH["pitch"][1], None
    if model:
        from robot import pendulum
        motor = pendulum.MODELS[model]
        inertia += 2. * ratio**2 * motor.inertia
    dt, angle, speed, t, top = 1e-3, 0., 0., 0., 0.
    drag = lambda pull, w: 2. * ratio * (motor.dry(0., pull / (2. * ratio), ratio * w) + motor.viscous * ratio * abs(w)) if motor else 0.
    holds = drag(weight, 0.)
    while angle < pi / 2. and weight > holds and t < 10.:
        pull = weight * cos(angle)
        speed = max(0., speed + dt * (pull - drag(pull, speed)) / inertia)
        angle, t, top = angle + dt * speed, t + dt, max(top, speed)
        if speed == 0.:
            break
    down = angle >= pi / 2.
    return dict(start=weight, holds=holds, s=t if down else None, speed=top * 1e-3 * P.TIP, joules=.5 * inertia * top**2, stops_deg=None if down else float(np.degrees(angle)))


OPEN = {
    "clutch": f"the pressure on its linings is over the limit of the table that their friction comes from. It gives a woven lining without asbestos on cast iron {LINING[0]:.2f} to {LINING[1]:.2f} and allows it .55 to {PRESSED[0]:.2f} MPa, an organic woven one with the same friction only .35 to {ORGANIC:.2f}, and here it gets {clutch()[2] / clutch()[1]:.2f} at the lower "
              f"friction and {clutch()[2] / clutch()[1] * LINING[0] / LINING[1]:.2f} at the upper one. Other makers allow 1.4 and 1.7, one 3.0. In .8 mm only paper-based lining is made, and nobody was found who says what that does on 7075, what pressure it bears and how much its grip "
              f"changes with dust, heat and time. So the six M3 are set by a trial on the bench, {W.SLIP[0]:g} to {W.SLIP[1]:g} N m, and tried again after a day: set to {W.SLIP[1]:g} it is down at {W.SLIP[0]:g} when linings and glue have settled by {settles():.3f} mm. Only this trial can settle the row. "
              "The program does not notice when it slips: the encoders sit in the servos. A stripe of paint across lid and flange shows it and nothing else does. A magnet on the flange and a Hall switch on the cage would tell the program, not drawn",
    "tape of the clutch": f"the belt presses the rim on the PTFE tape around the hub. With a friction of {TAPE:.2f} the clutch takes {1e-3 * lets_go():.1f} N m in the wrist when the trial has set it to {W.SLIP[1]:g}. More friction than that, and belt and servo cases get more too: "
                          f"the strand reaches its {BELT:.0f} N at {1e-3 * (BELT - TIGHT) * RADIUS:.1f} N m, the case of a servo its {CASE:.0f} MPa at {1e-3 * lets_go() * CASE / case(SHARE * lets_go() * SMALL / RADIUS, 6. - W.SHEET8):.1f}",
    "belt": f"at what force it jumps a tooth nobody has looked up. The slack strand is empty from {2e-3 * TIGHT * RADIUS:.1f} N m on, {2. * TIGHT * RADIUS / STALL:.0%} of stall. With both servos at stall it carries {STALL / RADIUS + TIGHT:.0f} N, within "
            f"{BELT:.0f} of its own catalogue. {STALL / RADIUS:.0f} of that is the pull of the servos, where another maker allows {1e3 * ALL_DAY / SMALL:.0f} for running all day. Its cover is not drawn",
    "shafts of the servos": "neither the teeth nor the belt pull at them any more. What is left comes from the glue between horn and neck or disc: it sets while the bearing holds both in line, so it starts at nothing. How far the shaft of a servo "
                            "runs out while it turns nobody has measured, and that pushes back and forth",
    "gears of the servos": f"when the clutch slips the gears of the more loaded yaw servo hold {1e-3 * SHARE * lets_go() * SMALL / RADIUS:.1f} N m, those of a pitch servo {1e-3 * SHARE * about_pitch('palm') * W.TEETH['pitch'][1] / W.TEETH['pitch'][0]:.1f} at all that the "
                           f"palm holds, where the motor gives {W.STALL_NM:.1f}. No page says what they bear",
    "cases of the servos": "they hold the torque with three 2 mm screws in plastic of unknown strength. The rows ask the plastic for less than printed PETG holds. The raised part of the case in its slot helps, and is not counted",
    "teeth": "wear of laser-cut aluminium on steel and on aluminium, and how even the laser cuts gaps of 1.1 to 1.2 mm in sheets of 4.8 and 6.35 mm",
    "brake": "hardware/BOM.md has a spring brake for each pitch joint. There is no place for it here. Without power the hand falls: WITHOUT POWER, above",
    "horns": "the set screws of all three drives reach 3 to 4 mm into the horn, whose thickness is 4.5 mm in the maker's STEP file. Another servo's horn was measured with 2.1: measure one before ordering screws",
    "tube": "how much the bought tube is thicker or thinner than 20 mm. It has to slide into both yaw bearings: emery cloth if it is too thick",
    "a blow on the servo case": f"the pitch servos stand outside the arms, {W.CHEEK[1][1] + 32. + 2.6:.0f} mm from the middle, and are hit first"}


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


def ways():
    """Ways to drive the yaw joint at all that the palm holds: {way: ({part: (value, limit, unit)}, N m on the more loaded servo, g and dollars more than in the last drawing, how much higher or wider it stands)}.
    Mass, price and size of the ways that are not drawn are estimates, the prices from parts.csv."""
    all_, slip = about_yaw("palm"), behind_clutch("palm")
    strand = lambda n: n / RADIUS + TIGHT
    pin = lambda n: hypot(strand(n), n / 2. / RADIUS + TIGHT)
    servo = lambda n, ratio=RADIUS / SMALL: 1e-3 * SHARE * n / ratio
    teeth_ = tooth("roll", all_, W.SHEET19)                         # a pair like that of the roll drive, 44 to 34
    back = lambda n, ratio=RADIUS / SMALL: (case(1e3 * servo(n, ratio), 6. - W.SHEET8), CASE, "MPa")
    return {
        "slipping clutch, servo pulleys held on both sides (drawn)": ({"belt": (strand(slip), BELT, "N"), "bearing of a servo pulley": (pin(slip), BALL608, "N"), "case of a servo": back(slip)}, servo(slip), 136., 110., "3 mm higher"),
        "belt of 15 mm, pulleys held on both sides": ({"belt": (strand(all_), BELT * 15. / 9., "N"), "bearing of a servo pulley": (pin(all_), BALL608, "N"), "case of a servo": back(all_)}, servo(all_), 170., 90., "9 mm higher"),
        "cut gears at the spindle, no belt": ({"root of a tooth": (max(teeth_.values()), joint.YIELD["7075-T6"], "MPa"), "case of a servo": back(all_, 44. / 34.)}, servo(all_, 44. / 34.), -30., 30., "24 mm wider on each side, beside the cage"),
        "servo pulleys held on both sides, nothing else": ({"belt": (strand(all_), BELT, "N"), "bearing of a servo pulley": (pin(all_), BALL608, "N"), "case of a servo": back(all_)}, servo(all_), 110., 50., "3 mm higher"),
        "as in the last drawing, 27 to 22 teeth": ({"belt": (all_ / (27. * 5. / 2. / pi) + TIGHT, BELT, "N"), "case of a servo": back(all_, 27. / 22.)}, servo(all_, 27. / 22.), 0., 0., "no higher")}


def main():
    print("CONCEPT of the yoke, the drives and the yaw joint. Calculated, nothing built or measured.")
    for name, text in cell.CASES.items():
        print(f"\n{text}: {at_yaw(name)[0]:.0f} N m across the yaw joint, {1e-3 * about_yaw(name):.0f} around it, {1e-3 * behind_clutch(name):.1f} behind the clutch")
        cell.show(margins(name))
        over = [f"{part}, {what}" for part, what, value, limit, _ in margins(name) if value > limit]
        print("  OVER ITS LIMIT: " + "; ".join(over) + "." if over else "  Nothing is over its limit.")
        tilt, up, air = leans(name)
        print(f"  The yoke leans by {tilt:.1f} mrad in the cage, its arms come up by {up:.2f} of {air:.1f} mm. The hub moves sideways by {aside(name)[0]:.2f} of the {aside(name)[1]:.2f} mm that it stands from the pitch pinions.")
    print("\nWays to drive the yaw joint, at all that the palm holds. g and dollars for one wrist are more than in the last drawing, estimates:")
    for way, (rows, servo, g, usd, size) in ways().items():
        print(f"  {way}: " + ", ".join(f"{k} {a:.0f} of {b:.0f} {u}{' OVER' if a > b else ''}" for k, (a, b, u) in rows.items()) + f". A servo holds {servo:.1f} N m. {g:+.0f} g, {usd:+.0f} dollars, {size}")
    print("\nWithout power, the hand pointing forward (calculated with friction that others measured):")
    for load in (0., .5, 1., 2.):
        for word, model in (("both servos as they are", "m1"), ("the same, other fit", "m6"), ("no friction at all, both horns slip", None)):
            x = falls(load, model)
            print(f"  {load:.1f} kg between the pads, {word}: " + (f"straight down after {x['s']:.2f} s" if x["s"] else "stays" if not x["stops_deg"] else f"sinks to {x['stops_deg']:.0f} degrees") + f", tips at most {x['speed']:.1f} m/s, {x['joules']:.1f} J")
    print("\nPlay in mrad: " + ", ".join(f"{k} {a:.0f} to {b:.0f}, at worst {c:.0f}, with the tightest pinion {d:.0f}" for k, (a, b, c, d) in play().items()) + ". The simulated robot has 3.5, in the condition firstbuild 15.")
    long, loose, wide = coil()
    print(f"Coil at the roll joint: {long:.0f} mm of each wire. Wound up it lies on the spool, let loose it reaches a radius of {loose:.1f} mm, room for {W.COIL['r'][1]}. "
          f"Side by side its turns need {wide:.1f} mm, room for {W.COIL['x'][1] - W.COIL['x'][0]:.1f}.")
    turns = loop.shapes()
    tight = min(turns, key=lambda v: turns[v][1])
    print(f"Loop at the pitch axis: {W.LOOP['long']:.0f} mm, smallest radius {turns[tight][1]:.1f} mm at {tight} degrees, {turns[-1][1]:.1f} with the hand level. python -m hardware.hand.loop has every angle.")
    print("\nNOT KNOWN OR WITHOUT A ROW ABOVE:")
    for k, v in OPEN.items():
        print(f"  {k}: {v}.")


if __name__ == "__main__":
    main()
