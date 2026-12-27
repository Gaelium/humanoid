"""Numbers of the wrist behind the palm: NOT RELEASED, nothing of it built or measured. wristcad.py draws it, cell.py and yoke.py calculate it. Millimetres, newtons, frame of params.py.

They stand apart from params.py on purpose: params.sha(), the numbers of the printing page and the list of sources in the manifest speak of the hands that are printed and simulated. A
change here moves none of them, and the manifest keeps sha() of this file and of wristcad.py beside the wrist.

One wrist for both hands, from the axle in the palm to the forearm tube. Almost everything is cut by a laser from flat sheet, all sheets of the pitching unit across the roll axis but the two
pitch wheels. Sheets are named by their inch size, because that is how the shop sells them.
"""
import hashlib
import json

from . import params as P

INCH = 25.4
SHEET8, SHEET19, SHEET4 = .125 * INCH, .190 * INCH, .250 * INCH     # 3.175, 4.826 and 6.35 mm, 7075-T6 and 6061-T6
ALLOY = dict(al7="7075-T6", al6="6061-T6", al5="5052-H32", steel="4130 steel", spring="1075 spring steel")
SMALLEST = {"7075-T6 .125": (.25, .375), "7075-T6 .190": (.5, .5), "7075-T6 .250": (.5, .75), "6061-T6 .125": (.25, .375), "6061-T6 .250": (.5, .75), "5052-H32 .090": (.25, .375),
            "4130 steel .250": (.5, .375), "1075 spring steel .015": (.25, .375)}           # inch: the smallest piece that the shop cuts from each sheet that is used here, sendcutsend.com/materials/min-max, read
                                        # 27 December 2026. 6061 it has neither in .090 nor in .190, in .090 only 5052
CUT_TOL, LEAF_TOL = .127, .03           # mm: +-.005 inch of the laser cut, sendcutsend.com/materials/7075-aluminum, read 27 December 2026; and +-.0012 inch in the thickness of the spring steel:
                                        # ASTM A682-02, table 5, from a scraped copy in a search result, not looked up in the standard
# Room for that cut. CUT_TOL is read as the error of a width or of a hole. The shop writes "any given cut feature or perimeter geometry may be +/-.005" (its blog on basic tolerances, same day): if it means
# each edge, a hole can be off by twice as much, and only the first parts tell. So wristcad.FIRST is ordered before the rest.
GLUED = .13                             # mm by which the seat of a ball bearing is wider than the bearing: 0 to .26 with the cut. Retaining compound fills up to .25, travers.com and henkel-adhesives.com, Loctite 638
TAB_AIR = .15                           # mm on each side of a tab in its slot: with both cuts .02 to .28. Epoxy fills it when everything stands in line
TUBE_AIR = .25                          # mm by which the holes of the cross plates and of the yaw pulley are wider than the spindle, filled with epoxy

# --- the pitching unit. Layers along x. The hub hangs on the pitch axis, the foot carries the bearings of the palm, two leaves join them
LEAF = dict(t=.015 * INCH, wide=24., z=(-7., 11.))      # one spring leaf on each side: 1075 blue temper .015 inch, width and free height
CORE = SHEET4 / 2.                      # the block is three sheets of .250 inch: the middle one, and one on each side of it
HALF = 1.5 * SHEET4                     # half of the block: the leaves lie on it. All three layers of hub and foot come from one sheet, so the leaves stand parallel
OUTER = HALF + LEAF["t"]                # outside of the leaves
HUB_M5 = (12.9, 18.5), (-12.9, 18.5), (0., 18.5)        # (y, z) of the three M5 through the hub
FOOT_M5 = (12.9, -17.), (-12.9, -17.), (0., -17.)       # and of the three through the foot
TOP, LOW, WIDE, HUB_WIDE = 23., -22.4, 17.4, 18.        # upper end of the hub, lower end of the foot, half widths of the foot and of the hub
CROWN_LOW = 10.2                        # lower end of the middle sheet of the hub: 12.8 mm tall. Between 10.2 and 11 it stands free between the leaves
NUTBAR = 26., 14.2, 13.2, 8.5, 10.      # the bar with the three threads: its upper end, its lower end in the middle and beside it, and |y| between which that changes. The bearing plate stands below it, 1.1 mm away.
                                        # 12.8 mm tall, for SMALLEST. The spool is as high
PLATE_LOW = -25.1                       # lower end of the bearing plate: 38.2 mm tall, so that the shop can cut its seven threads: it takes nothing below 1 x 1.5 inch for that (sendcutsend.com/services/tapping)
WINDOWS = (4.5, 8.4, 14.8, 20.6), (4.5, 8.4, -19.6, -11.6)      # |y| and z of openings between the screws of hub and foot, to save weight. The leaves have none, and 3.8 mm stay beside their free part
LEGS = 12.55, -5.6                      # inner side and lower end of the two legs of the hub that hold the pitch axle between them
TAB = 4.6, 10.1                         # z of the tabs at these legs. They go through slots in the pitch wheels
TONGUE = OUTER + SHEET8, OUTER + SHEET8 + SHEET19           # |x| of the plate behind the hub that holds the upper end of the cell
BRACKET = OUTER, OUTER + SHEET4         # |x| of the plate behind the foot that holds its lower end
FRONT_X = OUTER, OUTER + SHEET19        # spacer in front of the foot: room for the front leaf
PLATE_X = FRONT_X[1], FRONT_X[1] + SHEET4               # bearing plate
POST = 20., 8., 4.3                     # four spacers for M4 as bought: length, outside, bore
POSTS = (13., 7.9), (-13., 7.9), (12.6, -8.5), (-12.6, -8.5)
WHEEL = PLATE_X[1] + POST[0], PLATE_X[1] + POST[0] + SHEET19   # the fixed 44-tooth roll wheel
RACE = 12., 21., 5.                     # bearing 6801: bore, outside, width
REAR, FORE = PLATE_X[0] + .7, WHEEL[0]  # back of the rear and of the front one, both glued in
AXLE_END = PLATE_X[0] - .3              # rear end of the axle

# --- the load cell, Phidgets 3135, 50 kg: its drawing (55 x 12.65 x 12.65 mm, two M5 threads 40 mm apart) and STEP file
CELL = dict(long=55., square=12.65, holes=40., core=4.134, eye=(2.91, 3.59, 1.5), rated=490.3, most=588.4)     # N rated and N allowed; eye: radius and |z| of the two holes, radius of the one between them
PULL_Z = .5 * sum(LEAF["z"])            # height of the M3 that ties the cell to the hub: the middle of the leaves, about which the foot turns when something bends it. So bending does not pull on it
PAD = 6.3, -32., 12.9                   # half width and upper end of the two pads of .250 sheet between bracket and cell. They go down to its lower end. Flat pads and no round spacer: a push of 343 N
                                        # bends this joint with 12 N m. Above -32 the cell has to stay free, there it begins to bend. Away from the board they reach 12.9 mm out: that carries nothing, it
                                        # only makes the piece as large as the shop asks, SMALLEST
CELL_GAP = 2. * SHEET4
WASHER = .5, 7.                         # washer DIN 125 for M3: thickness, outside. One behind the cell and one in front of it: an M3 nut alone would stand on the rim of the M5 thread
NUT3 = 2.4                              # height of an M3 nut
BOARD = dict(size=(25.3, 23., 1.6), at=(-43.6, 11.6, -44.6), tall=5.5, plug=(10., 8., 5.), holes=(20.3, 17.8))        # NAU7802 board, Adafruit 4538, upright beside the lower end of the cell:
                                        # x, z, thickness; its back lower corner; room beside it; its plug; distances of its holes, 2.5 mm

TRAVEL = .5                             # mm that foot and palm may move against the hub, to either side, before anything touches. cell.moves() says .41 at most, with 1.5 times the largest push

# --- pitch axis: an M6 through everything, two inner rings of needle bearings as seats of the ball bearings
TUBE = 12., 6.4                         # spacer tube between the legs: outside, bore
GEAR_Y = HUB_WIDE, HUB_WIDE + SHEET4    # |y| of the 44-tooth pitch wheels
RING = 6., 9., 12.                      # IR 6x9x12: bore, outside, length
TEETH = dict(pitch=(44, 20), roll=(44, 34))     # robot/wrist_load.py, module 1, 20 degrees
SHIFT = dict(pitch=.3, roll=0.)         # mm by which the teeth of a pinion stand further out and those of its wheel further in, teeth.py: more metal at the root of a wheel with 20 teeth
CORNER = dict(pitch=.35, roll=.25)      # mm, radius at the root of the teeth. With .35 the tips of the roll pair would come nearer to the corners than their flanks are to each other
PLAY = .35                              # lost motion cut into both flanks of a pair, mm. Two teeth .127 too thick take .25 of it, wheels .127 too near to each other .09: it never jams
PLAYS = PLAY, .1, -.15                  # the first order has each pinion in these three sizes, with teeth .13 and .25 mm fatter. A wheel gives half of PLAY, its pinion half of the other number: together .35, .23
                                        # or .1 mm. The tightest that still turns freely stays
KEEP = 18., 207.                        # degrees of the pitch wheel that carry teeth, from +x towards +z. The pinion touches at 90 with the hand level, at 193 with the hand 103 down, at 32 with it 58 up

# --- roll drives: the pinion on the horn of each roll servo
ROLL_PINION = P.ROLL_GEAR[1] - SHEET4, P.ROLL_GEAR[1]            # its front stays where the hand has it
STALL_NM = 2.942                        # N m of one STS3215 at 12 V that is held fast: 30 kg cm, its page. robot/wrist_load.py lets it use 2.0
HORN_X = P.ROLL_FACE - 3.2              # face of the horn. A disc of .090 inch fills the 2.3 mm between it and the pinion: 5052-H32, the only aluminium that the shop has in .090
DISC = .090 * INCH
PIN = 1.7                               # mm, radius of the holes for the four M3 set screws that stand out of a horn
HORN_THICK = 4.5                        # mm of a horn, all of it thread: from the maker's STEP file, cad.servo(). Nobody has measured one
SET = dict(roll=(12., 8.), pitch=(6., 3.), yaw=(12., 8.))       # length of these set screws and mm by which they stand out of the horn: through disc and pinion, 8.6 mm; into the disc, 3.2 mm; into the
                                        # printed pulley

# --- yoke: two arms, two cross plates, a tube as yaw spindle
PITCH_HORN = 28.5                       # |y| of the horn face of the pitch servos, whose cases stand on the outside of the arms
ARM = PITCH_HORN + 3.2 - SHEET4, PITCH_HORN + 3.2
ARM_WIDE = 17.                          # half width of an arm: 5.2 mm of it stay on either side of the hole for the horn
PINION = PITCH_HORN - SHEET8 - SHEET4, PITCH_HORN - SHEET8, PITCH_HORN          # toothed sheet of .250 inch steel, and a disc of .125 between it and the horn
DOWEL = 4.6, 3., 3.2                    # two pins 3 x 8 carry the torque from disc to pinion: their distance from the middle, thickness, hole. The four screws of the horn end in the disc: holes at 7 mm would leave
                                        # .35 mm to the gaps between the teeth, and by finite elements they double the stress at the root
AXIS = .5 * sum(TEETH["pitch"])         # 32 mm between pitch axis and servo shaft
BALL = 9., 24., 7.                      # bearing 609 in each arm
SHIM = 1.                               # rings 9 x 15 between pitch wheel and bearing. Nominal: sheets and cuts may make it .5 to 1.5 mm, so .1, .2, .5 and 1 mm lie ready and as many go in as fit without pressing
CROSS = (69., 69. + SHEET4), (88., 88. + SHEET4)        # z of the two cross plates
SLOTS = 12.5, 8.                        # |x| and width of their tabs in the arms
SPINDLE = 20., 14.                      # aluminium tube, glued into both cross plates. The cables go through it
SWING = 69.                             # nothing between |y| 0 and 18 stands closer to the pitch axis than this
# --- yaw: a printed block on the end of the 30 mm forearm tube, two bearings 6804, one belt round both servos
YAW_BALL = (20., 37., 9.), (20., 32., 7.)               # below 6904, above 6804
YAW_Z = 98.7, 134.2                     # underside of the two bearings
BLOCK = dict(x=-128., wide=27., z=(98.6, 142.), low=102.7, bolts=(-40., -112.))       # rear end, half width, z from, to; the round front part begins at low - 2.5; x of the two M5 through the tube. Under it
                                        # pass the tops of the arms when the hand turns around z. It holds the tube on 104 mm: on the 56 of the first drawing the layers were asked for too much, yoke.py
YAW_TURN = 144.9                        # degrees by which the simulated yaw joint turns to either side, read from the compiled model
FORE_TUBE = dict(size=30., wall=2., z=120., front=-24.)          # square tube, middle, and where it ends
PULLEY = dict(yaw=27, servo=22, pitch=5., z=(143., 155.), belt=(144.5, 153.5), x=-247.1, y=28., pins=8.)          # HTD 5M belt 675-5M-9; mm by which the set screws of a horn reach into its pulley
YAW_SHEETS = 144.15                     # underside of the two .190 sheets that make the yaw pulley. They are glued on the spindle and stand on a ring on the upper bearing
SERVO_PLATE = 135. + SHEET8, 135. + 2. * SHEET8         # on a strip of the same sheet on the tube
PLATE_BOLTS = PULLEY["x"] + 40., PULLEY["x"] - 48.      # x of the two upright M5 that hold the servo plate down on the tube, in slots of 8 mm
JACK = dict(y=9.5, long=60., head=3.5, slot=2.7, nut=-193.9, heel=(26., 135.2, 148.), front=-183.9, half=17.5)          # the stop of the servo plate: two hexagon screws M5 that lie on the tube beside its slot. Their nuts sit in
                                        # pockets of the plate, their heads press on a heel of .250 sheet at the back of the printed block. So the pull of the belt goes from the plate into the block that
                                        # carries the spindle, and turning them sets the tension. nut: x of its rear face. heel: half width, z from, to: the block ends at 142, the rest is for SMALLEST.
                                        # front: end of the plate, half: its half width there. The plate can move by 4 mm either way, as far as the slots of its two upright M5 go
SAG = 5., 5.                            # N in the middle of the long strand of the belt, and mm by which it gives way then: that is yoke.TIGHT
COIL = dict(r=(19.3, 29.2), x=(24.1, 40.3), turns=2.5, wires=(1.9, 1.9, 1.3))          # cable of roll and jaw servos round the four spacers: two 20 AWG and one 26 AWG with silicone, outside diameters

# --- screws. thread: (clearance hole, core that is drilled for the thread, spanner), ISO 273 fine to medium
HOLES = {2.: (2.4, 1.7), 2.5: (2.9, 2.1), 3.: (3.4, 2.5), 4.: (4.3, 3.3), 5.: (5.3, 4.2), 6.: (6.4, 5.)}

NUMBERS = {k: v for k, v in globals().items() if k.isupper() and k != "P"}


def cell_x():
    """x of the front and of the back of the cell."""
    front = -(BRACKET[1] + CELL_GAP)
    return front, front - CELL["square"]


def free():
    """mm of the M3 between its two nuts, where it can bend."""
    return -TONGUE[1] - NUT3 - (cell_x()[0] + WASHER[0] + NUT3)


def mesh():
    """mm of width on which a pitch wheel and the one toothed sheet of its pinion touch."""
    return min(GEAR_Y[1], PINION[1]) - max(GEAR_Y[0], PINION[0])


def sha():
    """Identity of these numbers and of the code that shapes the wrist."""
    from pathlib import Path
    code = b"".join(Path(__file__).with_name(n).read_bytes() for n in ("wristcad.py", "teeth.py"))
    return hashlib.sha256(json.dumps(NUMBERS, sort_keys=True, separators=(",", ":")).encode() + code).hexdigest()


def problems():
    """Rules that need no CAD, as text."""
    out = []
    if abs(sum(TEETH["roll"]) / 2. - P.ROLL_Y) > 1e-9 or abs(AXIS - 32.) > 1e-9:
        out.append("wheels and pinions do not stand at the distance of their teeth")
    if min(WHEEL[1], ROLL_PINION[1]) - max(WHEEL[0], ROLL_PINION[0]) < .9 * SHEET19:
        out.append("roll wheel and pinions do not cover each other")
    if mesh() < 5.:
        out.append("pitch wheels and pinions do not cover each other")
    if WHEEL[1] > P.PALM[0] - .5 or P.AXLE_SEAT - AXLE_END < 30.:
        out.append("roll wheel or axle miss the palm")
    if free() < 5.:
        out.append("no room for a spanner between the nuts of the cell")
    if abs(HORN_X - ROLL_PINION[1] - DISC) > .05:
        out.append("the disc does not fill the way from the horn to the roll pinion")
    corner = max((x * x + z * z)**.5 for x in cell_x() for z in (PULL_Z + 7.5, PULL_Z + 7.5 - CELL["long"]))
    if corner > SWING - 5.:
        out.append("the cell comes too close to the yoke")
    return out