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
SINK = 10., 3.35                        # counterbore in the front of this plate for the head of the M5 at the lower end of the cell: width of the usual cutter for M5 and depth. 3 mm of the sheet stay below the head and lie on the pad.
                                        # The head stands 1.65 mm out of the plate and not 5: with the plug of the converter that lost a delivery in one simulated run. A flat head would lie flush, but not hold the cell as tight, cell.py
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
BRACKET_LOW = (14.5, -33.), (8., PULL_Z - CELL["holes"] - 7.)            # (y, z) of its two lower corners
BOARD = dict(size=(23., 25.3, 1.6), at=(-44.7, 11.1, -44.6), tall=5.5, plug=(10., 8., 5.), holes=(17.8, 20.3))        # NAU7802 board, Adafruit 4538, upright beside the lower end of the cell, its plug on top:
                                        # x, z, thickness; its back lower corner; room beside it; its plug: how far it stands out with its wires, x, thickness; distances of its holes, 2.5 mm. With the plug to the
                                        # back it stood 9 mm behind everything else: the planner chose other ways, and single simulated runs lost two or three deliveries by that. Its front edge stays .44 mm behind the head of an M5 of the foot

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
SET = dict(roll=(12., 8.), pitch=(8., 4.), yaw=(6., 3.))        # length of these set screws and mm by which they stand out of the horn: through disc and pinion, 8.6 mm; into the outer sheet of the
                                        # neck, 4.8 mm; into the disc under the pulley, 2.3 mm

# --- yoke: two arms, two cross plates, a tube as yaw spindle
ARM = 25.35, 25.35 + SHEET4             # |y| of the two arms
AIR = LEAF["t"]                         # mm that a ring of the spring steel of the leaves keeps free beside the ball bearings and under the servo pulleys. A seal and the inner ring turn against what lies on the other ring
CHEEK = (ARM[1], ARM[1] + SHEET8), (ARM[1] + SHEET8 + AIR, ARM[1] + 2. * SHEET8 + AIR)  # two sheets on the outside of each arm. The inner one holds the end of the neck bearing, the outer one the servo. Between them
                                        # lies 'cheek_shim'. It touches the outer ring of the neck bearing and nothing else of it
NECK_BALL = 20., 32., 10.                    # double row angular contact bearing 3804 in arm and inner cheek: the pinion turns in it, so the shaft of the servo carries no side load. The far side of the pinion can not be
                                        # held: 1.1 mm stay there beside the wheel, and bar, tray and screws of the pitching unit sweep past at |y| below 18
NECK_Y = CHEEK[0][1] - NECK_BALL[2], CHEEK[0][1]             # its two faces
# mm, diameters: how far something that turns with the inner ring may reach over a bearing, and from where on something that holds the outer ring may. Between the two lies the seal.
# 3804-B-2RS: inner ring to 23.9, housing not wider than 30, nodeshk.com, its page (FAG). 609-2RSH: inner ring to 12.8, bearing-king.co.uk. 608-2RSH and 61801-2RS1: 10.5 and 13.8, housing 20 and 19, skf.com. These three are
# search results. 61904-2RS1: 23 and 35, SKF data sheet at docs.rs-online.com. All 28 December 2026
SHOULDER = dict(neck=(23.9, 30.), ball=(12.8, 21.2), yaw_ball=(23., 35.), pulley_ball=(10.5, 20.), bearing=(13.8, 19.))
CHEEK_HOLE = 29.8                       # of 'cheek_shim' at the neck bearing
PITCH_HORN = CHEEK[1][1] - 3.2          # |y| of the horn face of the pitch servos, whose cases stand on the outside of the cheeks
ARM_WIDE, HEAD_WIDE = 17., 21.5         # half width of an arm beside the pitch axis, and from the neck bearing up
PINION = NECK_Y[0] - SHEET4, NECK_Y[0]  # toothed sheet of .250 inch steel. It touches the inner ring. Behind it two .190 sheets fill the ring and end .7 mm in front of the horn
DOWEL = 5.9, 3., 3.2, 16.               # two pins 3 x 16 carry the torque from the neck to the pinion: their distance from the middle, thickness, hole, length
CHEEK_M3 = (17.5, 50.), (17.5, 62.)     # |x| and z of the M3 that hold both cheeks on the arm
CHEEK_TOP = 66.5                        # above it stand the heads of the M5 of the cross plates
AXIS = .5 * sum(TEETH["pitch"])         # 32 mm between pitch axis and servo shaft
BALL = 9., 24., 7.                      # bearing 609 in each arm
SHIM = 1.                               # rings between pitch wheel and bearing: at the bearing a small one of spring steel, BALL_RING, which stays on its inner ring, then rings 9 x 15. Nominal: sheets and cuts may make it
                                        # .5 to 1.5 mm, so 9 x 15 lies ready with .1, .2, .5 and 1 mm and as many go in as fit without pressing
BALL_RING = 12.4, 9.25                  # outside and bore of the small one
CROSS = (69., 69. + SHEET4), (88., 88. + SHEET4)        # z of the two cross plates
SLOTS = 12.5, 8.                        # |x| and width of their tabs in the arms
SPINDLE = 20., 14.                      # aluminium tube, glued into both cross plates. The cables go through it
SPINDLE_EDGE = 1.                       # radius of both its inner edges: the cable moves over the lower one and is pulled in over the upper one
SPINDLE_TOP = 158.                      # its upper end, above the heads of the clutch screws, so no wire lies on them
SWING = 69.                             # nothing between |y| 0 and 18 stands closer to the pitch axis than this
NUT_WASHER = 10., 1.                    # washer DIN 125 for M5 between the nut of an arm and the edge of the cross plate: outside, thickness. The round face of a nut, 6.9 mm, would press on 4 mm2 there
# --- yaw: a cage of sheets on the end of the 30 mm forearm tube, two bearings 6904, a slipping clutch on the spindle, one belt round both servos
YAW_BALL = (20., 37., 9.), (20., 37., 9.)               # two 6904
YAW_Z = 98.7, 132.2                     # underside of the two bearings
YAW_RINGS = 22.6                        # outside of the two printed rings that touch the inner rings of these bearings
YAW_TURN = 144.9                        # degrees by which the simulated yaw joint turns to either side, read from the compiled model
FORE_TUBE = dict(size=30., wall=2., z=120., front=-24.)          # square tube, middle, and where it ends
CAGE = dict(top=(135., 135. + SHEET19), low=(105. - SHEET19, 105.), wide=27., back=-82., side=(15.15, 15.15 + SHEET8), long=(-78., -21.), tabs=((-36., -24.), (-66., -50.)), bolts=(-42., -74.), bolt_y=21.2, pin=-58., hole=(-50., -29., 111., 129.),
            window=(-72., -32., 10.), prong=(-114.35, -90., 5.2, 13.8))         # one plate on the tube, one under it, each with the seat of a bearing, one at each side with tabs in both. Four M5 press the two plates on the
                                        # tube beside it, so the tube needs one hole only, for a pin. Under the lower plate pass the tops of the arms: within 38 mm of the spindle nothing hangs lower, the heads
                                        # of the four M5 stand further out. prong: x from, to, |y| from, to of the two ends of the upper plate that the screws of the servo plate press on
PULLEY = dict(yaw=32, servo=26, pitch=5., belt=(144.2, 153.2), x=-248.4, y=28., long=700.)               # HTD 5M belt 700-5M-9
SERVO_PLATE = 135. + SHEET8, 135. + 2. * SHEET8         # on a strip of the same sheet on the tube
PLATE_BOLTS = PULLEY["x"] + 40., PULLEY["x"] - 48.      # x of the two upright M5 that hold the servo plate down on the tube, in slots of 8 mm
JACK = dict(y=9.5, long=80., head=3.5, slot=2.7, nut=-193.9, front=-183.9, half=17.5, hook=(-279.4, 5.2))          # the stop of the servo plate: two hexagon screws M5 that lie on the tube beside its slot. Their nuts sit in pockets of the
                                        # plate, their heads press on the cage. So the pull of the belt goes from the plate into the cage that carries the spindle. nut: x of its rear face. front: end of the plate,
                                        # half: its half width there. hook: x and |y| of two holes for the cord of the scale that sets the belt. The plate can move by 4 mm either way, as far as the slots of its upright M5 go
# the clutch: a pulley of three toothed sheets that turns on the edge of a hub, pressed between hub and lid through two linings. Nothing but friction holds it
HUB_Z = 142.5, 142.5 + SHEET19          # .190 sheet, glued on the spindle
CLUTCH = dict(hub=20.6, bore=20.9, inner=15.4, outer=20.7, at=13.3, screws=6, lining=.8, spring=(6., 3.2, .3, .15), stack=1.4)         # mm: radius of the hub, of the pulley around it (adhesive tape of PTFE, layers of .1 mm, lies in
                                        # between), of the linings and of the sheet between them, of the six M3; thickness of a lining; disc spring DIN 2093: outside, bore, sheet, free cone. Four on each M3, two and two against each other: 1.5 mm free
WEB_Z = HUB_Z[1] + CLUTCH["lining"], HUB_Z[1] + CLUTCH["lining"] + SHEET8                # the sheet between the linings
LID_Z = WEB_Z[1] + CLUTCH["lining"], WEB_Z[1] + CLUTCH["lining"] + DISC
FLANGE = 28.                            # radius of the ring that keeps the belt from climbing
SLIP = 8.2, 10.5                        # N m around the spindle at which it has to let go on the bench: more than both servos hold, less than the belt bears. Turning the six M3 sets it
# the servo pulleys turn on a pin that hangs from a bridge above them
YAW_HORN = SERVO_PLATE[0] + 3.2         # face of the horn: .025 mm above the plate
PULLEY_Z = YAW_HORN + AIR, YAW_HORN + AIR + DISC            # a .090 disc with a rim under the belt. On it two toothed .190 sheets. A ring of spring steel, PULLEY_SHIM, between horn and disc lifts it off the servo plate
PULLEY_SHIM = 9.5                       # radius of that ring
PULLEY_RIM = 22.7                       # radius of the disc
BALL608, PULLEY_PIN = (8., 22., 7.), 14.                # bearing in the middle of the belt; length of the dowel pin 8 x 14 in it
STAND = dict(size=(8., 5.3, 12.), washer=.8, at=((28., 21.), (28., -21.), (0., 0.)))         # three spacers for M5: outside, bore, length, and rings of .5 and .3 mm on each; x and y from the shafts
BRIDGE = SERVO_PLATE[1] + 12.8, SERVO_PLATE[1] + 12.8 + SHEET19
LOCK = dict(pin=(3., 30.), hole=3.4, at=14.5)           # a pin that is dropped by hand through 'bridge' into the servo pulley on the +y side, power off: it holds the belt, so that the clutch can be turned back after it has slipped.
                                        # Diameter and length, hole, mm from the middle of the pulley towards the middle of the wrist
FORWARD = 16.                           # mm that the servo plate stands nearer to the spindle while the belt is laid over flange and bridge
SAG = 5., 5.2                           # N in the middle of the long strand of the belt, and mm by which it gives way then: that is yoke.TIGHT
COIL = dict(r=(19.3, 29.2), x=(24.1, 40.3), turns=2.5, wires=(1.9, 1.9, 1.3))          # cable of roll and jaw servos round the four spacers: two 20 AWG and one 26 AWG with silicone, outside diameters
# the loop at the pitch axis, loop.py. A cable tie holds the bundle on the mast of 'tray', beside the bar: from there it runs free into the spindle. at: where it leaves the tie; leaves: degrees, backwards and a little down
LOOP = dict(long=130., at=(-39., -12.4, -10.), leaves=198., thick=5.)
MAST = dict(x=(-41., -34.), y=(-9.9, -7.4), top=-3., tie=(-37.5, 3.6))      # its plate, 1 mm beside the bar and 2.5 thick: 3 N at the tie, the most of loop.py, pull its layers apart with 9 MPa; x of the tie and how far above and below the bundle it goes through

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
    if not SHOULDER["neck"][0] + 1. < CHEEK_HOLE < SHOULDER["neck"][1] or BALL_RING[0] > SHOULDER["ball"][0] - .2 or YAW_RINGS > SHOULDER["yaw_ball"][0] - .2 or BALL608[0] > SHOULDER["pulley_ball"][0]:
        out.append("something that turns with one ring of a bearing lies on the seal or on the other ring")
    return out