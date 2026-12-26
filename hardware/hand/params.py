"""All dimensions of the broad and the slim hand. Millimetres, newtons, degrees, grams. No CAD import.

Frame: the hand frame of the simulated robot. x is reach (wrist pitch axis at 0, tip end at 184), y is the
closing direction (contact plane at 0), z runs across the finger. Parts are drawn for the finger on the +y
side ("l") at zero opening. The other finger is the same part turned 180 degrees about x.

Mechanism, after Robonine (see NOTICE): one STS3215, a pinion and two racks. Changed here:
  opening 84 -> 105, module 0.8 -> 1.0 with 20 teeth, so full travel is 301 degrees, inside one encoder turn
  two rods -> four, two per finger, so each finger rides on 40 mm of sleeve instead of 16 mm. At the
      62 mm distance from the rods to the tips the short sleeve would lose most of the drive to friction
  finger -> the tip outline of the simulated robot (robot/short_end.py), so existing plans still fit
  toe -> a sprung cartridge with a replaceable cap, the same on both hands
  palm -> new: one bracket per hand between the two roll drives of the simulated robot and the frame
"""
from dataclasses import asdict, dataclass
import hashlib
import json
from math import degrees, pi

from robot.rack import EFFICIENCY, RADIUS, RATED, STALL

# ============================== YOUR NUMBERS, for the owner ==============================
# The printing page (order.py, step 2) sends you here. Change only what stands between = and #,
# with a point and no comma, for example 6.3 or 1350. Then save the file.
GEAR_PLAY = .15             # total lost motion cut into both flanks, mm; the gear coupon tries three values
SEAT = 9.1                  # hole in the finger that holds a sleeve; the coupon tries 9.0 to 9.2
CAP_CLEAR = 0.              # cap on the toe, per side
SLIDE = .15                 # sliding clearance of the cartridge (the spring) in its pocket, per side
THREAD3 = 2.5               # hole that an M3 screw cuts its own thread into. Not THREAD25
E_PETG = 1500.              # MPa, printed, in plane. Not measured. Data sheets of high-flow PETG say up to 2050
BORE = 6.2                  # bore of a sleeve; the coupon sleeves try 6.1 to 6.4. Not TUBE_BORE
ROD_HOLE = 6.1              # hole of a rod in the frame
CASE_CLEAR = .25            # servo case in its seat, per side
HORN = 7.                   # bolt circle radius of the servo horn. Not HORN_HOLE
# ============================== END OF YOUR NUMBERS ======================================
# Everything below belongs to the design. The export says so when a line below was changed.


@dataclass(frozen=True)
class Hand:
    name: str
    root: float             # finger thickness along y, at the rods and at the heel
    wall: float             # side wall of the frame that carries the rod ends
    heel: float             # width of the flat heel along z
    opening: float = 105.   # total gap


BROAD = Hand("broad", root=16., wall=6., heel=104.)     # the Robonine proportions, stretched
SLIM = Hand("slim", root=12., wall=5., heel=64.)
HANDS = {h.name: h for h in (BROAD, SLIM)}

# --- drive. The gear outline is robot/tooth.py: 20 teeth, 20 degree flanks, pitch radius 10, module 1.
R_PITCH, R_TIP, R_ROOT, PITCH = 10., 11., 8.75, pi
AXIS_Y = -9.                # the servo hangs off centre so that it fits between the two roll drives
RACK_REACH = 5.             # rack beyond the mesh point at full travel, contact length and one half tooth
RACK_BACK = 18.             # rack back plane from the pinion axis (z). Leaves two printed lines beside the screw heads
BEARING = (7., 3., 3.)      # 683ZZ: outer, bore, width. Two of them back the racks up
BEARING_GAP = .1            # between rack and bearing. The gear play grows by .07 mm when the rack leans on the bearing
INSERT = 80., 100.          # mm between the faces at which the fingers go in from the front, MARK included. export.py tries them in the CAD
FIRST = "l"                 # the finger that goes in first: +y, where the keeper sits. Its rack is the long one and would block the other finger
MARK = 14                   # with the jaws MARK teeth open (88 mm) the marked teeth of the gear meet the marked gaps of the racks
FORCE_SHARE = .6            # share of stall torque the driver may ask for (bimanual-fold decision 031)

# --- positions along x
PLATE = (94.5, 100.5)       # back plate
SERVO_FACE = 95.5           # front of the servo case; its raised patch reaches 1.1 further
SERVO_REAR = 63.5           # flat back of the case. A boss stands 1.9 mm out of it, the screw of the idle horn 2.6 (SERVO_BACK)
SERVO_BACK = 60.9
SERVO_HOLES = (29., 10.25), (29., -10.25), (8.3, 10.25)     # y and z from the shaft, on a servo that looks along +x
SOCKETS = 11.6, 16.2, 9.6   # recess with the two bus sockets in the back of the servo: y from the shaft, |z|. From the maker's STEP file
PLUG_ROOM = 9.              # behind that flat back: a plug stands about 6 mm out (protojoint.ai, from the drawing), its wires turn in 3 mm
GEAR = (98.7, 100.9, 105.7) # hub from, teeth from, teeth to. The leg of the -y finger passes .5 mm in front
RACK = (101.5, 106.2)
LEG = (106.2, 111.)         # finger leg the rack is screwed against
ROD_X = 116.5
FRONT = 121.4               # front of the frame, as the jaw carrier of the simulated robot
SLAB = 121.9                # finger body starts here, 0.5 in front of the frame
HEEL = 126.
CAVITY = 136.               # pocket for the toe cartridge
HEEL_END = 163.5
CAP = 167.                  # moving face starts here, 3.5 mm in front of the heel
TOE = 170.
FLAT_END = 182.
TIP = 184.

# --- frame and rods
SPAN = 26.                  # half width of the frame along z
RODS = (20., 9.5)           # |z| of the four rods. The +y finger rides on +20 and -9.5, the other on -20 and +9.5
ROD_D = 6.
SLEEVE_D, SLEEVE = 9., 40.  # outside diameter and length of a sleeve
FLAT = .45                  # flat along a sleeve: it is printed lying down, so that bending does not pull layers apart
LEDGE = 1.2                 # end wall of the hole SEAT. Friction while gripping pushes the sleeve against it
CLEAR = .4                  # sleeve of one finger inside the hole of the other, per side
KEEPER = 2.                 # plate over the open ends of the rods, two M3x6. Rods stay removable: glue would trap the servo
KEEPER_AT = 109.8, 14.75    # its screws, x and |z|
REST = .5                   # finger to side wall at full opening
HORN_HOLE = 23.             # opening in the plate (the 22 mm gear must pass). The page means HORN, not this one

# --- palm: takes the two roll drives of the simulated robot (robot/package.py servos(), gears 44/34, module 1) and the frame.
# The wrist behind it exists as a concept only, see WRIST below. Assumed here: a 44-tooth wheel fixed to the wrist spindle, and a 12 mm axle
# that turns with the palm in bearings inside the spindle. An M6 screw pulls it against a metal plate, four M5 hold the palm on the plate: joint.py.
ROLL_Y = 39.                # roll servo shafts at y = +-39: (44 + 34) / 2 mm from the roll axis
ROLL_FACE = 52.2            # front of their cases, which look back towards the wrist
ROLL_GEAR = (41.7, 46.7)    # plane of the roll gears
ROLL_TIP = (23., 18.)       # tip radius of the fixed wheel and of the two pinions
PALM = (47.2, 53.2, 88., 94.5)      # back plate from, to, end of the 160 mm housing, plane of the frame
PALM_Y, PALM_Z = 79.5, (-24.8, 22.8)        # inside the housing of the simulated robot: +-80, -25 to 23
PALM_WALL = 4.              # outer walls beside the roll servos
AXLE = 6.                   # its radius
WEB = 3.6                   # printed web behind the metal plate: whole layers. The axle passes it without touching
METAL = 26., 19., 3.18      # half width (y), half height (z) and thickness of the plate, 7075-T6, sold as .125 inch. Also a 52 mm piece of 1/8 x 1 1/2 inch flat bar
SINK = 2.8                  # depth of the 90 degree countersink of the M6 in its front, 12 mm wide there
ROOM = .4                   # pocket around it, per side
BOLTS = 20., 13.5           # |y| and |z| of the four M5x12 countersunk, heads behind, nuts in front. A longer screw reaches the jaw servo
AXLE_SEAT = PALM[0] + WEB   # the axle's end on the plate
METAL_FRONT = AXLE_SEAT + METAL[2]       # the plug of the jaw servo begins .5 mm in front of it: neither web nor plate can be thicker
WINDOW = 57., 70., 13., 32., 4.     # x from, to, |y| from, to and the cut across the corners of the four openings beside the plate, for cables. No other
                            # opening in these walls: what lies outside of it, |y| 32 to 75, carries the pull to the frame screws
FOOT = dict(thick=9., under=5.6, long=110., wide=30., hole=(50., 13.), clamp=84.)    # coupon_foot, in place of the frame: thickness, what is left under the heads of
                            # its M3x12, half length, half width, half size of its opening, and |y| from which a clamp finds room beside the palm
FRAME_SCREW = 4., 21.5      # the four M3x12 through the frame: distance from its inner side wall, |z|
NUT = (89., 91.6)           # slot for their nuts, open to the outside

# --- WRIST: A CONCEPT, NOT FOR PRINTING. wristcad.py draws it, cell.py calculates it. One unit for both hands, behind the palm of today: it takes the place of the plain
# spindle and trunnion of the simulated robot and holds the seat of the force sensor. Two frames of metal plates: the hub sits on the pitch wheels, the carriage holds the
# bearings of the axle and the fixed roll wheel. Two spring steel leaves tie the carriage to the hub. They are stiff in every direction but x, so they carry bending, side force and
# twist, and a load cell beside them reads the push. Two pins stop the carriage after STOP mm, before the cell has a third of its rated load. Plates (x, z), blocks (x from, to, z from, to).
WRIST_Y = 11., 14.2, 14.8, 18.      # |y|: carriage plates from, to, hub plates from, to. 3.2 mm sheet. The pitch wheels of the robot begin at 18
WRIST_X = -32., 12.5, 15.7, 40.5    # back of all plates, step of the carriage plate, start of the bearing housing, end of the carriage plate
LEAVES = dict(x=(-27.746, 11.254), t=.508, wide=21., z=(-14., 10.))      # middle of either leaf, thickness (.020 inch), width, free part between the clamps: hub on top, carriage below
STRIP = dict(x=4.254, t=.508, wide=20., z=(-20., -1.6))        # the soft link to the cell, from the same sheet: from its M3 screw up to its clamp on the carriage
BLOCKS = dict(front_low=(11.508, 19.5, -28., -14.), rear_low=(-27.492, -19.5, -28., -14.), front_top=(3., 11., 10., 24.), rear_top=(-27.492, -16.2, 10., 28.), link=(-1., 4., -1.6, 8.5))
CLAMP = 3.                  # steel strip that presses a leaf on its block
CELL = dict(long=55., square=12.65, holes=40., core=4.13, eye=(4.2, 3.45), x=-9.875, rated=196.1, most=235.4)      # Phidgets 3134, 20 kg, upright: its drawing and STEP file. x of its middle, N rated, N allowed
CELL_SCREW = 20., 14.8      # M3 screw from the strip into an M5 to M3 adapter in the back of the cell: length, and free length between its nut and the adapter
STOPS = (.25, -11.), (-22., -3.)    # x and z of the two pins across the unit
STOP_PIN, STOP = 6., .5     # their diameter, and their play in the holes of the carriage plates, to either side
LOCK = -27.6, 5.4           # an M4 on each side ties hub and carriage together, with a slotted shim between them: a hand without the sensor, or for transport
BOARD = dict(size=(25.3, 23., 1.6), at=(-29., 34.), tall=10., plug=(10., 8., 5.), wire=3.)     # NAU7802 board: x, y, thickness; its back edge and underside; room above it, behind it for the
                            # STEMMA QT plug, and for the wires of the cell. Room above is a guess: the page gives 4.5 mm and says that a terminal block is soldered on
RACE = (12., 24., 6.), (17., 38.7)  # bearings 6901: bore, outside, width; back of the rear and of the front one. The front one sits half in the roll wheel
COLLAR = 26.2, 38.2, 22.    # shaft collar DIN 705 A 12 between them, from, to, diameter: it takes push and pull
PITCH_GEAR = 18., 25., 23.  # the 44-tooth pitch wheels of the simulated robot: |y| from, to, tip radius
SWING = 69.                 # around the pitch axis nothing stands between |y| 0 and 18 up to here: the yoke of the simulated robot, robot/package.py
E_STEEL, LEAF_YIELD = 205000., 800.  # MPa. Blue tempered 1095: 116 ksi, "not guaranteed", oshcut.com/materialdetails/steel-1095-blue-spring-steel, read 26 December 2026. E assumed

# --- finger faces
SKIN = 1.                   # replaceable face on the heel
FACE = 2.                   # printed plate under it
TOE_WIDTH = 64.
TOE_THICK = 4.              # cap, core, cap
CAP_T = 1.
SIDE = 2.4                  # side wall of the cartridge pocket

# --- sprung toe. Stiffness and travel were agreed with package 3. spring.py calculates the force of this shape and the height of its blades.
K_TIP = 1.4                 # N/mm per finger
GIVE = 3.                   # mm the toe can be pushed back
OUT = .4                    # mm it can be pulled forward before the hook stops it. A narrower gap may fuse in the print
BLADE_T = .8                # exactly two outer walls of Bambu's 0.20 mm Standard: .42 + (.42 - .2 (1 - pi/4)) = .797. At .84 a gap stays between them, .7 is less than two
LAYER = .2                  # layer height. The blades stand on the print bed and are a whole number of layers high
BLADE_B = 6.                # thickness of the cartridge along y. A blade is as high as spring.height() says, up to this
BLADE_L = 21.2              # free length. Fixed, so that the cartridge fits for every plastic: only the height of the blades follows the stiffness
BLADE_X = 146.2, 149.8      # back of the two blades on each side of the spine, at the spine
LEAN = .9                   # their other end is this much further forward: the pull on the rails at the end of the way becomes a push at its start
SPINE = 3.35                # half width of the spine between the blades
CROSSBAR = 162.5            # its back
NECK = 157.5, 2.            # from here to the crossbar a rail is only this wide (five lines), on its inner side
MU_PRINT = .25              # assumed: printed PETG on steel and on itself, dry. Not measured

# --- materials. PETG and TPU from the data sheets quoted in bimanual-fold hardware/gripper/cad/params.py. E_PETG stands above
E_RANGE = 1200., 2050.      # what the page accepts as a good reading of the spring coupon
E_TUBE = 110000.            # MPa, pultruded carbon tube, along the fibre
BEND = 48., 64.             # MPa bending strength of printed PETG across and along the layers: data sheet of PETG HF, address and the lower values of the worst case in joint.py
DENSITY = dict(petg=1.27, tpu=1.22, steel=7.85, tube=1.6, plate=2.81)
LINE, WALLS, INFILL = .4, 4, .35    # print estimate: 4 lines of 0.4 mm around 35 % infill
SERVO_G, BEARING_G = 55., .7
TUBE_BORE = 4.              # rods are 6 x 4 mm carbon tube. The page means BORE, not this one
SCREWS_G = dict(finger=6., tip=2.2, fixed=5., palm=18.5)     # estimate from the counts in parts.csv
PALM_G = dict(pinion=8., axle=6., cable=15.)        # estimates: one roll pinion, the steel axle inside the web with its screw, plugs and cables
K_DRIVE = 50.               # N/mm per jaw between servo and finger tip, estimated in stiffness(). Not measured

# --- fits settled by coupons, see order.py. TRY and LIMITS follow YOUR NUMBERS by themselves: nothing is typed here
THREAD25 = 2.1              # hole for the thread of an M2.5. The page means THREAD3, not this one
TRY = dict(SEAT=(9., 9.1, 9.2), BORE=(6.1, 6.2, 6.3, 6.4), GEAR_PLAY=(.10, .15, .25), CAP_CLEAR=(0., .1, .2))     # sizes on the coupon plates, see tries()
LIMITS = dict(GEAR_PLAY=(.05, .35), SEAT=(9., 9.3), CAP_CLEAR=(0., .3), SLIDE=(.10, .20), THREAD3=(2.4, 2.6), BORE=(6., 6.5),
              ROD_HOLE=(6., 6.2), CASE_CLEAR=(.15, .35), HORN=(6.8, 7.2), E_PETG=E_RANGE)      # smallest and largest number the page allows. All can be exported

# --- bought screws: hexagon key or driver, by ISO 7380, 4762, 10642 and 4026. The M5 nuts are held from the front, step 6 of order.py:
# in the CAD, both hands, with the roll servos in place, long-nose pliers and a socket 12 mm wide on an 8 mm bar pass 1 to 2 degrees off straight, a bar of 11.6 mm or a nut
# driver of 11 mm 4 to 5 degrees. An open spanner, head 17.5 to 20 mm wide and 3.8 mm thick, fits through WINDOW at 26 to 30 degrees on the +z side and 18 to 22 on the other
KEYS = dict(set3="1.5 mm", button25="1.5 mm", button3="2 mm", flat3="2 mm", socket3="2.5 mm", flat5="3 mm", flat6="4 mm", tap2="Phillips PH0 or PH1, shaft at most 3 mm thick")
FACE_SCREWS = (131., 8.), (139., 12.)       # x and length of the countersunk M3 through face and heel
ENCODER = 4096, 2048        # counts of the servo in one turn, and the count its command "set middle" gives to the present position


def half(h):
    """Half width of the frame along y. The keeper adds 2 mm on the +y side."""
    return h.opening / 2. + h.root + REST + h.wall


def turn(h):
    """Servo angle over full travel, degrees."""
    return degrees(h.opening / 2. / R_PITCH)


def tries(name):
    """Sizes on the coupon plates, from small to large. The number in use is always one of them: it takes the place of the nearest."""
    now = globals()[name]
    near = min(TRY[name], key=lambda v: abs(v - now))
    return tuple(sorted(now if v == near else v for v in TRY[name]))


def rod_length(h):
    """148 mm broad, 138 mm slim: half a millimetre shorter than the hole."""
    return 2. * half(h) - 2.


def sleeve_y(h):
    """Ends of a sleeve along y. It stops at the ledge in the finger and reaches past the contact plane."""
    return h.root - LEDGE - SLEEVE, h.root - LEDGE


def palm_screws(h):
    """|y| and |z| of the four screws between palm and frame."""
    return half(h) - h.wall - FRAME_SCREW[0], FRAME_SCREW[1]


def rack_y(h, side):
    """Toothed bar along the finger's own +y, for the +y (1) and -y (-1) finger. The pinion is off centre."""
    mesh = side * AXIS_Y
    return mesh - h.opening / 2. - RACK_REACH, max(h.root, mesh + RACK_REACH)


def drive_loss(at=176., mu=MU_PRINT, length=SLEEVE):
    """Drive force over grip force at reach ``at``. The offset grip tips the finger on its rods, and the
    pair of side forces drags. Robonine's 16 mm of sleeve gives about 4 with the same friction."""
    drag = 2. * mu / length
    return (1. + drag * (at - ROD_X)) / (1. - drag * (ROD_X - sum(RACK) / 2.))


def drive_force(share):
    """Force of each rack at a share of the servo's stall torque, N."""
    return STALL * share * EFFICIENCY / (2. * RADIUS)


def grip_force(share, at=176., mu=MU_PRINT):
    return drive_force(share) / drive_loss(at, mu)


def lock_share(mu=MU_PRINT, at=176.):
    """Friction that holds the toe in its guide, per newton of grip. The spring is free with open fingers and
    stiffens when they squeeze: the front of the cartridge bears on the pocket at 163, its tail at 147."""
    front = (at - 147.) / 16.
    return mu * (2. * front - 1.)


def rod_moment(share, at=176., mu=MU_PRINT):
    """N mm on the more loaded rod of a finger. The load sits between the rods at |z| 20 and 9.5, nearer the inner one."""
    f = drive_force(share)
    return RODS[0] / sum(RODS) * ((at - ROD_X) * f / drive_loss(at, mu) + (ROD_X - sum(RACK) / 2.) * f)


def sleeve_stress(h, share):
    """MPa in the free part of a sleeve. Its end carries the couple that keeps the finger straight. The flat lies on the neutral line."""
    free = SLEEVE - (h.root - LEDGE)
    section = pi / 64. * (SLEEVE_D**4 - BORE**4) / (SLEEVE_D / 2.)
    return rod_moment(share) / SLEEVE * free / section


def stiffness(h, at=170.):
    """N/mm of one jaw from the servo to a contact at ``at``: rods in bending, then the finger as a beam that is thin beside the
    pocket. Sleeve play, gear teeth and the servo's own gears are left out, so the real jaw is softer. Contact on the heel is stiffer."""
    arm = at - ROD_X
    tube = pi / 64. * (ROD_D**4 - TUBE_BORE**4)
    rods = arm * rod_moment(1.) / grip_force(1., at) * rod_length(h) / (12. * E_TUBE * tube)
    deep = SKIN + FACE + BLADE_B + 2. * SLIDE
    back, wall = h.root - deep, deep - SKIN - FACE
    a, b = TOE_WIDTH * back, 2. * SIDE * wall
    mid = (a * back / 2. + b * (back + wall / 2.)) / (a + b)
    weak = TOE_WIDTH * back**3 / 12. + a * (mid - back / 2.)**2 + 2. * SIDE * wall**3 / 12. + b * (back + wall / 2. - mid)**2
    full = TOE_WIDTH * (h.root - SKIN)**3 / 12.
    beam = ((at - CAVITY)**3 - max(0., at - HEEL_END)**3) / (3. * E_PETG * weak) + (arm**3 - (at - CAVITY)**3) / (3. * E_PETG * full)
    return 1. / (rods + beam)


SHARED = {k: v for k, v in globals().items() if k.isupper() and k not in ("HANDS", "BROAD", "SLIM")}


def sha():
    """Identity of the parameters. CAD, manifest and model must carry the same one."""
    data = dict(shared=SHARED, hands={k: asdict(h) for k, h in HANDS.items()})
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def problems():
    """Design rules that need no CAD, as text. Numbers that the page does not allow come first, and alone: nothing else is worth reading then."""
    from . import spring
    out = [f"{k} = {globals()[k]:g} is outside the page's range, {a:g} to {b:g}: a mistake in the print or a typing error, not a fit. See step 2 of the page of order.py"
           for k, (a, b) in LIMITS.items() if not a - 1e-9 <= globals()[k] <= b + 1e-9]
    if out:
        return out
    if abs(R_PITCH - 1000. * RADIUS) > 1e-9:
        out.append("robot/rack.py uses another pinion radius")
    if not 3. <= spring.height() <= BLADE_B:
        out.append(f"the toe spring needs blades {spring.height():.1f} mm high, possible are 3 to {BLADE_B:.0f}")
    if spring.strain() > .02:
        out.append(f"toe blades strain {spring.strain():.3f}")
    if spring.bulge()[0] > .5 * SLIDE:
        out.append(f"the rails of the toe spring move {spring.bulge()[0]:.2f} mm apart and would jam in the pocket")
    if TOE_WIDTH / 2. - SIDE - SLIDE - SPINE - BLADE_L < NECK[1] + 1.:
        out.append("no room for the rails of the toe cartridge")
    for h in HANDS.values():
        if sleeve_stress(h, FORCE_SHARE) > .5 * BEND[1]:
            out.append(f"{h.name}: {sleeve_stress(h, FORCE_SHARE):.0f} MPa in a sleeve at {FORCE_SHARE:.0%} of stall")
        if half(h) > PALM_Y:
            out.append(f"{h.name}: the frame is wider than the palm")
        if turn(h) > 330.:
            out.append(f"{h.name}: {turn(h):.0f} degrees of servo turn")
        if h.heel < TOE_WIDTH:
            out.append(f"{h.name}: the heel cannot hold the cartridge")
        if h.root - SKIN - FACE - BLADE_B - 2 * SLIDE < 2.:
            out.append(f"{h.name}: thin back wall behind the cartridge")
    low, high, inner, outer = WRIST_Y
    if outer > PITCH_GEAR[0] or min(inner - high, low - LEAVES["wide"] / 2.) < .4:
        out.append("wrist: no room between the plates, the leaves and the pitch wheels")
    if abs(sum(RACE[1]) - ROLL_GEAR[0] - RACE[1][0] + RACE[0][2] / 2.) > 1e-9:
        out.append("wrist: the front bearing has to sit half in the roll wheel")
    return out
