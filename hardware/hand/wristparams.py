"""Numbers of the wrist behind the palm: A CONCEPT, NOT FOR PRINTING. wristcad.py draws it, cell.py calculates it. Millimetres, newtons, frame of params.py.

They stand apart from params.py on purpose: params.sha(), the numbers of the printing page and the list of sources in the manifest speak of the hands that are printed and
simulated. A change here moves none of them, and the manifest keeps sha() of this file and of wristcad.py beside the wrist.

One unit for both hands, behind the palm of today. It takes the place of the plain spindle and trunnion of the simulated robot and holds the seat of the force sensor. Two frames of
metal plates: the hub sits on the pitch wheels, the carriage holds the bearings of the axle and the fixed roll wheel. Two spring steel leaves tie the carriage to the hub. They are
stiff in every direction but x, so they carry bending, side force and twist, and a load cell beside them reads the push. Two pins stop the carriage after STOP mm, before the cell has
half of its rated load. Plates (x, z), blocks (x from, to, z from, to).
"""
import hashlib
import json

from . import params as P

WRIST_Y = 11., 14.2, 14.8, 18.      # |y|: carriage plates from, to, hub plates from, to. 3.2 mm sheet. The pitch wheels of the robot begin at 18
WRIST_X = -32., 12.5, 15.7, 40.5    # back of all plates, step of the carriage plate, start of the bearing housing, end of the carriage plate
LEAVES = dict(x=(-27.8175, 11.3175), t=.635, wide=21., z=(-14., 10.))    # middle of either leaf, thickness (.025 inch), width, free part between the clamps: hub on top, carriage below
STRIP = dict(x=4.3175, t=.635, wide=20., z=(-20., 0.))         # the soft link to the cell, from the same sheet: from its M3 screw up to its clamp on the carriage
SHEET = .0254               # mm by which this sheet may be thicker or thinner: +-.001 inch, the page named at LEAF_YIELD
BLOCKS = dict(front_low=(11.635, 19.5, -28., -14.), rear_low=(-27.5, -19.5, -28., -14.), front_top=(3., 11., 10., 24.), rear_top=(-27.5, -16.2, 10., 28.), link=(-1., 4., 0., 9.2))
LINK = 3.2, -2.4            # the block of the strip goes on below its clamp, for its screws, but there it stands back: front, lower end
CLAMP = 3.                  # steel strip that presses a leaf on its block
HOLD = dict(front_low=(5., (5.8, -18.65), (-5.8, -18.65)), rear_low=(5., (5.8, -18.65), (-5.8, -18.65)), front_top=(5., (5.8, 14.65), (-5.8, 14.65)),
            rear_top=(4., (6.5, 14.4), (-6.5, 14.4), (0., 20.)))         # what holds a leaf in its clamp: M4 or M5, then (y, z) of each. The last one at the back is the M5 of the cell
CELL = dict(long=55., square=12.65, holes=40., core=4.13, eye=(4.2, 3.45), x=-9.875, rated=196.1, most=235.4)      # Phidgets 3134, 20 kg, upright: its drawing and STEP file. x of its middle, N rated, N allowed
CELL_SCREW = 23.5           # M3 button head from behind through a washer and the adapter to the strip: an M3x25, shortened. Its head presses the washer on the back of the cell
WASHER = .5, 7.             # thickness and outside diameter. It has to lie on the cell and not on the adapter, else only one of the two threads is tight
ADAPTER = 5., .3            # M5 outside, M3 inside: length, and how deep it lies below the back of the cell
NUTS = 2.4, 1.8             # M3 behind the strip and thin M3 in front of it. Tightened against each other
STOPS = (0., -11.), (-22., -3.)     # x and z of the two pins across the unit
STOP_PIN, STOP = 6., .45    # their diameter, and their play in the holes of the carriage plates, to either side
LOCK = -27.6, 5.4           # an M4 on each side ties hub and carriage together, with a slotted shim between them: a hand without the sensor, or for transport
LOCK_SCREW = 6.             # its length, countersunk in the hub plate. A longer one reaches the rear leaf
BOARD = dict(size=(25.3, 23., 1.6), at=(-29., 34.), tall=10., plug=(10., 8., 5.), wire=3.)     # NAU7802 board: x, y, thickness; its back edge and underside; room above it, behind it for the
                            # STEMMA QT plug, and for the wires of the cell. Room above is a guess: the page gives 4.5 mm and says that a terminal block is soldered on
RACE = (12., 24., 6.), (17., 38.7)  # bearings 6901: bore, outside, width; back of the rear and of the front one. The front one sits half in the roll wheel
COLLAR = 26.2, 38.2, 22.    # shaft collar DIN 705 A 12 between them, from, to, diameter: it takes push and pull
WHEEL_SCREWS = 25., 5., 16.2        # four M3 from the front through the roll wheel into the plastic of the housing: length, |y|, |z|
PITCH_GEAR = 18., 25., 23.  # the 44-tooth pitch wheels of the simulated robot: |y| from, to, tip radius
SWING = 69.                 # around the pitch axis nothing stands between |y| 0 and 18 up to here: the yoke of the simulated robot, robot/package.py
E_STEEL, LEAF_YIELD = 205000., 800.  # MPa. Blue tempered 1095: 116 ksi, "not guaranteed", .025 +-.001 inch, oshcut.com/materialdetails/steel-1095-blue-spring-steel, read 26 December 2026. E assumed

NUMBERS = {k: v for k, v in globals().items() if k.isupper() and k != "P"}


def back():
    """x of the back of the cell."""
    return CELL["x"] - CELL["square"] / 2.


def free():
    """mm of the M3 screw between the adapter and the nut behind the strip, where it can bend."""
    return STRIP["x"] - STRIP["t"] / 2. - NUTS[0] - (back() + ADAPTER[1] + ADAPTER[0])


def sha():
    """Identity of these numbers and of the code that shapes the wrist."""
    from pathlib import Path
    code = Path(__file__).with_name("wristcad.py").read_bytes()
    return hashlib.sha256(json.dumps(NUMBERS, sort_keys=True, separators=(",", ":")).encode() + code).hexdigest()


def problems():
    """Rules that need no CAD, as text."""
    out, (low, high, inner, outer), (_, front) = [], WRIST_Y, RACE[1]
    if outer > PITCH_GEAR[0] or min(inner - high, low - LEAVES["wide"] / 2.) < .4:
        out.append("no room between the plates, the leaves and the pitch wheels")
    if abs(front + RACE[0][2] / 2. - P.ROLL_GEAR[0]) > 1e-9:
        out.append("the front bearing has to sit half in the roll wheel")
    at = [b[k] for b, k in ((BLOCKS["rear_low"], 0), (BLOCKS["rear_top"], 0), (BLOCKS["front_low"], 0), (BLOCKS["front_top"], 1))]
    if max(abs(a - b) for a, b in zip(at, (LEAVES["x"][0] + LEAVES["t"] / 2., LEAVES["x"][0] + LEAVES["t"] / 2., LEAVES["x"][1] + LEAVES["t"] / 2., LEAVES["x"][1] - LEAVES["t"] / 2.))) > 1e-9:
        out.append("a leaf does not lie on its blocks")
    if abs(STRIP["x"] - STRIP["t"] / 2. - BLOCKS["link"][1]) > 1e-9 or STRIP["z"][1] != BLOCKS["link"][2]:
        out.append("the strip does not lie on its block")
    tip = back() - WASHER[0] + CELL_SCREW
    if not 0. <= tip - (STRIP["x"] + STRIP["t"] / 2. + NUTS[1]) <= 1.:
        out.append("the M3 screw of the cell is too short or too long for its thin nut")
    return out
