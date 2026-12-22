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
"""
from dataclasses import asdict, dataclass
import hashlib
import json
from math import degrees, pi, tan

from robot.rack import EFFICIENCY, RADIUS, RATED, STALL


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
R_PITCH, R_TIP, R_ROOT = 10., 11., 8.75
GEAR_PLAY = .15             # total lost motion cut into both flanks, mm; the gear coupon tries three values
AXIS_Y = -9.                # the servo hangs off centre so that it fits between the two roll drives
RACK_REACH = 5.             # rack beyond the mesh point at full travel, contact length and one half tooth
RACK_BACK = 17.             # rack back plane from the pinion axis (z)
BEARING = (7., 3., 3.)      # 683ZZ: outer, bore, width. Two of them back the racks up
FORCE_SHARE = .6            # share of stall torque the driver may ask for (bimanual-fold decision 031)

# --- positions along x
PLATE = (94.5, 100.5)       # back plate
SERVO_FACE = 95.5           # front of the servo case; its raised patch reaches 1.1 further
SERVO_BACK = 60.9
GEAR = (98.7, 100.9, 106.)  # hub from, teeth from, teeth to
RACK = (101.5, 106.)
LEG = (106.2, 111.)         # finger leg the rack screws to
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
ROD_D, BORE = 6., 6.2       # rod and sleeve bore; the coupon tries 6.0 to 6.3
SLEEVE_D, SLEEVE = 9., 40.  # outside diameter and length of a sleeve
CLEAR = .4                  # sleeve of one finger inside the hole of the other, per side
HORN = (7., 3.2, 23.)       # servo horn: bolt circle radius, hole, opening in the plate (the 22 mm gear must pass)

# --- finger faces
SKIN = 1.                   # replaceable face on the heel
FACE = 2.                   # printed plate under it
TOE_WIDTH = 64.
TOE_THICK = 4.              # cap, core, cap
CAP_T = 1.
SIDE = 2.4                  # side wall of the cartridge pocket
SLIDE = .15                 # sliding clearance of the cartridge, per side

# --- sprung toe. Stiffness and travel were agreed with package 3, the blade length follows from them.
K_TIP = 1.4                 # N/mm per finger
GIVE = 3.                   # mm the toe can be pushed back
OUT = .3                    # mm it can be pulled forward before the hook stops it
BLADE_T = .8                # two 0.4 mm lines
BLADE_B = 6.                # along y
BLADES = 4                  # two on each side of the spine, all bending alike
MU_PRINT = .25              # assumed: printed PETG on steel and on itself, dry. Not measured

# --- materials. PETG and TPU from the data sheets quoted in bimanual-fold hardware/gripper/cad/params.py
E_PETG = 1500.              # MPa, printed, in plane
DENSITY = dict(petg=1.27, tpu=1.22, steel=7.85, tube=1.6)
LINE, WALLS, INFILL = .4, 4, .35    # print estimate: 4 lines of 0.4 mm around 35 % infill
SERVO_G, BEARING_G = 55., .7
TUBE_BORE = 4.              # rods are 6 x 4 mm carbon tube
SCREWS_G = dict(finger=6., tip=2.4, fixed=4.)        # estimate from the counts in parts.csv
PRINT_CLEAR = .2


def half(h):
    """Half width of the hand along y."""
    return h.opening / 2. + h.root + h.wall


def turn(h):
    """Servo angle over full travel, degrees."""
    return degrees(h.opening / 2. / R_PITCH)


def blade():
    """Free length of one blade: k = n E b t^3 / L^3 for guided blades side by side."""
    return (BLADES * E_PETG * BLADE_B * BLADE_T**3 / K_TIP)**(1. / 3.)


def strain():
    """Largest bending strain at full give."""
    return 3. * BLADE_T * GIVE / blade()**2


def rod_length(h):
    return 2. * half(h) - 1.5


def sleeve_y(h):
    """Ends of a sleeve along y. It is flush with the outside of the finger and reaches past the contact plane."""
    return h.root - SLEEVE, h.root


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


SHARED = {k: v for k, v in globals().items() if k.isupper() and k not in ("HANDS", "BROAD", "SLIM")}


def sha():
    """Identity of the parameters. CAD, manifest and model must carry the same one."""
    data = dict(shared=SHARED, hands={k: asdict(h) for k, h in HANDS.items()})
    return hashlib.sha256(json.dumps(data, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def problems():
    """Design rules that need no CAD, as text."""
    out = []
    if abs(R_PITCH - 1000. * RADIUS) > 1e-9:
        out.append("robot/rack.py uses another pinion radius")
    if strain() > .02:
        out.append(f"toe blades strain {strain():.3f}")
    if TOE_WIDTH / 2. - SIDE - SLIDE - 2.5 - blade() < 2.5:
        out.append("no room for the spine of the toe cartridge")
    for h in HANDS.values():
        if turn(h) > 330.:
            out.append(f"{h.name}: {turn(h):.0f} degrees of servo turn")
        if h.heel < TOE_WIDTH:
            out.append(f"{h.name}: the heel cannot hold the cartridge")
        if h.root - SKIN - FACE - BLADE_B - 2 * SLIDE < 2.:
            out.append(f"{h.name}: thin back wall behind the cartridge")
    return out
