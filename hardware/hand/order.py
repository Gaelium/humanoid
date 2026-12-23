"""What to print first, how to read the coupons, and how to put a hand together. No arm is needed for any of it.

  python -m hardware.hand.order              the printing order, one page
  python -m hardware.hand.order --assembly   the one order in which the parts go together
  python -m hardware.hand.order --write DIR  both into DIR/PRINTING_ORDER.txt, as export.py does. For a page with the paths of another checkout

Numbers that the CAD knows come from params.py, never typed here. Nothing on these pages has been tried on a real part.
"""
import argparse
from math import hypot
from pathlib import Path

from . import params as P

PROJECT = Path(__file__).resolve().parents[2]
CAD_PYTHON = "/home/cap/Desktop/robotics/humanoid/.local/cad/bin/python"
PRINTS = "/home/cap/Desktop/robotics/claude/work/print/hand"
SETTINGS = dict(printer="Bambu Lab X1, 0.4 mm hardened nozzle", layer_mm=.2, walls=P.WALLS, infill=P.INFILL, infill_pattern="gyroid",
                petg="Bambu PETG HF on the textured plate, dried", tpu="Bambu TPU 95A HF from the outside spool, solid (100 % infill)",
                supports="only where a part says supports: from the build plate only", brim="only where a part gives brim_mm")
SUPPORTS = {"frame", "coupon_frame"}        # the seat of the servo starts 1 mm above the bed
BRIM = 5.
BRIMS = {"toe", "cap", "sleeve", "coupon_toe", *(f"coupon_cap{i}" for i in (1, 2, 3)), *(f"coupon_sleeve{i}" for i in (1, 2, 3, 4))}

PAGE = """PRINTING ORDER FOR THE HAND (simulated home robot, not the AM-ARM200). Nothing here has been printed yet.
Project folder  {project}
Print folder    {prints}
                plates_256x256 holds one STL per plate and beside it a picture (PNG) with the name of every piece.
CAD Python      {python}
Tools: caliper, kitchen scales, sharp knife, hexagon keys {keys} mm, small Phillips screwdriver. You need no arm and no power.

SETTINGS (Bambu Studio)
  Start from "0.20mm Standard", 0.4 mm nozzle. Change: wall loops {walls}, sparse infill {infill:.0%} gyroid. Scale 100 %.
  Each plate is one STL. Right-click it, Split, To objects. Find each piece on the picture of the plate. Then per piece:
    red on the picture:    supports ON, "on build plate only": frame and coupon_frame, and nothing else
    orange on the picture: brim {brim:.0f} mm: toe, cap, sleeve and their coupons. They stand on a few square millimetres. Cut it off with the knife.
  PETG (Bambu PETG HF): textured plate, dry spool. TPU 95A HF: outside spool, not the AMS; infill 100 %.

1. PRINT coupons_petg, THEN coupons_tpu. Let the plate cool before you lift the parts. How to tell the pieces apart:
     dots (seats, gears, racks, springs) and notches (sleeves in the end, caps in the long edge) count the sizes from small to large.
     Caps 1, 2, 3 are also {caps} mm long. {springs}. The spring for the hand has none.
   First measure the base of coupon_mesh with the caliper: 44.0 x {mesh:.1f} mm. More than 0.15 mm off: correct the
   slicer's filament shrinkage or flow and print again. No fit below means anything before that.

2. TRY. Type the number into hardware/hand/params.py in the project folder. The printed parts use the value in brackets now.
   What                          Good                                   Number         Too tight / too loose
{rows}
   These need bought parts (parts.csv):
{bought}
   Then the rack in coupon_frame: servo in its seat with coupon_pinion on its horn, bearing on its post (M3x10), rack 2 on the two
   ledges with its teeth in the gear. It slides between bearing and gear without force; the CAD leaves {gap:g} mm to the bearing.
   It jams: print the frame coupon again after correcting the flow, before any whole frame.
   All good at the bracket values: change nothing and go to 4.

   A SPRING READING OUTSIDE THE RANGE. Print the spring once more before you believe it.
   Lighter: damp spool, or a gap between the two lines of a blade. Measure the blades: {thick}. Dry the spool.
     Still lighter: type E_PETG = {low:.0f}. The toe is then softer than planned, but it works.
   Heavier: you pressed onto the stop (the reading jumps at {give:g} mm), or the blades are too thick: .05 mm more gives about {more:.0%} more
     grams. Correct the flow. Still heavier: type E_PETG = {high:.0f}. The toe then pushes back harder than its {force:.1f} N, by the same share.
   Any other number outside these limits is a mistake in the print, not a fit. Stop and ask. The export was tried with both ends of each:
     {limits}

3. NEW FILES after a change (about {minutes} minutes). Copy both lines:
   cd {project}
   taskset -c 18,22,26,30 nice -n 15 {python} -B -m hardware.hand.export --out {prints} --bed 256 256 --corner 18 28 --front 15
   Print only the coupon you changed again, then go on.

4. PRINT ONE HAND FIRST: slim_petg_1, slim_petg_2, slim_tpu_1. Put it together as the next page says.
   It is good when the fingers slide over the whole {opening:.0f} mm by hand without a tight spot, both toes spring back, and both
   tips are level within 0.5 mm. Only then print the broad plates.

STOP and ask if a part cracks at a screw, if sleeves move in their seats after gluing, or if a rod cannot be pulled out again.
"""

ASSEMBLY = """ASSEMBLY, the only order that works: the rods cover the screws of the palm, the bearings and the servo.
The servos stay unplugged from power until step 13. Turn the gear by hand. Hold back on plastic threads.
Tools besides those above: fine saw (24 teeth to the inch or finer), sandpaper, tape, dust mask (FFP2), thin gloves, instant glue.
Keys: {keylist}. The nuts are held by their slots.
The two fingers are the same part. Their racks are not: the LONG one (rack_l: {long}) goes on the finger on the side of the
keeper plate, the SHORT one (rack_r: {short}) on the other. The spring is the piece called cartridge.

 1. Tubes. Four 6 mm carbon tubes, {broad:.0f} mm long for the broad hand, {slim:.0f} mm for the slim one. Dust mask and gloves on. Tape round the cut, saw
    slowly and wet, 1 mm too long, sand to length and round the ends. Wipe the dust up wet, don't blow it away. Try each in a sleeve.
 2. Roll servos, only for a hand on a wrist. From the front into the palm, each with its three own 2x6 screws from the back, ALL before its roll
    pinion goes on: the pinion then covers {hidden} of the three. For a trial without a wrist leave out both servos and step 3.
 3. Axle, only for a hand on a wrist. M5x12 countersunk through the middle of the palm from the front into the end of the 12 mm axle, about {torque:g} Nm.
    Do it now: jaw servo and gear cover it from step 7 on. First scrape the printed seat flat, so that the axle stands square.
    The plastic creeps: leave it for a day and tighten once more before step 7. By calculation this joint does not survive a fall of the hand on a
    table edge. After a fall take the hand apart and look at this seat for cracks.
 4. Gear. Turn four M3x4 set screws through the horn of the jaw servo from behind until 1.5 mm stand out. Press the gear on, hub first.
    Put horn and gear on the servo and clamp both with one M3x8 button head through the middle of the gear.
 5. Bearings. One 683ZZ on each post of the frame, M3x10 low button head. It must still spin.
 6. Jaw servo. From behind through the {hole:.0f} mm opening of the frame, gear first. Three of the servo's own 2x6 screws from the front.
 7. Cables and palm. Plug the bus cable into the back of the jaw servo and the next ones into the roll servos: no plug can be reached later. Behind the
    plug of the jaw servo the wires have {wires:.0f} mm to turn: lead them out sideways, past the servo. Four M3 nuts into the outside slots of the palm,
    frame against it, no wire between them, four M3x12 socket screws from the front.
 8. Each finger. A drop of glue in both seats, never on a rod; push the sleeves in to the ledge, flats up or down.
    Spring into the pocket, face on top: M3x{near:.0f} countersunk in the two holes near the frame, M3x{far:.0f} in the two others. On the slim
    hand the M3x{far:.0f} stand out {proud:.0f} mm. Rack behind the leg with two M2.5x8 low button heads: long and short, see above. Stick the soft skin on.
 9. Timing. Turn the gear until its two dots point to the two bearings. FIRST the finger with the LONG rack, on the keeper side of the frame, straight
    in from the front, {half:.0f} mm from the middle, so that the dot on its rack meets a dot of the gear. THEN the other finger, the same way: {mark:.0f} mm
    between the faces. In the other order the long rack runs into the finger that is already in.
    They go in anywhere from {first:.0f} to {last:.0f} mm open, but only at {mark:.0f} mm do the dots meet.
10. Rods. The four tubes from the open side. No glue. Keeper over the open ends, two M3x6 button heads.
11. Toes. An M3 nut into each slot of the spring, toe on with two M3x8 low button heads, then slide the cap on from the side.
12. Slide the hand open and shut by hand. No tight spot, {opening:.0f} mm at the widest.
13. Middle of the servo, the only step with power, by the owner alone and before the hand is ever driven. The jaws need {turn:.0f} degrees, and the count
    of the servo must not jump from 4095 to 0 on the way. Open the hand by hand to {middle:.1f} mm between the faces. With the servo maker's program write 128 to
    address 40 ("torque switch"): the present position becomes {centre}. Torque stays off. Slide the hand by hand: the count must run
    from about {least:.0f} to {most:.0f} without a jump.

To open it: caps, keeper, pull the rods, take the fingers out. Then every other screw is free.
"""


def table():
    """The rows of step 2: with nothing but the coupons, and with bought parts."""
    size = lambda name: ", ".join(f"{v:g}" for v in P.TRY[name])
    grams = {n: [P.spring_grams(t, e) for e in (*P.E_RANGE, None)] for n, t in P.SPRING_COUPONS.items()}
    (a, b, now), (c, d, other) = grams.values()
    span = lambda name, sign: f"{P.LIMITS[name][sign]:g}"
    rows = [
        ("gear n + rack n on the mesh", "smallest n that rolls without force", "GEAR_PLAY", f"all bind: trim the first layer with a knife, then {span('GEAR_PLAY', 1)}"),
        ("  coupon, n = 1, 2, 3 dots", f"= {size('GEAR_PLAY')}", f"[{P.GEAR_PLAY:g}]", f"  1 rattles: {span('GEAR_PLAY', 0)}"),
        ("sleeve in the seats, dots", "goes in by hand and stays", "SEAT", f"0.1 more, up to {span('SEAT', 1)} / 0.1 less,"),
        (f"  = {size('SEAT')}", "(glue holds it later)", f"[{P.SEAT:g}]", f"  but {span('SEAT', 0)} at least: the glue fills a loose one"),
        ("caps 1, 2, 3 on coupon_toe", "slides on by hand, bead clicks in", "CAP_CLEAR", f"{span('CAP_CLEAR', 1)} / keep 0 and glue it"),
        (f"  = {size('CAP_CLEAR')}", "", f"[{P.CAP_CLEAR:g}]", ""),
        ("pocket + face + a spring", f"moves {P.GIVE:g} mm and comes back, no tilt", "SLIDE", f"{span('SLIDE', 1)} / {span('SLIDE', 0)}"),
        ("", "", f"[{P.SLIDE:g}]", ""),
        ("M3 screw in the pocket", "bites and holds, plastic stays whole", "THREAD3", f"{span('THREAD3', 1)} / {span('THREAD3', 0)}"),
        ("", "", f"[{P.THREAD3:g}]", ""),
        ("spring 07 upright on scales,", f"{a:.0f} to {b:.0f} g", "E_PETG", f"{P.E_PETG:.0f} x your grams / {now:.0f}"),
        (f"  pressed {P.GIVE:g} mm, just short", f"spring 09: {c:.0f} to {d:.0f} g", f"[{P.E_PETG:.0f}]", f"  (same rule with {other:.0f} for spring 09)"),
        ("  of its stop", "", "", "  outside the range: see below")]
    bought = [
        ("sleeve n on the 6 mm tube,", "runs free, does not rattle", "BORE", "next larger / next smaller"),
        (f"  = {size('BORE')}", "", f"[{P.BORE:g}]", f"  from {span('BORE', 0)} to {span('BORE', 1)}"),
        ("tube in coupon_frame", "pushes through and out by hand", "ROD_HOLE", f"{span('ROD_HOLE', 1)} / {span('ROD_HOLE', 0)}"),
        ("", "", f"[{P.ROD_HOLE:g}]", ""),
        ("servo in coupon_frame", "drops in, its screws bite", "CASE_CLEAR", f"{span('CASE_CLEAR', 1)} / {span('CASE_CLEAR', 0)}"),
        ("", "", f"[{P.CASE_CLEAR:g}]", ""),
        ("coupon_pinion (the real gear)", "horn with four M3x4 goes on flat", "HORN", "half the distance between two opposite holes of the horn,"),
        ("  on the servo horn", "", f"[{P.HORN:g}]", f"  {span('HORN', 0)} to {span('HORN', 1)}")]
    show = lambda part: "\n".join(f"   {w:30}{g:39}{n:15}{t}".rstrip() for w, g, n, t in part)
    return show(rows), show(bought)


def keys():
    return ", ".join(sorted({k.split()[0] for k in P.KEYS.values() if k.endswith("mm")}, key=float))


def text(out=None):
    rows, bought = table()
    thick = " and ".join(f"{t:.2f} mm ({n[-2:]})" for n, t in P.SPRING_COUPONS.items())
    springs = ", ".join(f"spring {n[-2:]} has {('one dot', 'two dots')[i]}" for i, n in enumerate(P.SPRING_COUPONS))
    return PAGE.format(project=PROJECT, prints=Path(out).resolve() if out else PRINTS, python=CAD_PYTHON, keys=keys(), walls=P.WALLS, infill=P.INFILL, brim=BRIM,
                       caps=", ".join(f"{20 - 2 * i}" for i in range(1, 1 + len(P.TRY["CAP_CLEAR"]))), springs=springs[0].upper() + springs[1:],
                       mesh=P.RACK_BACK + P.BEARING_GAP + 17., rows=rows, bought=bought, gap=P.BEARING_GAP, thick=thick, low=P.E_RANGE[0], high=P.E_RANGE[1],
                       give=P.GIVE, more=(1. + .05 / min(P.SPRING_COUPONS.values()))**3 - 1., force=P.K_TIP * P.GIVE, minutes=MINUTES, opening=P.BROAD.opening,
                       limits=",  ".join(f"{k} {a:g} to {b:g}" for k, (a, b) in P.LIMITS.items() if k != "E_PETG"))


MINUTES = 4


def assembly():
    from .wrist import TORQUE
    mark, side = P.MARK * P.PITCH, 1 if P.FIRST == "l" else -1
    long = {n: P.rack_y(h, side)[1] - P.rack_y(h, side)[0] for n, h in P.HANDS.items()}
    short = {n: P.rack_y(h, -side)[1] - P.rack_y(h, -side)[0] for n, h in P.HANDS.items()}
    if side != 1 or any(long[n] <= short[n] for n in long):
        raise ValueError("The page says that the first finger sits on the keeper side and has the long rack")
    names = dict(set3="M3 set screw", button25="M2.5 button head", button3="M3 button head", flat3="M3 countersunk", socket3="M3 socket head", flat5="M5 countersunk",
                 tap2="the servo's own 2x6")
    lengths = lambda x: ", ".join(f"{x[n]:.1f} mm {n}" for n in ("slim", "broad"))
    (_, near), (_, far) = P.FACE_SCREWS
    turn = P.turn(P.BROAD)
    counts, centre = P.ENCODER
    return ASSEMBLY.format(keylist=", ".join(f"{names[k]} {v}" for k, v in P.KEYS.items()), long=lengths(long), short=lengths(short), broad=P.rod_length(P.BROAD),
                           slim=P.rod_length(P.SLIM), hidden={1: "one", 2: "two", 3: "all"}[sum(hypot(*h) < P.ROLL_TIP[1] for h in P.SERVO_HOLES)], torque=TORQUE,
                           hole=P.HORN_HOLE, wires=P.SERVO_REAR - PLUG - P.AXLE[2], near=near, far=far, proud=P.SKIN + .1 + far - P.SLIM.root, half=mark, mark=2. * mark,
                           first=P.INSERT[0], last=P.INSERT[1], opening=P.BROAD.opening, turn=turn, middle=P.BROAD.opening / 2., centre=centre,
                           least=centre - turn / 720. * counts, most=centre + turn / 720. * counts)


PLUG = 6.       # mm that a bus plug stands out of the servo, see PLUG_ROOM


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.order", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--assembly", action="store_true")
    ap.add_argument("--write", type=Path, metavar="DIR")
    a = ap.parse_args()
    if a.write:
        (a.write / "PRINTING_ORDER.txt").write_text(text(a.write) + "\n" + assembly())
    else:
        print(assembly() if a.assembly else text())


if __name__ == "__main__":
    main()
