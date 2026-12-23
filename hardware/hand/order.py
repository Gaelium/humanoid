"""What to print first, how to read the coupons, and how to put a hand together. No arm is needed for any of it.

  python -m hardware.hand.order              the printing order, one page
  python -m hardware.hand.order --assembly   the one order in which the parts go together
  python -m hardware.hand.order --write DIR  both into DIR/PRINTING_ORDER.txt, as export.py does

Numbers that the CAD knows come from params.py, never typed here. Nothing on these pages has been tried on a real part.
The bus numbers and register addresses are from the maker's documents, read on 23 December 2026: the wiki page of the ST3215 (new servos have the number 1,
set it with one servo on the cable), its register map V3.7 (address 5 number, 31 position correction, 40 torque switch, 55 lock) and the program change_id.py
in STServo_Python.zip.
"""
import argparse
from itertools import zip_longest
from math import hypot
from pathlib import Path
import re

TYPED = "GEAR_PLAY", "SEAT", "CAP_CLEAR", "SLIDE", "THREAD3", "BORE", "ROD_HOLE", "CASE_CLEAR", "HORN", "E_PETG"         # the numbers the owner may type


def slips(text):
    """What is wrong with the typed numbers in the text of params.py, in sentences. This reads the text and not the module: with a comma Python
    makes two numbers of one, and it doesn't open a file with an empty field at all."""
    lines, out = text.splitlines(), []
    for name in TYPED:
        found = [(i, re.sub(r"^\w+\s*=|#.*", "", line).strip()) for i, line in enumerate(lines, 1) if re.match(rf"{name}\s*=", line)]
        if len(found) != 1:
            out.append(f'{len(found)} lines begin with "{name} =". There must be one: change the number in its old line, and don\'t add or delete a line.')
            continue
        (line, value), = found
        if not re.fullmatch(r"\d+\.?\d*|\.\d+", value):
            out.append(f"Line {line}: {name} has no number. Type one between = and #." if not value else
                       f"Line {line}: {name} = {value} is not one number. Write it with a point and without a comma, 6.3 and not 6,3, 1350 and not 1,350, and nothing else before the #.")
    if not out:
        try:
            compile(text, "params.py", "exec")
        except SyntaxError as error:
            out.append(f"Line {error.lineno} can't be read. Undo what was changed there: only the {len(TYPED)} numbers of the page may change.")
    return out


SLIPS = slips(Path(__file__).with_name("params.py").read_text())
if SLIPS:
    raise SystemExit("\n".join(["hardware/hand/params.py can't be used as it is. Nothing was written.", *SLIPS]))

from . import params as P, spring           # after the check, so export.py imports this module before all others of the hand

PROJECT = Path("/home/cap/Desktop/robotics/claude/work/integration")       # the checkout that the owner works in, whichever one wrote the page
CAD_PYTHON = "/home/cap/Desktop/robotics/humanoid/.local/cad/bin/python"
PRINTS = "/home/cap/Desktop/robotics/claude/work/print/hand"
SETTINGS = dict(printer="Bambu Lab X1, 0.4 mm hardened nozzle", layer_mm=.2, walls=P.WALLS, infill=P.INFILL, infill_pattern="gyroid",
                petg="Bambu PETG HF on the textured plate, dried", tpu="Bambu TPU 95A HF from the outside spool, solid (100 % infill)",
                supports="only where a part says supports: from the build plate only", brim="only where a part gives brim_mm")
SUPPORTS = {"frame", "coupon_frame"}        # the seat of the servo starts 1 mm above the bed
BRIM = 5.
BRIMS = {"toe", "cap", "sleeve", "coupon_toe", *(f"coupon_cap{i}" for i in (1, 2, 3)), *(f"coupon_sleeve{i}" for i in (1, 2, 3, 4))}
TIMES = dict(petg_hours=2.5, tpu_minutes=20, hand_hours=8.5)       # Bambu Studio 2.9.2.65 on the X1's 0.4 mm profile, PETG Basic, without supports: 2 h 30, 21 min,
                                            # and 5 h 44, 1 h 43 and 1 h 03 for the slim hand. PETG HF is 4 to 11 % faster
AGAIN = "Coupons to print again:"           # export.py ends with it, and the page sends the owner there
RESERVE = .05                               # reading error that the gram table still takes at both ends of P.E_RANGE

PAGE = """PRINTING ORDER FOR THE HAND (simulated home robot, not the AM-ARM200). Nothing here has been printed yet.

THE FIRST EVENING IN SHORT. This is enough to start. Read further down only where a line sends you.
  SLICE    "0.20mm Standard", {walls} wall loops, infill {infill:.0%} gyroid for PETG and 100% for TPU. Split the plate to objects. Supports and brims: see SETTINGS.
  PRINT    coupons_petg (about {petg_hours:g} hours), in the type of PETG that the hand will be made of. Then coupons_tpu, from the outside spool (about {tpu_minutes} minutes).
  MEASURE  the base of coupon_mesh with the caliper: 44.0 x {mesh:.1f} mm. More than 0.15 mm off: STOP, correct shrinkage or flow in the slicer, print again.
  TRY      gears and racks, sleeves in the seats, caps, spring and screws in the pocket: upper half of the table in step 2. Write down what fits.
  WEIGH    the spring ALONE on the scales, set them to ZERO, only THEN lay the ruler on. Press until the foil is held: {fine_low} to {fine_high} g is good. Picture in step 2.
  TYPE     nothing if all sizes are the ones in brackets. Otherwise all new numbers first, then step 3 once. Its last line names the coupons to print again.
  STOP     here for the evening. The lower half of the table needs tube, bearing, servo and horn. Print no hand before every coupon is good, then ONE: step 4.
  ASK      if a number lies outside its limits, if a second print is still not good, or if a part cracks.

Project folder  {project}
Print folder    {prints}
                plates_256x256 holds one STL per plate and beside it a picture (PNG) with the name of every piece. coupons holds each one alone.
CAD Python      {python}
Tools: caliper, kitchen scales, a short light ruler, kitchen foil, sharp knife, hexagon keys {keys} mm, small Phillips screwdriver with a shaft of at most {shaft:g} mm,
and for coupon_pocket the countersunk M3x8 and M3x12 of the parts list (hardware/hand/parts.csv). You need no arm and no power.

SETTINGS (Bambu Studio)
  Start from "0.20mm Standard", 0.4 mm nozzle, and leave its line widths. Change: wall loops {walls}, sparse infill {infill:.0%} gyroid. Scale 100 %.
  Each plate is one STL. Right-click it, Split, To objects. Find each piece on the picture of the plate. Then per piece:
    red on the picture:    supports ON, "on build plate only": frame and coupon_frame, and nothing else
    orange on the picture: brim {brim:.0f} mm: toe, cap, sleeve and their coupons. They stand on a few square millimetres. Cut it off with the knife.
  The slicer warns of a "floating cantilever". At frame and coupon_frame it is right and the supports answer it. At a sleeve coupon (coupon_sleeve2, say) leave
  supports OFF all the same: they would fill the bore that you want to try.
  PETG: textured plate, dry spool. The parts list means Bambu PETG Basic, because PETG HF was out of stock. Either should do, but print the coupons and the hand
  from the same type of spool, and choose that type in the slicer. Another type later: begin with the coupons again.
  TPU 95A HF: outside spool, not the AMS; infill 100 %.
  Look at the spring in the sliced preview: each thin blade is two lines side by side, without a gap and without a third one.

1. PRINT coupons_petg, THEN coupons_tpu. Let the plate cool before you lift the parts. How to tell the pieces apart:
     dots (seats, gears, racks) and notches (sleeves in the end, caps in the long edge) count the sizes from small to large.
     Caps 1, 2, 3 are also {caps} mm long. coupon_spring is the spring of the hand itself: a good one can go in.
   First measure the base of coupon_mesh, as above. No fit below means anything before that is right.

2. TRY. The printed parts use the value in brackets now. If another one fits, open hardware/hand/params.py in the project folder, search for the name of
   the number and change only what stands between = and #. Write a point and no comma: 6.3 or 1350.
   What                          Good                                   Number         Too tight / too loose
{rows}
   These need bought parts (parts.csv):
{bought}
   Then the rack in coupon_frame: servo in its seat with coupon_pinion on its horn, bearing on its post (M3x10), rack {rack} on the two
   ledges with its teeth in the gear. It slides between bearing and gear without force; the CAD leaves {gap:g} mm to the bearing.
   It jams: print the frame coupon again after correcting the flow, before any whole frame.
   All good at the bracket values: change nothing and go to 4.
   A number outside these limits is a mistake in the print or in typing, not a fit, and the export refuses it. Stop and ask. It was tried with both ends of each:
     {limits}

   THE SPRING ON KITCHEN SCALES. Keep to A, B, C, D and press it one way only, or the grams mean nothing:

                       one finger, on the middle of the ruler, straight down
                                            |
         ruler        =============================================      laid on AFTER the scales are at zero
         toe end      #############################################      (the end with the two square slots)
         rail         ##                                         ##      rail
                      ##                    #                    ##
         blades       ##--------------------#--------------------##      four thin ones
                      ##--------------------#--------------------##
         foil here ->                       #                       <- and here: a gap of {give:g} mm under each rail
         base         #############################################      (the end with the two round holes)
         scales    ===================================================   set to zero with the spring ALONE on them

     A. Stand the spring ALONE on the scales, on its base. Now set the scales to ZERO.
     B. ONLY THEN lay the ruler on top. The scales show its weight. LEAVE IT IN THE READING AND DON'T ZERO AGAIN: the ruler presses the spring as your finger
        does. The usual way, everything on the scales and then zero, makes every reading too low and the toe too stiff.
        Look before you press: the scales show the weight of the ruler, NOT 0. If they show 0 or have switched themselves off, take the ruler off and begin at A.
     C. Put a strip of kitchen foil into one gap. Press slowly, pull the foil lightly, and read the scales at the moment it is held. The rail then just touches
        the base, and the spring is pressed in by {give:g} mm. Pressing on after that loads the scales and not the spring.
        Paper instead of foil is {sheet:g} mm thick and stops you too early: add {paper:.0%} to the reading.
     D. Three times on each side, middle reading: these are your grams. Sides more than 10 % apart: you press off the middle.

{grams}
     Still outside {fine_low} to {fine_high} g after that: stop and ask. Don't correct the flow for the spring alone: measure coupon_mesh again, all other fits hang on it.

3. NEW FILES after a change (about {minutes} minutes). Type all numbers first, then run it once. Copy both lines:
   cd {project}
   taskset -c 18,22,26,30 nice -n 15 {python} -B -m hardware.hand.export --out {prints} --bed 256 256 --corner 18 28 --front 15
   A slip in typing ends in a sentence that names the line, and then nothing is written. Otherwise the last line begins with "{again}"
   Write its names down, because a second run doesn't repeat them, and print these coupons first, alone, from {prints}/coupons.
   Try them again. The number that you typed is on one of them, so nothing goes into a real part untried. "none" means that you have tried that size already.
   The export also writes this page anew. Open it again: brackets, dots and grams then belong to the new files.

4. PRINT ONE HAND FIRST: slim_petg_1, slim_petg_2, slim_tpu_1 (about {hand_hours:g} hours together). Put it together as the next page says.
   It is good when the fingers slide over the whole {opening:.0f} mm by hand without a tight spot, both toes spring back, and both
   tips are level within 0.5 mm. Only then print the broad plates.

STOP and ask if a part cracks at a screw, if sleeves move in their seats after gluing, or if a rod cannot be pulled out again.
"""

GRAMS = dict(under=("too soft for PETG: a gap between the two lines of a\nblade, damp spool, thin blades",
                    "dry the spool and print it once more. Blades thinner than {thin:.2f} mm:\ncorrect the flow"),
             soft=("plastic softer than the number in brackets",
                   "type E_PETG = {now:.0f} x your grams / {middle}, but at least {least:.0f}. Then step 3, and\nprint coupon_spring again: it must now read {low} to {high} g"),
             good=("the toe pushes back with {force:.1f} N, within 10 %", "nothing"),
             stiff=("plastic stiffer than the number in brackets",
                    "type E_PETG = {now:.0f} x your grams / {middle}, but at most {most:.0f}. Then step 3, and\nprint coupon_spring again: it must now read {low} to {high} g"),
             over=("you pressed past the stop or on one end, or the blades\nare too thick: .05 mm more give {more:.0%}",
                   "press again as above. Blades thicker than {thick:.2f} mm: correct the flow and\nprint it once more"))

ASSEMBLY = """ASSEMBLY, the only order that works: the rods cover the screws of the palm, the bearings and the servo.
Servos get power only in steps 4, 10 and 15, by the owner alone. Everywhere else they are unplugged from it. Turn the gear by hand. Hold back on plastic threads.
Tools besides those above: fine saw (24 teeth to the inch or finer), sandpaper, tape, dust mask (FFP2), thin gloves, instant glue, a USB board for the
servos with a 12 V supply (Waveshare Bus Servo Adapter (A), 4.99 dollars when looked up; leave the board of the built arm where it is).
Keys: {keylist}. The nuts are held by their slots.
The two fingers are the same part. Their racks are not: the LONG one (rack_l: {long}) goes on the finger on the side of the
keeper plate, the SHORT one (rack_r: {short}) on the other. The spring is the piece called cartridge.

 1. Tubes. Four 6 mm carbon tubes, {broad:.0f} mm long for the broad hand, {slim:.0f} mm for the slim one. Dust mask and gloves on. Tape round the cut, saw
    slowly and wet, 1 mm too long, sand to length and round the ends. Wipe the dust up wet, don't blow it away. Try each in a sleeve.
 2. Each finger. A drop of glue in both seats, never on a rod; push the sleeves in to the ledge, flats up or down.
    Spring into the pocket, face on top: M3x{near:.0f} countersunk in the two holes near the frame, M3x{far:.0f} in the two others. On the slim
    hand the M3x{far:.0f} stand out {proud:.0f} mm. Rack behind the leg with two M2.5x8 low button heads: long and short, see above. Stick the soft skin on.
 3. Slide each finger alone, when the glue is hard and before any gear is in the frame. Bare frame, one finger in front of it, its two tubes from the open
    side. It must run the whole way when you only tilt the frame. A tight spot now comes from sleeve, tube or frame: find it here, because later
    the geared servo brakes the fingers and hides it. Pull the tubes out again.
 4. Numbers of the servos, one servo at a time. Every new one has the number 1, two with the same number on one cable can't be told apart, and after
    step 10 no plug can be reached. Connect board, 12 V supply and this ONE servo, nothing else. Unpack the maker's STServo_Python.zip
    (files.waveshare.com/wiki/Bus_Servo_Adapter_A/STServo_Python.zip) and open a NEW terminal in its folder stservo-env/sms_sts.
      ls /dev/ttyACM* /dev/ttyUSB*       names the port of the board, for example /dev/ttyACM0
    DEVICENAME stands in three files, change_id.py, ping.py and read.py, each with a port of the maker's. Set it to the board's port in ALL THREE.
    In change_id.py also set SCS_ID = 1 and NEW_ID to the number below. Then run
      /usr/bin/python3 change_id.py
      /usr/bin/python3 ping.py           with SCS_ID set to the new number it must find the servo, with SCS_ID = 1 it must find nothing
    Always /usr/bin/python3, by its whole name: the Python of this project has another package called scservo_sdk and stops with "name 'sms_sts' is not
    defined". And a new terminal, because after scripts/env.sh this one doesn't find pyserial either. The number stays in the servo without power.
      first hand:   jaw servo {id1}, roll servo on the keeper side {id2}, the other {id3}        second hand: {id4}, {id5}, {id6}
    Any other numbers from 2 to 252 will do if no servo on the same cable has them. Write the number on the case and unplug the power.
 5. Roll servos, only for a hand on a wrist. From the front into the palm, each with its three own 2x6 screws from the back, ALL before its roll
    pinion goes on: the pinion then covers {hidden} of the three. For a trial without a wrist leave out both servos and step 6.
 6. Axle, only for a hand on a wrist. M5x12 countersunk through the middle of the palm from the front into the end of the 12 mm axle, about {torque:g} Nm.
    Do it now: jaw servo and gear cover it from step 10 on. First scrape the printed seat flat, so that the axle stands square.
    The plastic creeps: leave it for a day and tighten once more before step 10. By calculation this joint holds {worst:.0f} to {best:.0f} N m of bending and does not
    survive a fall of the hand on a table edge. After a fall take the hand apart and look at this seat for cracks.
 7. Gear. Turn four M3x4 set screws through the horn of the jaw servo from behind until 1.5 mm stand out. Press the gear on, hub first.
    Put horn and gear on the servo and clamp both with one M3x8 button head through the middle of the gear.
 8. Bearings. One 683ZZ on each post of the frame, M3x10 low button head. It must still spin.
 9. Jaw servo. From behind through the {hole:.0f} mm opening of the frame, gear first. Three of the servo's own 2x6 screws from the front. One of them sits
    close beside the gear: a screwdriver with a {shaft:g} mm shaft passes, one of 5 mm runs into the teeth.
10. Cables and palm. Plug the bus cable into the back of the jaw servo and the next ones into the roll servos: no plug can be reached later. Before you close
    the palm, connect the board and let ping.py find every number on the cable, one run for each, as in step 4. Then unplug the power.
    Behind the plug of the jaw servo the wires have {wires:.0f} mm to turn: lead them out sideways, past the servo. Four M3 nuts into the outside slots of the
    palm, frame against it, no wire between them, four M3x12 socket screws from the front.
11. Timing. Turn the gear until its two dots point to the two bearings. FIRST the finger with the LONG rack, on the keeper side of the frame, straight
    in from the front, {half:.0f} mm from the middle, so that the dot on its rack meets a dot of the gear. THEN the other finger, the same way: {mark:.0f} mm
    between the faces. In the other order the long rack runs into the finger that is already in.
    They go in anywhere from {first:.0f} to {last:.0f} mm open, but only at {mark:.0f} mm do the dots meet.
12. Rods. The four tubes from the open side. No glue. Keeper over the open ends, two M3x6 button heads.
13. Toes. An M3 nut into each slot of the spring, toe on with two M3x8 low button heads, then slide the cap on from the side.
14. Slide the hand open and shut by hand. No tight spot, {opening:.0f} mm at the widest.
15. Middle of the servo, with power, by the owner alone and before the hand is ever driven. The jaws need {turn:.0f} degrees, and the count
    of the servo must not jump from 4095 to 0 on the way. Open the hand by hand to {middle:.1f} mm between the faces, then keep your fingers out of it. In a
    new terminal in the folder of change_id.py start /usr/bin/python3, as in step 4, and paste these lines one by one, with the port of the board. This is for
    servo {id1}, for the second hand write {id4}. Each write must answer (0, 0), otherwise stop:
      import sys; sys.path.append(".."); from scservo_sdk import *
      board = PortHandler("/dev/ttyACM0"); board.openPort(); board.setBaudRate(1000000); servo = sms_sts(board)
      servo.write1ByteTxRx({id1}, 55, 0)      # lock open: what follows is kept without power
      servo.write1ByteTxRx({id1}, 40, 128)    # address 40 is the torque switch; 128 makes the present position {centre}
      servo.write1ByteTxRx({id1}, 40, 0)      # torque off. The maker's table does not say what 128 does to the torque, so switch it off yourself
      servo.write1ByteTxRx({id1}, 55, 1)      # lock closed
    Leave with Ctrl+D. Power off and on: /usr/bin/python3 read.py, with DEVICENAME and SCS_ID = {id1} set in it, must still show about {centre}. Then slide the
    hand by hand: the count must run from about {least:.0f} to {most:.0f} without a jump. Feetech's FD program at 1,000,000 baud can write the same four values.

To open it: caps, keeper, pull the rods, take the fingers out. Then every other screw is free.
"""

NUMBERS = 11, 12, 13, 21, 22, 23        # jaw and two roll servos of the first hand, then of the second. Chosen by the lead on 23 December 2026; no servo has them yet
SHAFT = 3.                              # mm, screwdriver for the servo's own screws. One of 5 mm touched the gear in the CAD


def number(name):
    """Which coupon of a row carries the number in use: 1 for one dot or notch."""
    return 1 + P.tries(name).index(getattr(P, name))


def again(name):
    """The coupons that carry a number, so the ones to print after it was changed. Not on the page: the list there would be the one of the old numbers.
    The owner reads the closing list of export.py, and its --limits compares the solids with this."""
    n = number(name) if name in P.TRY else 0
    return dict(GEAR_PLAY=(f"coupon_gear{n}", f"coupon_rack{n}", "coupon_pinion"), SEAT=("coupon_seats",), CAP_CLEAR=(f"coupon_cap{n}",),
                SLIDE=("coupon_pocket", "coupon_spring"), THREAD3=("coupon_frame", "coupon_pocket"), E_PETG=("coupon_spring",), BORE=(f"coupon_sleeve{n}",),
                ROD_HOLE=("coupon_frame",), CASE_CLEAR=("coupon_frame",), HORN=("coupon_pinion",))[name]


def table():
    """The rows of step 2: with nothing but the coupons, and with bought parts."""
    size = lambda name: ", ".join(f"{v:g}" for v in P.tries(name))
    span = lambda name, sign: f"{P.LIMITS[name][sign]:g}"
    rows = [
        ("gear n + rack n on the mesh", "smallest n that rolls without force", "GEAR_PLAY", f"all bind: trim the first layer with a knife, then {span('GEAR_PLAY', 1)}"),
        ("  coupon, n = 1, 2, 3 dots", f"= {size('GEAR_PLAY')}", f"[{P.GEAR_PLAY:g}]", f"  1 rattles: {span('GEAR_PLAY', 0)}"),
        ("sleeve in the seats, dots", "goes in by hand and stays", "SEAT", f"0.1 more, up to {span('SEAT', 1)} / 0.1 less,"),
        (f"  = {size('SEAT')}", "(glue holds it later)", f"[{P.SEAT:g}]", f"  but {span('SEAT', 0)} at least: the glue fills a loose one"),
        ("caps 1, 2, 3 on coupon_toe", "slides on by hand, bead clicks in", "CAP_CLEAR", f"{span('CAP_CLEAR', 1)} / keep 0 and glue it"),
        (f"  = {size('CAP_CLEAR')}", "", f"[{P.CAP_CLEAR:g}]", ""),
        ("pocket + face + the spring", f"moves {P.GIVE:g} mm and comes back, no tilt", "SLIDE", f"{span('SLIDE', 1)} / {span('SLIDE', 0)}"),
        ("", "", f"[{P.SLIDE:g}]", ""),
        ("M3 screw in the pocket", "bites and holds, plastic stays whole", "THREAD3", f"{span('THREAD3', 1)} / {span('THREAD3', 0)}"),
        ("", "", f"[{P.THREAD3:g}]", ""),
        ("spring on the scales", f"{fine()[0]} to {fine()[1]} g, see below", "E_PETG", "see below"),
        ("", "", f"[{P.E_PETG:.0f}]", "")]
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


def changed(old, new):
    """Names of the coupons, and of the parts of the hands and the plates, whose STL files differ between two manifests: the closing list of export.py."""
    files = lambda d: {**{("coupons", n): x for n, x in d["coupons"].items()}, **{(hand, n): x for hand, h in d["hands"].items() for n, x in h["parts"].items()},
                       **{("plates", n): x for n, x in d.get("plates", {}).items()}}
    a, b = files(old), files(new)
    names = sorted("/".join(k) for k, x in b.items() if x.get("stl_sha256") != a.get(k, {}).get("stl_sha256"))
    return [n.split("/")[1] for n in names if n.startswith("coupons")], [n for n in names if not n.startswith("coupons")]


def fine():
    """Grams at the stop that need no change: the toe's force within 10 % of the one agreed."""
    return tuple(round(share * P.K_TIP * P.GIVE / 9.81e-3) for share in (.9, 1.1))


def scales():
    """The gram table of the present spring, {row: (first, last)}: every whole gram has exactly one row. The good band goes first and the others get what is
    left. Beyond the plastics of P.E_RANGE they end RESERVE later, so that a small reading error is not called a bad print. A row without a gram is left out."""
    low, high = fine()
    least, most = round((1. - RESERVE) * spring.grams(P.E_RANGE[0])), round((1. + RESERVE) * spring.grams(P.E_RANGE[1]))
    rows = dict(under=(0, min(least, low) - 1), soft=(least, low - 1), good=(low, high), stiff=(high + 1, most), over=(max(most, high) + 1, None))
    return {k: (a, b) for k, (a, b) in rows.items() if b is None or a <= b}


def gram_table():
    low, high = fine()
    values = dict(low=low, high=high, force=P.K_TIP * P.GIVE, now=P.E_PETG, middle=round(spring.grams()), least=P.E_RANGE[0], most=P.E_RANGE[1],
                  thin=P.BLADE_T - .05, thick=P.BLADE_T + .05, more=spring.thicker(.05) - 1.)
    out = [("Your grams", "What it means", "What to do")]
    for k, (a, b) in scales().items():
        grams = f"over {a - 1} g" if b is None else f"under {b + 1} g" if k == "under" else f"{a} to {b} g" if a < b else f"{a} g"
        out += zip_longest([grams], *(x.format(**values).split("\n") for x in GRAMS[k]), fillvalue="")
    return "\n".join(f"     {g:19}{m:58}{t}".rstrip() for g, m, t in out)


def short_by(sheet):
    """Share to add to a reading that was taken when a feeler of this thickness was held, and not at the stop."""
    return spring.force(P.GIVE) / spring.force(P.GIVE - sheet) - 1.


def keys():
    return ", ".join(sorted({k.split()[0] for k in P.KEYS.values() if k.endswith("mm")}, key=float))


def text(out=None):
    rows, bought = table()
    prints, (low, high) = Path(out).resolve() if out else PRINTS, fine()
    return PAGE.format(project=PROJECT, prints=prints, python=CAD_PYTHON, keys=keys(), walls=P.WALLS, infill=P.INFILL, brim=BRIM, shaft=SHAFT, **TIMES,
                       caps=", ".join(f"{20 - 2 * i}" for i in range(1, 1 + len(P.TRY["CAP_CLEAR"]))), mesh=P.RACK_BACK + P.BEARING_GAP + 17., rows=rows, bought=bought,
                       gap=P.BEARING_GAP, rack=number("GEAR_PLAY"), give=P.GIVE, minutes=MINUTES, opening=P.BROAD.opening, fine_low=low, fine_high=high,
                       sheet=PAPER, paper=short_by(PAPER), grams=gram_table(), again=AGAIN,
                       limits=",  ".join(f"{k} {a:g} to {b:g}" for k, (a, b) in P.LIMITS.items()))


MINUTES = 5
PAPER = .1      # mm, a sheet for the printer. Kitchen foil has a fifth of that or less


def assembly():
    from .wrist import TORQUE, allowed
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
                           first=P.INSERT[0], last=P.INSERT[1], opening=P.BROAD.opening, turn=turn, middle=P.BROAD.opening / 2., centre=centre, shaft=SHAFT,
                           best=allowed()[0], worst=allowed(tilts=False)[0], **{f"id{i}": n for i, n in enumerate(NUMBERS, 1)},
                           least=centre - turn / 720. * counts, most=centre + turn / 720. * counts)


PLUG = 6.       # mm that a bus plug stands out of the servo, see PLUG_ROOM


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.order", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--assembly", action="store_true")
    ap.add_argument("--write", type=Path, metavar="DIR")
    a = ap.parse_args()
    if P.problems():
        raise SystemExit("; ".join(P.problems()))
    if a.write:
        (a.write / "PRINTING_ORDER.txt").write_text(text(a.write) + "\n" + assembly())
    else:
        print(assembly() if a.assembly else text())


if __name__ == "__main__":
    main()
