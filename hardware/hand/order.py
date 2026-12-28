"""What to print first, how to read the coupons, and how to put a hand together. No arm is needed for any of it.

  python -m hardware.hand.order              the printing order, one page
  python -m hardware.hand.order --assembly   the one order in which the parts go together
  python -m hardware.hand.order --write DIR  both into DIR/PRINTING_ORDER.txt, as export.py does

Numbers that the CAD knows come from params.py, never typed here. Nothing on these pages has been tried on a real part.
The bus numbers and register addresses are from the maker's documents, read on 23 December 2026: the wiki page of the ST3215 (new servos have the number 1,
set it with one servo on the cable), its register map V3.7 (address 5 number, 31 position correction, 40 torque switch, 55 lock) and the program change_id.py
in STServo_Python.zip. The names of the slicer's settings are from the files of Bambu Studio 2.9.2.65, its translations and its profiles, and the effect of
its shrinkage, brim and 100% infill was seen in G-code from its command line. Nobody has seen its windows for this page.
"""
import argparse
import ast
import contextlib
import json
from math import ceil, floor, hypot
import os
from pathlib import Path
import pwd
import re
import textwrap

TYPED = "GEAR_PLAY", "SEAT", "CAP_CLEAR", "SLIDE", "THREAD3", "BORE", "ROD_HOLE", "CASE_CLEAR", "HORN", "E_PETG"         # the numbers the owner may type
DOTS = "SEAT", "BORE", "GEAR_PLAY", "CAP_CLEAR"            # those with several sizes on the coupon plates, params.TRY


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
    return out or sizes(text)


def sizes(text):
    """The same for a number typed into the lines TRY or LIMITS, which hold the sizes of the coupons and what the page allows."""
    known, line, out = {}, {}, []
    for node in ast.parse(text).body:
        name = getattr(node.targets[0], "id", "") if isinstance(node, ast.Assign) else ""
        if name in ("E_RANGE", "TRY", "LIMITS"):
            line[name] = node.lineno
            with contextlib.suppress(Exception):            # whatever is wrong there: the name stays unknown, and that is said below
                known[name] = eval(compile(ast.Expression(node.value), name, "eval"), {"__builtins__": {}, "dict": dict, **known})
    rising = lambda v: isinstance(v, tuple) and len(v) > 1 and all(isinstance(x, (int, float)) for x in v) and list(v) == sorted(set(v))
    good = lambda name, keys: isinstance(known.get(name), dict) and set(known[name]) == set(keys) and all(map(rising, known[name].values()))
    limits = good("LIMITS", TYPED) and all(len(v) == 2 for v in known["LIMITS"].values())
    tries = good("TRY", DOTS) and (not limits or all(known["LIMITS"][k][0] <= v[0] and v[-1] <= known["LIMITS"][k][1] for k, v in known["TRY"].items()))
    for name, sound in (("TRY", tries), ("LIMITS", limits)):
        if not sound:
            out.append(f"{f'Line {line[name]}: ' if name in line else ''}{name} can't be used. Undo what was changed there: it follows your numbers by itself. "
                       f"Only the {len(TYPED)} numbers in the block YOUR NUMBERS may change.")
    return out


SLIPS = slips(Path(__file__).with_name("params.py").read_text())
if SLIPS:
    raise SystemExit("\n".join(["hardware/hand/params.py can't be used as it is. Nothing was written.", *SLIPS]))

from . import params as P, spring           # after the check, so export.py imports this module before all others of the hand

ROBOTICS = Path(pwd.getpwuid(os.getuid()).pw_dir, "Desktop/robotics")      # in the home folder of whoever writes the page, whatever $HOME says
PROJECT = ROBOTICS / "claude/work/integration"          # the checkout that the owner works in, whichever one wrote the page
CAD_PYTHON = f"{ROBOTICS}/humanoid/.local/cad/bin/python"
PRINTS = f"{ROBOTICS}/claude/work/print/hand"
SETTINGS = dict(printer="Bambu Lab X1, 0.4 mm hardened nozzle", layer_mm=.2, walls=P.WALLS, infill=P.INFILL, infill_pattern="gyroid",
                petg="Bambu PETG HF on the textured plate, dried", tpu="Bambu TPU 95A HF from the outside spool, solid (100 % infill)",
                supports="only where a part says supports: from the build plate only", solid="100 % infill where a part says solid", brim="only where a part gives brim_mm")
SUPPORTS = {"frame", "coupon_frame"}        # the seat of the servo starts 1 mm above the bed
WRIST = "coupon_wrist", "coupon_foot"       # the test of the wrist joint, a plate of its own
SOLID = {"palm", *WRIST}                    # printed with 100 % infill: the strength in joint.py holds for nothing less
BRIM = 5.
BRIMS = {"toe", "cap", "sleeve", "coupon_toe", *(f"coupon_cap{i}" for i in (1, 2, 3)), *(f"coupon_sleeve{i}" for i in (1, 2, 3, 4))}
TIMES = dict(mesh_minutes=20, petg_hours=2.5, tpu_minutes=20, hand_hours=9, wrist_hours=5)       # Bambu Studio 2.9.2.65 on the X1's 0.4 mm profile, PETG Basic, without
                                            # supports: 20 min, 2 h 30, 21 min, and 5 h 44, 1 h 43 and 1 h 03 for the slim hand. Its solid
                                            # palm takes 18 min more, coupons_petg_2 5 h 05, of which the foot 2 h 19. PETG HF is 4 to 11 % faster
AGAIN = "Coupons to print again:"           # export.py ends with it, and the page sends the owner there
TELL = "tell Claude which numbers you typed, so that they are committed the same day."
E_UNTYPED = 1500.                           # E_PETG before a spring was weighed. With any other number the page tells nobody to type it again
OFF = .15, .2                               # mm that the base of coupon_mesh may be off, and the error in the page's two examples
WIDE, INDENT = 80, 23                       # columns of the tables and of the picture, so that they survive a narrow window. All other lines: 120 at most
RESERVE = .05                               # reading error that the gram table still takes at both ends of P.E_RANGE

PAGE = """PRINTING ORDER FOR THE HAND (simulated home robot, not the AM-ARM200). Nothing here has been printed yet.

THE FIRST EVENING IN SHORT. Read further down only where a line sends you.
  SLICE    with the values under SETTINGS.
  MEASURE  Print coupon_mesh alone first, from the folder coupons (about {mesh_minutes} minutes). By caliper its base is
           {base:.1f} x {mesh:.1f} mm. More than {off:g} mm off: STOP, correct Shrinkage (see SETTINGS), print it again.
  PRINT    coupons_petg_1 (about {petg_hours:g} hours), then coupons_tpu_1 (about {tpu_minutes} minutes).
  TRY      gears and racks, sleeves in the seats, caps, spring and screws in the pocket: first table of step 2.
  WEIGH    the spring ALONE on the scales, set them to ZERO, only THEN lay the ruler on. Press until the foil is held:
           {fine_low} to {fine_high} g is good. Step 2 has the picture.
  TYPE     nothing if every size in brackets is good. Otherwise all new numbers at once, then step 3.
  STOP     here for the evening. The second table and coupons_petg_2 need bought parts. No hand yet: see step 4.
  ASK      Claude if a number lies outside its limits, if a second print is still not good, or if a part cracks.

Project folder  {project}
Print folder    {prints}
                plates_256x256: one STL per plate and a picture (PNG) that names its pieces. coupons: each one alone.
Tools           caliper, kitchen scales, a short light ruler, kitchen foil, sharp knife, small Phillips screwdriver with
                a shaft of at most {shaft:g} mm, hexagon keys {keys} mm, and the countersunk M3x{m3short:.0f} and
                M3x{m3long:.0f} of the parts list (hardware/hand/parts.csv). For the wrist joint also a luggage scale, two screw
                clamps, a vise, long-nose pliers, a drill and a 90 degree countersink bit for metal, 12 to 13 mm wide.
                No arm, no power.

SETTINGS (names as in Bambu Studio 2.9)
  Process   Start from "0.20mm Standard" for the 0.4 mm nozzle and leave its line widths. Wall loops {walls}, Sparse infill
            density {infill:.0%}, pattern Gyroid. For TPU density 100%: answer Yes when it offers the rectilinear pattern.
            Save both under names of your own and choose them again for every later print: a new project starts with
            2 walls and 15% grid.
  Filament  PETG: textured plate, dry spool. The parts list means Bambu PETG Basic, because PETG HF was out of stock.
            Either will do, but coupons and hand need the same type of spool, and that type chosen in the slicer.
            Another type later: ask first, all coupons begin again. TPU 95A HF: outside spool, not the AMS.
  Shrinkage Round button with three dots beside the PETG filament, Edit. Switch ADVANCED on, top right: without it
            neither Shrinkage nor Flow ratio is shown. Tab Filament, Basic information:
            Shrinkage = old value x your length / {base:.1f}. Take the long side. The old value is 100% the first time.
            Example: {short:.2f} mm measured, 100 x {short:.2f} / {base:.1f} = {short_share:.1f}%. ({long:.2f} mm gives {long_share:.1f}%.) If only the short
            side is off, measure again, then ask. Save this filament under your own name and use it for the hand too.
  Pieces    Right-click one of the pieces, Split, To objects. All of them are selected now and are called
            coupons_petg_1.stl_1 and so on. In the Process panel go from Global to Objects, click ONE piece, find it on
            the picture and set, by its colour there:
              red      Enable support, On build plate only: frame and coupon_frame, nothing else
              orange   Brim type "Outer brim only" ("Auto" gave none), Brim width {brim:.0f} mm: toe, cap, sleeve and their
                       coupons. Cut it off with the knife.
              blue     Sparse infill density 100%, answer Yes as for TPU: palm, coupon_wrist and coupon_foot. They carry
                       the load of the hand, and the calculation holds for solid plastic only.
            The slicer warns of a "floating cantilever". At a sleeve coupon leave supports OFF all the same: they would
            fill the bore.
  Preview   Each thin blade of the spring is two lines side by side, without a gap and without a third one.

1. PRINT. Let the plate cool before you lift the parts. To tell them apart: dots (seats, gears, racks) and notches
   (sleeves in the end, caps in the long edge) count the sizes from small to large. Caps 1, 2, 3 are also {caps} mm
   long. coupon_spring is the spring of the hand: a good one can go in.

2. TRY. In brackets stands the size that the parts have now. If it is good, change nothing, even if another one is good
   too. If not, type the size of the smallest one that is good. If none is, type what the table says.
   To type, open hardware/hand/params.py in the project folder. The block YOUR NUMBERS at its top has all {count} of them.
   Change only what stands between = and #, with a point and no comma: 6.3 or 1350. Save the file.

{rows}

   These need bought parts (parts.csv):
{bought}
   Then the rack: servo with coupon_pinion on its horn in coupon_frame, bearing on its post (M3x10), rack {rack} on the two
   ledges with its teeth in the gear. It slides without force; the CAD leaves {gap:g} mm between rack and bearing.
   It jams: see Flow below, then print coupon_frame once more.

   THE WRIST JOINT, plate coupons_petg_2 (about {wrist_hours:g} hours). coupon_wrist is a whole palm of the slim hand,
   coupon_foot takes the place of the frame. Put metal plate and shaft on the palm as in step 6 of the next page. Then
   four M3 nuts into its outside slots, and the foot against its open side with four M3x12. Lay the foot on a sturdy
   table, the shaft straight up, and hold each end of the foot with a screw clamp close to the palm.
   Hook the luggage scale to the shaft {lever:.0f} mm from the printed back. Pull slowly to {kilos:g} KILOGRAMS ({pounds:.0f} lb) and hold it for
   a minute: towards one clamp, the other, and both other sides, always square to the shaft. Wear glasses, and stand so
   that you don't fall if it breaks. The hook may move {moves:.0f} mm meanwhile.
   Good: no crack, no noise, no gap between metal and plastic, and afterwards the shaft is back within 1 mm. Not
   good: no hand. Ask. The {kilos:g} kg are {pulled:.1f} N m, {margin:.1f} times the largest load of a robot that never tipped over in
   the {runs} simulated runs that were metered, {load:.1f}. A robot that tips over is not covered: there {over:.1f} was metered.

   THE SPRING ON KITCHEN SCALES. Press it this one way only, or the grams mean nothing:

                 one finger, straight down, on the middle of the ruler
                                     |
   ruler       =============================================  laid on AFTER zero
   toe end     #############################################  two square slots
   rail        ##                                         ##
               ##                    #                    ##
   blades      ##--------------------#--------------------##  four thin ones
               ##--------------------#--------------------##
   foil here ->                      #                      <- or here, gap {give:g} mm
   base        #############################################  two round holes
   scales     ===============================================  zero: spring only

   A. Push the toe end down to its stop once by hand and let it come back: two hooks beside the spine have only
      {hook:g} mm of air and may stick. Stand the spring ALONE on the scales, on its base. Now set the scales to ZERO.
   B. ONLY THEN lay the ruler on top. LEAVE ITS WEIGHT IN THE READING AND DON'T ZERO AGAIN: it presses the spring as
      your finger does. If the scales show 0 now or have switched themselves off, take the ruler off and begin at A.
   C. Put a strip of kitchen foil into one gap. Press slowly, pull the foil lightly, and read the scales at the moment
      it is held: the spring is then pressed in by {give:g} mm. Pressing on loads the scales and not the spring.
      With paper, {sheet:g} mm thick, instead of foil add {paper:.0%} to the reading.
   D. Three times on each side, six readings. Take the middle one of the three on each side. Your grams are halfway
      between these two. If they are more than 10% apart, you press off the middle: begin at C.

{grams}

   Flow: the caliper decides, never the grams. Measure the four thin blades. {thin:.2f} to {thick:.2f} mm: leave the flow alone.
   Otherwise it is wrong for every part: type Flow ratio = old value x {blade:.2f} / your thickness, in the same window as
   Shrinkage, save, and print ALL PETG coupons again. {wider:g} mm more give {more:.0%} more grams.

3. NEW FILES after a change (about {minutes} minutes). Save params.py with all new numbers in it, then copy these {lines} lines:
{command}
   It begins and ends with the numbers that you changed, old -> new. If it says NO NUMBER, the file was not saved. A
   slip in typing, or a number in the wrong line, ends in a sentence that says what to put back, and nothing is written.
   The last line begins with "{again}" Write its names down, a second run doesn't repeat them. Print
   these first, alone, from the folder coupons, and try them again.
   The export also writes this page anew. Open it again: your numbers must now stand in the brackets.

4. ONE SLIM HAND, FOR THE BENCH ONLY: slim_petg_1, slim_petg_2, slim_tpu_1 (about {hand_hours:g} hours together). Print it when all
   of this is true: every coupon of both tables is good, coupon_wrist held its {kilos:g} kg, and Claude says that this page has
   been checked by somebody who did not write it. No robot gets it: the wrist behind the hand is not designed yet.
   If you typed no CASE_CLEAR, the palm that held may go into it: delete palm from slim_petg_1 and save 3 hours.
   Put it together as the next page says. It is good when the fingers slide over the whole {opening:.0f} mm by hand without a
   tight spot, both toes spring back, and both tips are level within 0.5 mm. The broad plates wait: ask then.

STOP and ask if sleeves move in their seats after gluing, or if a rod cannot be pulled out again.
AFTER EVERY TYPED NUMBER {tell}
Until then a later change to the project can lose them.
"""

COMMAND = """cd {project}
taskset -c 18,22,26,30 nice -n 15 \\
  {python} -B -m hardware.hand.export \\
  --out {prints} \\
  --bed 256 256 --corner 18 28 --front 15"""         # step 3 of the page. Short lines, and a terminal still takes them as two commands

GRAMS = dict(under="Too soft for PETG, or thin blades: see Flow. Dry the\nspool and print coupon_spring once more.",
             soft="Softer plastic than in brackets. Type\nE_PETG = {now:.0f} x your grams / {middle}, but at least {least:.0f}.\nThen step 3, and weigh the new coupon_spring.",
             good="Good: the toe pushes back with {force:.1f} N, within 10%.",
             stiff="Stiffer plastic than in brackets. Type\nE_PETG = {now:.0f} x your grams / {middle}, but at most {most:.0f}.\nThen step 3, and weigh the new coupon_spring.",
             over="Pressed past the stop or on one end: press again. Or\nthick blades: see Flow.",
             second="Once E_PETG is typed, only {low} to {high} is good.\nAnything else: type nothing, check the zero (A and B),\nweigh again. Still outside: ask.",
             other="Type nothing: E_PETG was typed after the first weighing.\nCheck the zero (A and B), weigh again. Not good: ask.")

ASSEMBLY = """ASSEMBLY, the only order that works: the rods cover the screws of the palm, the bearings and the servo.
Servos get power only in steps 4, 10 and 15, by the owner alone. Everywhere else they are unplugged from it. Turn the
gear by hand. Hold back on plastic threads.
Tools besides those above: fine saw (24 teeth to the inch or finer), sandpaper, tape, dust mask (FFP2), thin gloves,
instant glue, a USB board for the servos with a 12 V supply (Waveshare Bus Servo Adapter (A), 4.99 dollars when looked
up; leave the board of the built arm where it is).
{keylist}
The two fingers are the same part. Their racks are not: the LONG one (rack_l: {long}) goes on the
finger on the side of the keeper plate, the SHORT one (rack_r: {short}) on the other. The spring
is the piece called cartridge.

 1. Tubes. Four 6 mm carbon tubes, {broad:.0f} mm long for the broad hand, {slim:.0f} mm for the slim one. Dust mask and gloves on.
    Tape round the cut, saw slowly and wet, 1 mm too long, sand to length and round the ends. Wipe the dust up wet,
    don't blow it away. Try each in a sleeve.
 2. Each finger. A drop of glue in both seats, never on a rod; push the sleeves in to the ledge, flats up or down.
    Spring into the pocket, face on top, countersunk screws as in coupon_pocket: M3x{far:.0f} through the round holes of the
    spring, M3x{near:.0f} into the two others. On the slim hand the M3x{far:.0f} stand out {proud:.0f} mm. Rack behind the leg with two M2.5x8
    low button heads: long and short, see above. Stick the soft skin on.
 3. Slide each finger alone, when the glue is hard and before any gear is in the frame. Bare frame, one finger in
    front of it, its two tubes from the open side. It must run the whole way when you only tilt the frame. A tight
    spot now comes from sleeve, tube or frame: find it here, because later the geared servo brakes the fingers and
    hides it. Pull the tubes out again.
 4. Numbers of the servos, one servo at a time. Every new one has the number 1, two with the same number on one cable
    can't be told apart, and after step 10 no plug can be reached. Connect board, 12 V supply and this ONE servo,
    nothing else. Unpack the maker's files.waveshare.com/wiki/Bus_Servo_Adapter_A/STServo_Python.zip and open a NEW
    terminal in its folder stservo-env/sms_sts.
      ls /dev/ttyACM* /dev/ttyUSB*       names the port of the board, for example /dev/ttyACM0
    DEVICENAME stands in three files, change_id.py, ping.py and read.py, each with a port of the maker's. Set it to
    the board's port in ALL THREE. In change_id.py also set SCS_ID = 1 and NEW_ID to the number below. Then run
      /usr/bin/python3 change_id.py
      /usr/bin/python3 ping.py           must find the servo with SCS_ID = the new number, and nothing with SCS_ID = 1
    Always /usr/bin/python3, by its whole name: the Python of this project has another package called scservo_sdk and
    stops with "name 'sms_sts' is not defined". And a new terminal, because after scripts/env.sh this one doesn't find
    pyserial either. The number stays in the servo without power.
      first hand:   jaw servo {id1}, roll servo on the keeper side {id2}, the other {id3}        second hand: {id4}, {id5}, {id6}
    Any other numbers from 2 to 252 will do if no servo on the same cable has them. Write the number on the case and
    unplug the power.
 5. Roll servos, only for a hand on a wrist. From the front into the palm, each with its three own 2x6 screws from the
    back, ALL before its roll pinion goes on: the pinion then covers {hidden} of the three. For a trial without a wrist
    leave out both servos and step 6.
 6. Metal plate and axle, only for a hand on a wrist, and for coupon_wrist. Do it now: jaw servo and gear cover it from
    step 10 on. First countersink the middle hole of the plate by hand, on one side: plate clamped on wood, the 90
    degree bit in a drill at its slowest, a drop of oil. Lay the M6x12 in after every few turns. Stop when its head is
    level with the metal or the countersink is {wide:g} mm wide, whichever comes first: only {left:.1f} mm of metal stay below it.
    Tilt the plate through the opening in front and lay it into its pocket, flat on the plastic, the countersunk side to
    the front. Four M5x12 countersunk from the back, a nut on each in front, all four by hand first, with a drop of
    thread locker in the nut. Then turn only the screws, crosswise and in two rounds, until the heads are level with the
    back, no further: the roll wheel passes {wheel:g} mm behind them. Meanwhile hold the nut from the front with long-nose
    pliers across two of its flats. An 8 mm socket will do too, 12 mm wide at most and on a bar of at most 8 mm. Both
    go in almost straight, 1 to 2 degrees off. An open spanner won't do: through the openings beside the plate it
    comes in at a slant of 18 to 30 degrees, and two of the nuts it grips with the ends of its jaws only.
    Then the 12 mm axle from the back, through the plastic onto the metal, and M6x12 countersunk from the front, about
    {torque:g} Nm: hold the axle in a vise between two pieces of wood and pull the 4 mm key with your whole hand. Thread
    locker here too, but none on the plastic: it can crack it. It holds no nut while you turn, it has to set first:
    leave the joint alone for a day before you load it.
    By calculation the joint holds {worst:.0f} N m of bending. In the {runs} simulated runs that were metered, the largest load of
    a robot that never tipped over was {load:.1f}. Other runs can ask for more. A ROBOT THAT TIPS OVER IS NOT COVERED: there
    {over:.1f} was metered, and the palm can break. A fall of the hand on a table edge can break it from {drop:.0f} mm on. After a fall
    or a tip-over take the hand apart, look for cracks in the palm and lay a ruler on the metal plate. Replace what is
    bent or cracked, don't glue it.
    Above {opens:.1f} N m the axle lifts off the metal at one edge. By calculation that does no harm once, but it wears the
    joint if it comes again and again. The metered runs that did their task stayed below it, at {clean:.1f}. After any crash
    move the shaft by hand. If it has play, take the hand apart and set the M6 again, with new thread locker.
 7. Gear. Turn four M3x4 set screws through the horn of the jaw servo from behind until 1.5 mm stand out. Press the
    gear on, hub first. Put horn and gear on the servo and clamp both with one M3x8 button head through the middle of
    the gear.
 8. Bearings. One 683ZZ on each post of the frame, M3x10 low button head. It must still spin.
 9. Jaw servo. From behind through the {hole:.0f} mm opening of the frame, gear first. Three of the servo's own 2x6 screws
    from the front. One of them sits close beside the gear: a screwdriver with a {shaft:g} mm shaft passes, one of 5 mm runs
    into the teeth.
10. Cables and palm. Plug the bus cable into the back of the jaw servo and the next ones into the roll servos: no plug
    can be reached later. Before you close the palm, connect the board and let ping.py find every number on the cable,
    one run for each, as in step 4. Then unplug the power. Behind the plug of the jaw servo the wires have {wires:.0f} mm to
    turn: lead them out sideways, past the servo. Four M3 nuts into the outside slots of the palm, frame against it,
    no wire between them, four M3x12 socket screws from the front.
11. Timing. Turn the gear until its two dots point to the two bearings. FIRST the finger with the LONG rack, on the
    keeper side of the frame, straight in from the front, {half:.0f} mm from the middle, so that the dot on its rack meets a
    dot of the gear. THEN the other finger, the same way: {mark:.0f} mm between the faces. In the other order the long rack
    runs into the finger that is already in. They go in anywhere from {first:.0f} to {last:.0f} mm open, but only at {mark:.0f} mm do the dots
    meet.
12. Rods. The four tubes from the open side. No glue. Keeper over the open ends, two M3x6 button heads.
13. Toes. An M3 nut into each slot of the spring, toe on with two M3x8 low button heads, then slide the cap on from
    the side.
14. Slide the hand open and shut by hand. No tight spot, {opening:.0f} mm at the widest.
15. Middle of the servo, with power, by the owner alone and before the hand is ever driven. The jaws need {turn:.0f} degrees,
    and the count of the servo must not jump from 4095 to 0 on the way. Open the hand by hand to {middle:.1f} mm between the
    faces, then keep your fingers out of it. In a new terminal in the folder of change_id.py start /usr/bin/python3,
    as in step 4, and paste these lines one by one, with the port of the board. This is for servo {id1}, for the second
    hand write {id4}. Each write must answer (0, 0), otherwise stop:
      import sys; sys.path.append(".."); from scservo_sdk import *
      board = PortHandler("/dev/ttyACM0"); board.openPort(); board.setBaudRate(1000000); servo = sms_sts(board)
      servo.write1ByteTxRx({id1}, 55, 0)      # lock open: what follows is kept without power
      servo.write1ByteTxRx({id1}, 40, 128)    # address 40 is the torque switch; 128 makes the present position {centre}
      servo.write1ByteTxRx({id1}, 40, 0)      # torque off: the maker's table does not say what 128 does to it
      servo.write1ByteTxRx({id1}, 55, 1)      # lock closed
    Leave with Ctrl+D. Power off and on: /usr/bin/python3 read.py, with DEVICENAME and SCS_ID = {id1} set in it, must
    still show about {centre}. Then slide the hand by hand: the count must run from about {least:.0f} to {most:.0f} without a jump.
    Feetech's FD program at 1,000,000 baud can write the same four values.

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


def rows(items):
    """Two columns: what stands on the left, and its text, wrapped. Each text begins on a line of its own."""
    out = []
    for left, texts in items:
        right = [x for t in texts for x in textwrap.wrap(t, WIDE - INDENT, break_on_hyphens=False)]
        left = left + [""] * (len(right) - len(left))
        out += [f"{a:{INDENT}}{b}".rstrip() for a, b in zip(left, right)]
    return "\n".join(out)


def table():
    """The rows of step 2: with nothing but the coupons, and with bought parts. (what to try, when it is good, what to type if no size is)"""
    size = lambda name: ", ".join(f"{v:g}" for v in P.tries(name))
    end = lambda name, sign: f"{P.LIMITS[name][sign]:g}"
    count = lambda name: ", ".join(f"{i}" for i in range(1, 1 + len(P.TRY[name])))
    either = lambda name, tight="Too tight", loose="Too loose": f"{tight}: {end(name, 1)}. {loose}: {end(name, 0)}"
    (_, short), (_, long) = P.FACE_SCREWS
    texts = dict(
        GEAR_PLAY=("Gear n and rack n on coupon_mesh,", f"{count('GEAR_PLAY')} dots = {size('GEAR_PLAY')}.", "Good: rolls without force, does not rattle.",
                   f"All bind: trim the first layer with a knife, try again, then {end('GEAR_PLAY', 1)}. All rattle: {end('GEAR_PLAY', 0)}."),
        SEAT=(f"A sleeve in coupon_seats, {count('SEAT')} dots = {size('SEAT')}.", "Good: goes in by hand and stays. Glue holds it later.",
              either("SEAT", "All too tight", "All too loose") + ", the glue fills it."),
        CAP_CLEAR=(f"Caps {count('CAP_CLEAR')} on coupon_toe = {size('CAP_CLEAR')}.", "Good: slides on by hand, the bead clicks in.",
                   either("CAP_CLEAR", "All too tight", "All too loose") + ", and glue it on."),
        SLIDE=(f"The spring in coupon_pocket, coupon_face on top. Countersunk M3x{long:.0f} through the two round holes of the spring, M3x{short:.0f} into the two others: "
               f"those end {short + 2.5 - P.FACE - P.SKIN:g} mm deep.", f"Good: the toe end moves {P.GIVE:g} mm and comes back, no tilt.", either("SLIDE", "Sticks", "Tilts") + "."),
        THREAD3=("The same four screws.", "Good: they bite and hold, the plastic stays whole.", either("THREAD3") + "."),
        E_PETG=("The spring on the scales, see below.", f"Good: {fine()[0]} to {fine()[1]} g. If not, see the gram table."),
        BORE=("Sleeves on the 6 mm tube,", f"{count('BORE')} notches = {size('BORE')}.", "Good: runs free, does not rattle.", either("BORE", "All too tight", "All too loose") + "."),
        ROD_HOLE=("The tube in the holes of coupon_frame.", "Good: goes through and out by hand.", either("ROD_HOLE") + "."),
        CASE_CLEAR=("The servo in coupon_frame.", "Good: drops in, its own screws bite.", either("CASE_CLEAR") + "."),
        HORN=("The gear coupon_pinion on the servo horn with four M3x4.", "Good: goes on flat. If not, type half the distance between two opposite holes of the horn."))
    left = lambda k: [f"   {k} [{getattr(P, k):g}]", f"     {end(k, 0)} to {end(k, 1)}"]
    show = lambda names: rows([(left(k), texts[k]) for k in names])
    head = rows([(["   Number [now]", "     limits"], ("What to try, when it is good, and what to type", "if no size is good"))])
    return head + "\n" + show(TABLES[0]), show(TABLES[1])


TABLES = ("GEAR_PLAY", "SEAT", "CAP_CLEAR", "SLIDE", "THREAD3", "E_PETG"), ("BORE", "ROD_HOLE", "CASE_CLEAR", "HORN")        # the second needs bought parts


def changed(old, new):
    """Names of the coupons, and of the parts of the hands and the plates, whose STL files differ between two manifests: the closing list of export.py."""
    files = lambda d: {**{("coupons", n): x for n, x in d["coupons"].items()}, **{(hand, n): x for hand, h in d["hands"].items() for n, x in h["parts"].items()},
                       **{("plates", n): x for n, x in d.get("plates", {}).items()}}
    a, b = files(old), files(new)
    names = sorted("/".join(k) for k, x in b.items() if x.get("stl_sha256") != a.get(k, {}).get("stl_sha256"))
    return [n.split("/")[1] for n in names if n.startswith("coupons")], [n for n in names if not n.startswith("coupons")]


def numbers():
    """Every number of params.py as the manifest keeps it, so that the next export can say which of them were changed since."""
    return {k: json.dumps(getattr(P, k)) for k in P.SHARED}


def news(old, new):
    """What export.py says first and last: which numbers differ from those of the files that lie there. Two results of numbers()."""
    moved = [k for k in sorted(set(old) | set(new)) if old.get(k) != new.get(k)]
    plain = lambda text: re.sub(r"\.0$", "", text or "nothing")
    show = lambda k: f"{k} {plain(old.get(k))} -> {plain(new.get(k))}" if len(f"{old.get(k)}{new.get(k)}") < 40 else k
    mine, others = ([show(k) for k in moved if (k in TYPED) == own] for own in (True, False))
    out = [f"Numbers changed: {', '.join(mine)}"] if mine else ["NO NUMBER OF THE PAGE WAS CHANGED. Is params.py saved, and is it the right line?"]
    if others:
        out.append(f"Changed by --design and NOT a number of the page: {', '.join(others)}.")
    return out


def strange(old, new):
    """Why export.py won't begin: numbers that are not on the page differ from those of the last files. It has to stop before the manifest is written.
    Otherwise the wrong number would count as the old one at the next export, which would then ask to undo the repair, or say nothing."""
    moved = [k for k in sorted(set(old) | set(new)) if k not in TYPED and old.get(k) != new.get(k)]
    plain = lambda text: re.sub(r"\.0$", "", text or "nothing")
    say = lambda k: f"{k} is {plain(new.get(k))} and must be {plain(old.get(k))}." if len(f"{old.get(k)}{new.get(k)}") < 40 else f"{k} was changed."
    return [*map(say, moved), "Put it back: it is NOT a number of the page. Yours stand in the block YOUR NUMBERS. Nothing was written."] if moved else []


def closing(old, new):
    """The last lines of export.py, from the manifest that lay there and the new one."""
    coupons, others = changed(old, new)
    said = news(old["numbers"], new["numbers"])
    typed = said[0].startswith("Numbers")
    none = "none, you have tried that size already" if typed else "none, because no number was changed"
    return [f"Parts and plates that differ from the last ones: {', '.join(others) or 'none'}", *said, *([f"Now {TELL}"] if typed else []),
            f"{AGAIN} {', '.join(coupons) or none}"]


def fine():
    """Grams at the stop that need no change: the toe's force within 10 % of the one agreed."""
    return tuple(round(share * P.K_TIP * P.GIVE / 9.81e-3) for share in (.9, 1.1))


def scales():
    """The gram table of the present spring, {row: what stands on its left}. Together the rows hold every reading once, half grams too. The good band goes
    first and the others get what is left. Beyond the plastics of P.E_RANGE they end RESERVE later, so that a small reading error is not called a bad
    print. After a typed E_PETG there is nothing left to calculate: a second correction would hide a mistake in weighing."""
    low, high = fine()
    if P.E_PETG != E_UNTYPED:
        return dict(good=f"{low} to {high}", other="anything else")
    least, most = floor((1. - RESERVE) * spring.grams(P.E_RANGE[0])), ceil((1. + RESERVE) * spring.grams(P.E_RANGE[1]))
    return dict(under=f"under {least}", soft=f"{least} to under {low}", good=f"{low} to {high}", stiff=f"over {high} to {most}", over=f"over {most}", second="SECOND WEIGHING")


def gram_table():
    low, high = fine()
    values = dict(low=low, high=high, force=P.K_TIP * P.GIVE, now=P.E_PETG, middle=round(spring.grams()), least=P.E_RANGE[0], most=P.E_RANGE[1])
    return rows([(["   Your grams"], ("What it means and what to do",))] + [([f"   {left}"], GRAMS[k].format(**values).split("\n")) for k, left in scales().items()])


def short_by(sheet):
    """Share to add to a reading that was taken when a feeler of this thickness was held, and not at the stop."""
    return spring.force(P.GIVE) / spring.force(P.GIVE - sheet) - 1.


def keys():
    return ", ".join(sorted({k.split()[0] for k in P.KEYS.values() if k.endswith("mm")}, key=float))


def text(out=None):
    from . import joint, wrist
    first, bought = table()
    prints, (low, high), base = Path(out).resolve() if out else PRINTS, fine(), 44.
    command = COMMAND.format(project=PROJECT, prints=prints, python=CAD_PYTHON)
    (_, short), (_, long) = P.FACE_SCREWS
    return PAGE.format(project=PROJECT, prints=prints, command=textwrap.indent(command, "   "), lines=len(command.splitlines()), keys=keys(), walls=P.WALLS, infill=P.INFILL,
                       brim=BRIM, shaft=SHAFT, m3short=short, m3long=long, **TIMES, caps=", ".join(f"{20 - 2 * i}" for i in range(1, 1 + len(P.TRY["CAP_CLEAR"]))),
                       base=base, mesh=P.RACK_BACK + P.BEARING_GAP + 17., off=OFF[0], short=base - OFF[1], long=base + OFF[1], short_share=100. * (1. - OFF[1] / base),
                       long_share=100. * (1. + OFF[1] / base), count=len(TYPED), rows=first, bought=bought, gap=P.BEARING_GAP, rack=number("GEAR_PLAY"), give=P.GIVE,
                       hook=P.OUT, minutes=MINUTES, opening=P.BROAD.opening, fine_low=low, fine_high=high, sheet=PAPER, paper=short_by(PAPER), grams=gram_table(),
                       lever=joint.LEVER, kilos=joint.PASS, pounds=joint.PASS / .4536, margin=joint.pull() / joint.seat_load(), pulled=joint.pull(), load=joint.seat_load(), over=joint.seat_load("tips"), runs=wrist.RUNS, moves=ceil(joint.GIVES * joint.pull() * 1e-3 * joint.LEVER),
                       blade=P.BLADE_T, thin=P.BLADE_T - .05, thick=P.BLADE_T + .05, wider=.05, more=spring.thicker(.05) - 1., again=AGAIN, tell=TELL)


MINUTES = 5
PAPER = .1      # mm, a sheet for the printer. Kitchen foil has a fifth of that or less


def assembly():
    from . import joint, wrist
    holds = min(joint.allowed().values())
    mark, side = P.MARK * P.PITCH, 1 if P.FIRST == "l" else -1
    long = {n: P.rack_y(h, side)[1] - P.rack_y(h, side)[0] for n, h in P.HANDS.items()}
    short = {n: P.rack_y(h, -side)[1] - P.rack_y(h, -side)[0] for n, h in P.HANDS.items()}
    if side != 1 or any(long[n] <= short[n] for n in long):
        raise ValueError("The page says that the first finger sits on the keeper side and has the long rack")
    names = dict(set3="M3 set screw", button25="M2.5 button head", button3="M3 button head", flat3="M3 countersunk", socket3="M3 socket head", flat5="M5 countersunk", flat6="M6 countersunk",
                 tap2="the servo's own 2x6")
    lengths = lambda x: ", ".join(f"{x[n]:.1f} mm {n}" for n in ("slim", "broad"))
    (_, near), (_, far) = P.FACE_SCREWS
    turn = P.turn(P.BROAD)
    counts, centre = P.ENCODER
    keylist = "Keys: " + ", ".join(f"{names[k]} {v}" for k, v in P.KEYS.items()) + ". Slots hold the nuts."
    return ASSEMBLY.format(keylist=textwrap.fill(keylist, 118, break_on_hyphens=False), long=lengths(long), short=lengths(short), broad=P.rod_length(P.BROAD),
                           slim=P.rod_length(P.SLIM), hidden={1: "one", 2: "two", 3: "all"}[sum(hypot(*h) < P.ROLL_TIP[1] for h in P.SERVO_HOLES)], torque=joint.TORQUE,
                           hole=P.HORN_HOLE, wires=P.SERVO_REAR - PLUG - P.METAL_FRONT, near=near, far=far, proud=P.SKIN + .1 + far - P.SLIM.root, half=mark, mark=2. * mark,
                           first=P.INSERT[0], last=P.INSERT[1], opening=P.BROAD.opening, turn=turn, middle=P.BROAD.opening / 2., centre=centre, shaft=SHAFT,
                           worst=floor(holds), runs=wrist.RUNS, load=joint.seat_load(), over=joint.seat_load("tips"), clean=joint.seat_load("delivered"),
                           opens=joint.opens(joint.tension(.7)), wide=2. * (3.2 + P.SINK), left=P.METAL[2] - P.SINK,
                           drop=floor(min(joint.survives(hit, holds) for hit in joint.HITS)), wheel=P.PALM[0] - P.ROLL_GEAR[1], **{f"id{i}": n for i, n in enumerate(NUMBERS, 1)},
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
