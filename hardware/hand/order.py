"""What to print first, how to read the coupons, and how to put a hand together. No arm is needed for any of it.

  python -m hardware.hand.order              the printing order, one page
  python -m hardware.hand.order --assembly   the one order in which the parts go together

export.py writes the same text beside the print files. Nothing on these pages has been tried on a real part.
"""
import argparse

from . import params as P

SETTINGS = dict(printer="Bambu Lab X1, 0.4 mm hardened nozzle", layer_mm=.2, walls=P.WALLS, infill=P.INFILL, infill_pattern="gyroid",
                petg="Bambu PETG HF on the textured plate, dried", tpu="Bambu TPU 95A HF from the outside spool, solid (100 % infill)",
                supports="only where a part says supports: from the build plate only", brim="only where a part gives brim_mm")
SUPPORTS = {"frame", "coupon_frame"}        # the seat of the servo starts 1 mm above the bed
BRIM = 5.
BRIMS = {"toe", "cap", "sleeve", "coupon_toe", *(f"coupon_cap{i}" for i in (1, 2, 3)), *(f"coupon_sleeve{i}" for i in (1, 2, 3, 4))}

PAGE = """PRINTING ORDER FOR THE HAND (simulated home robot, not the AM-ARM200)
Files: work/print/hand/plates_256x256. Tools: caliper, kitchen scales, hex keys, small Phillips screwdriver. You need no arm and no power.

SETTINGS (Bambu Studio)
  Start from "0.20mm Standard", 0.4 mm nozzle. Change: wall loops {walls}, sparse infill {infill:.0%} gyroid. Scale 100 %.
  Each plate is one STL. Right-click it, Split, To objects. Then per object:
    supports ON, "on build plate only": frame and coupon_frame, and nothing else
    brim {brim:.0f} mm: toe, cap, sleeve and their coupons. They stand on a few square millimetres.
  PETG (Bambu PETG HF): textured plate, dry spool. TPU 95A HF: outside spool, not the AMS; infill 100 %.

1. PRINT coupons_petg, THEN coupons_tpu. Dots or notches count the sizes. Let the plate cool before you lift the parts.
   First measure the base of coupon_mesh with the caliper: 44.0 x {mesh:.1f} mm. More than 0.15 mm off: correct the
   slicer's filament shrinkage or flow and print again. No fit below means anything before that.

2. TRY. Type the number into hardware/hand/params.py. The printed parts use the value in brackets now.
   What                          Good                                   Number         Too tight / too loose
   gear n + rack n on the mesh   smallest n that rolls without force    GEAR_PLAY      all bind: trim the first layer with a knife, then .35
     coupon (1, 2, 3)            = .10, .15, .25                        [{play}]          1 rattles: .05
   sleeve in the seats, dots     goes in by hand and stays              SEAT           next larger / next smaller, 0.1 at a time
     = 9.0, 9.1, 9.2             (glue holds it later)                  [{seat}]
   caps 1, 2, 3 on coupon_toe    slides on by hand, bead clicks in      CAP_CLEAR      .3 / keep 0 and glue it
     = 0, .1, .2                                                        [{cap}]
   pocket + face + a spring      moves 3 mm and comes back, no tilt     SLIDE          .20 / .10
                                                                        [{slide}]
   M3 screw in the pocket        bites and holds, plastic stays whole   THREAD3        2.6 / 2.4
                                                                        [{t3}]
   spring 07 upright on scales,  {g07:.0f} to {h07:.0f} g                           E_PETG         {e:.0f} x your grams / {g07:.0f}
     pressed 3 mm, just short    spring 09: {g09:.0f} to {h09:.0f} g                [{e:.0f}]         (same rule with {g09:.0f} for spring 09)
     of its stop
   These need bought parts (parts.csv):
   sleeve 1 to 4 on the 6 mm     runs free, does not rattle             BORE           next larger / next smaller
     tube = 6.1 to 6.4                                                  [{bore}]
   tube in coupon_frame          pushes through and out by hand         ROD_HOLE       +0.1 / -0.1
                                                                        [{hole}]
   servo in coupon_frame         drops in, its screws bite              CASE_CLEAR     .35 / .15
                                                                        [{case}]
   set screws in coupon_horn     horn with four M3x4 goes on flat       HORN           measure the horn's bolt circle radius
                                                                        [{horn}]
   Also in coupon_frame: bearing on its post turns freely, and a rack slides between it and the gear on the servo.
   All good at the bracket values: change nothing and go to 4.

3. NEW FILES after a change (about 3 minutes, from the project folder, with the CAD Python named in export.py):
   python -B -m hardware.hand.export --out <print folder> --bed 256 256 --corner 18 28 --front 15
   Print only the coupon you changed again, then go on.

4. PRINT ONE HAND FIRST: slim_petg_1, slim_petg_2, slim_tpu_1. Put it together (python -m hardware.hand.order --assembly).
   It is good when the fingers slide over the whole {opening:.0f} mm by hand without a tight spot, both toes spring back, and both
   tips are level within 0.5 mm. Only then print the three broad plates.

STOP and ask if a part cracks at a screw, if sleeves move in their seats after gluing, or if a rod cannot be pulled out again.
"""

ASSEMBLY = """ASSEMBLY, the only order that works: the rods cover the screws of the palm, the bearings and the servo.
The servo stays unplugged. Turn the gear by hand. Hold back on plastic threads.

 1. Gear. Turn four M3x4 set screws through the servo horn from behind until 1.5 mm stand out. Press the gear on, hub first.
    Put horn and gear on the servo and clamp both with one M3x8 through the middle of the gear.
 2. Bearings. One 683ZZ on each post of the frame, M3x10 low button head. It must still spin.
 3. Servo. From behind through the {hole:.0f} mm opening, gear first. Three of the servo's own 2x6 screws from the front.
 4. Palm. Four M3 nuts into its outside slots, frame against it, four M3x12 socket screws from the front. The two roll servos go
    in from the front before that, with their own screws from the back. For a trial without a wrist leave them out.
 5. Each finger. A drop of glue in both seats, never on a rod; push the sleeves in to the ledge, flats up or down.
    Spring into the pocket, face on top: M3x8 countersunk in the two holes near the frame, M3x12 in the two others. On the slim
    hand the M3x12 stand out 1 mm. Rack behind the leg with two M2.5x8 low button heads. Stick the soft skin on.
 6. Timing. Turn the gear until its two dots point to the two bearings. Bring one finger in from the front, {mark:.0f} mm between the
    faces ({half:.0f} mm from the middle), so that the dot on its rack meets a dot of the gear. Then the other finger, the same way.
    It goes in anywhere from 80 to 100 mm open, but only at {mark:.0f} mm do the dots meet.
 7. Rods. Four 6 mm tubes, {broad:.0f} mm long for the broad hand and {slim:.0f} mm for the slim one, ends deburred, from the open side. No glue.
 8. Keeper over the open ends, two M3x6 button heads.
 9. Toes. An M3 nut into each slot of the spring, toe on with two M3x8 low button heads, then slide the cap on from the side.
10. Slide the hand open and shut by hand. No tight spot, {opening:.0f} mm at the widest.

To open it: caps, keeper, pull the rods, take the fingers out. Then every other screw is free.
"""


def text():
    low = lambda t: P.K_TIP * P.GIVE * (t / P.BLADE_T)**3 * 1000. / 9.81
    return PAGE.format(walls=P.WALLS, infill=P.INFILL, brim=BRIM, mesh=P.RACK_BACK + P.BEARING_GAP + 17., play=P.GEAR_PLAY, seat=P.SEAT,
                       cap=P.CAP_CLEAR, slide=P.SLIDE, t3=P.THREAD3, bore=P.BORE, hole=P.ROD_HOLE, case=P.CASE_CLEAR, horn=P.HORN[0],
                       e=P.E_PETG, g07=low(.7), h07=1.37 * low(.7), g09=low(.9), h09=1.37 * low(.9), opening=P.BROAD.opening)


def assembly():
    mark = P.MARK * P.PITCH
    return ASSEMBLY.format(hole=P.HORN[2], mark=2. * mark, half=mark, broad=P.rod_length(P.BROAD), slim=P.rod_length(P.SLIM), opening=P.BROAD.opening)


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.order", description=text() + "\n" + assembly(), formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--assembly", action="store_true")
    print(assembly() if ap.parse_args().assembly else text())


if __name__ == "__main__":
    main()
