# Dishwasher station

A compact synthetic appliance has a 494 mm wide, 578 mm long door and
510 mm travel on its lower basket. The hinge sits 205 mm above the floor.
The plate source is on a separate 850 mm worktop. The chassis is docked
50 mm forward of the room origin. Both arms remain active throughout
the whole-cycle model. The right hand operates the door, pulls the rack,
transfers the plate, returns the rack and closes the door. The left arm
holds a clearance pose. Motion timing comes from the
[reference program](../robot/cycle.py).

## Compatibility limits

The door is a free counterbalanced panel with a passive closing detent
over the last 0.04 rad. The latch model has no release button. At 14 N m
per radian the return spring defeated the trajectory. The flat panel
has a 28 mm rail. The opening attempt hit the panel at 74.54°. For the
reverse start there was already an overlap. These are failures of this
pose and route. The experiment does not rule out a different approach.

The assisted contact is a 28 mm outboard rotating grip with a small
passive bearing. It extends the pinching position 92 mm past the door's
side. Its 169 mm shaft needs roughly 190 mm clear of that side, plus
clearance for the hand. This can conflict with cabinets and toe kicks.
The bracket in the model is a manual, rigid installation. A real bracket
needs an appliance-specific clamp, retention check and confirmation that
it cannot disturb the seal or panel travel. It is not a tested retrofit.
Do not drill an appliance or rely on these dimensions without measurement.
The lower basket has an exposed 26 mm bar, a rigid 4 kg deck and friction
at a limited prismatic joint. There are no other dishes, hoses, flexible
wires, neighboring racks or realistic cabinet sides. The latch model
only represents a force curve. It does not establish a closed seal.

## Why a V tray

The flat tray allowed the upright disc to roll into its end stop.
Narrower stops moved the failure to a different friction setting.
Two 100 mm long contact faces, each rising about 10.3° from the middle,
use gravity to center the rim. Their upper surfaces meet 2.217 mm below
the nominal 135 mm radius tangent height. This matches the formula
`135 × (sec(0.18) − 1)` in millimeters. Four 8 mm pins keep the plate
upright. A 30 mm clear slot leaves 9 mm each side of the 12 mm disc.
The insert is an idealized solid. A physical part needs drainage, radius
and edge checks and a cleanable finish before contact with dishes.
The V insert is on the tray only. The basket deck stays flat.

Move the gripping center 24 mm above the rim so the jaw overlaps its
top 28 mm while keeping the palm clear. Clear the basket handle vertically
before changing roll. At the new pinch position all 48 paired tests passed.
The largest x error of an unloaded plate after closure was 12.32 mm for
the flat tray. The two ideal planes centered the V tray trials within
0.01 mm in x. That numerical symmetry is not a production tolerance.
Max error in the moving basket was still 13.42 mm against a 15 mm gate.
Address basket centering and stop distance before autonomous qualification.
The maximum absolute lift speed was 164 mm/s. The development screen did
not enforce the later 120 mm/s loaded descent target throughout these
trajectories. Retest the limited route and real bumpy rims before use.

## Reproduction

```sh
source scripts/env.sh
python -m robot.run batch clearbar --dev --workers 2
python -m robot.run replay rackcycle-0016-57165be7
python -m robot.run replay rimheight-0047-85db7065
python -m scripts.appliance_report
```

See [all outcomes](../evidence/appliance.md). In the three recordings
the door grip was present from reset. The two passing recordings are
from the earlier 19 mm pinch, nominal drag and a flat tray. The V tray
result uses the later runs. The camera trials are not counted again.

### Grip travel during unload

With the [sampled drives](../evidence/transfer.md) the
stepped M6 hand and 220 mm disc reach 10.036905 mm in
A, exceeding the 10 mm limit. The plate reaches its V tray.
Vertical travel accounts for 9.620103 mm in plate coordinates
at 68.350 s. The corresponding M and E reach 2.667 and 9.017
mm. All pass the wrist checks. The highest passing load
stroke has just 0.155 mm of margin on drift. Track accumulated
sliding, jaw direction and time under load, repeat at a finer
step and compare pickup depths before changing the pad or
assigning the episode to pose estimation. These are assisted
lower-rack trials with a sleeve, saddle and staged upright
disc. Keep bare wet dishes and varied racks open.

## Early across chores

[Early transfer](../evidence/early.md) leaves 63/64 assisted
loads and unloads inside the operating gates. Only 59/64 meet
8 mm drift. All five misses occur during loading on the
220 mm plate. The full-width face stays below 1.18 mm in
32/32 simulated transfers. At 28 mm above the rim, the 44 mm
wide centered nose ends 6 mm above the tangent in the nominal
pose. Verify actual contact forces over the route. The heel
supports the entire observed normal force at peak drift in
all five misses. Preserve these measurements when testing
a change in the load-bearing area.

The [F38p 10 mm tip](../evidence/heelspan.md) misses
the 1 mm repeatability screen in two of eight clock pairs,
with peak drift below 3.13 mm at either rate. The 12 mm
tip loses two transfers at the finer rate. Measure
early and late contact alongside peak drift. Retain
the full face, which cleared all eight clock pairs.
