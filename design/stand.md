# Floor-tool retrieval at the station

This is a complete short handling sequence at a known station. The robot
starts with both hands empty, 90 mm from the assigned grip centers.
The upper grip is on the right. Both arms approach laterally around the
shaft, pinch, lower the handle, drive across a seam, reverse, turn, come
back, straighten the head, stand the tool up, release and retreat.
The two wheel motors also move the platform 190 mm between station and
operating poses. The final state is observed for 2.2 s without hand
support. This does not demonstrate room navigation or area cleaning.

## What has to be true

* The 3.2 kg cordless stick has a cylindrical section centered 850 mm
  along the shaft and another 420 mm lower. The top jaw must reach a
  real continuous trigger. The modeled 40 mm switch slides 3.2 mm on a
  spring. A 2 mm depression is taken as on. The command changes neither
  the head pose nor the prescribed resistance directly. The model assumes
  powered running drag during the stroke and also during parking.
* The 700 g mop uses stations at 970 and 550 mm. Its hinge can swivel.
  During the turn the shaft initially leads the head. Extra base advance
  protects reach. Over 4.4 s of realignment the shaft briefly rotates
  0.63 rad past the nominal direction. Ground contact is maintained with
  4.5 mm downward bias during changes in pitch. This is a displacement
  input, without a direct pad-force controller.
* In the bare case both tools must be stable resting against a forward
  hinge stop of 0.13 rad. Many real tools will lack that ability. The
  assisted case rests near 0.02 rad against a separately supported rail,
  24 mm in diameter at the station midpoint. No detent, anchoring tool
  constraint or magnetic retention. The model does not test resistance
  to a bumped stand. Verify the real unloaded equilibrium and support
  reaction. See the [measurement sheet](measurements.md).
* A 4 mm sharp step caught the flat mop at every tested resistance.
  With a 40 mm floor bevel both storage conditions passed at 2 and 5 N.
  A swivel spring did not improve these counts. Leave it out. This is
  a manually installed floor modification. No slope result transfers
  to an unmodified edge.
* The shaft-only diameter sweep omits nonround grips, motor bodies,
  hose loops, cords and a full-size switch housing. Reconstruct those
  before claiming a fit. The earlier simulated hose crossed the chassis
  hazard region. The current stick test requires a cordless tool.

## Duty

For the self-standing stick at 15 N the working RMS reached 90.6% of an
assumed continuous roll rating. The 20 N case held its trigger and parked
but reached 106.1%. Its slower full-cycle average hid the overload.
Keep 15 N provisional. Even this relies on the assumed motor thermal
envelope and high transient forces on the skids. Rates and duty are
sampled in the simulation. They are not a motor endurance test.

The [table](../evidence/stand.md) separates the two stand conditions,
running resistance and the assisted edge cases. The [source](../robot/stand.py)
extends the [original free-tool experiment](floor.md).

```sh
source scripts/env.sh
python -m robot.run batch stand --dev --workers 4
python -m robot.run replay standfilm-0000-e53e9e56 --capture
python -m robot.run replay moplevel-0006-bc0b7e28
python -m scripts.stand_report
```
