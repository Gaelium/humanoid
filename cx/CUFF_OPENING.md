# cxcloth18 · Bring both fingers close to the cuff before contact

The [recorded edge comparison](../cxcloth/results/cxcloth17_edge.json)
compares the 5.5 and 9.5 mm inboard approaches. Both placed the
lowest midspan point of the two R2 tips within 0.004 mm of the
same height across patterns at 10.2 s. Short gathered into a
7.7 mm pinch. Long ended closed against the other jaw. At the
9.5 mm aim, Long's free edge moved outward 4.8 mm by 10.6 s and
did not come back. Short's edge moved almost as far but came
back during closure. Six of 21 Long edge markers within the
nominal central 64 mm span project beyond the initial middle
layer. None of 19 Short markers do. These are fixed chart
projections. Actual pressure and support can change.

Test one change to reduce the time spent pushing the article
outward before both fingers reach it. Hold the 9.5 mm inboard
aim and set the approach opening to **16 mm**. For a level jaw
with 2 mm radii the outer cylinder center should start 0.5 mm
outside the free edge instead of 10.5 mm. The inner one should
start 19.5 mm inboard. This estimate alone cannot predict contact.
With less travel available to gather material the same change
could destroy a successful grip. Preserve all outcomes.

## Commands

Use the unchanged [cxcloth17](CUFF_REACH.md) pose path, grip
duration, 2.3 N closing effort and 44 mm rise. Change only the
position target sent to the two A slides before closing. Keep the
parked B pair and the starting opening at 36 mm. During Extend
ramp from 36 to 16 mm on A with a cubic smoothstep. During Align,
Descend and Touch keep that target. Use the original force command
from Grip onward. It overrides the A position target throughout
the force-controlled interval. Return the open target to 36 mm
while closing under force. Preserve 36 mm release and withdrawal.
No new gain, motor effort limit, target height, delay, tracking
feedback, model change, attachment or object-dependent choice.
No load, marker, true cloth deformation or trial label may select
an opening. Pose preparation uses the same known initial placement.

## Checks and decision

* Complete both cxcloth17 motions and independent reviews first.
  Authenticate the matching assets, pose path and model. Recompute
  position and force requests, parked hand commands, timings and
  rate against the original servo at 200 Hz on CPU. Bind the whole
  target sequence to each registration. Require the same feasibility,
  exact loaded kernel references and clear contact memory on release.
* New starts only, Long then Short at grip, Long then Short to settle.
  Complete both valid numerical trials even after a lost acquisition
  or inter-pad contact. No replacement or tuning. Preserve the same
  isolated guard, five-minute admissions, supervised CPU feeder,
  full-stage-only adaptive wall rests, resource and stop rules,
  block chain, separate frame and pressure audits, force, transport,
  release and every [original pickup threshold](../cxcloth/protocol09.md).
* Require 296 and 449 verified frames at the two stages, all 34,201
  exchanges, unchanged 12 mm slip maximum, 40 mm rise minimum and
  unchanged 5% raised mass and lower-layer gates. Confirm opening
  against recorded rigid geometry. No credit from contact alone.
  Require two full passes, including a gain on Long, and no loss
  against the shorter lift on Short before further consideration.
  The two patterns cannot estimate population reliability. No
  powered operation, folding or perception claim.
