# cxrefresh01 · Recheck the worktop before dispatch

The frozen S planner needed 34.086 s on one [camera-guided mug](cxview02.md).
The [plate study](cxplate01.md) showed that even very small changes
in estimated contact geometry can matter. A second frame after planning
could flag an outdated plan while the robot is still stowed. Test this
inexpensive intervention first. A pause requests a new assessment.
A pass only leaves the original decision unchanged. No motion, replanning,
safety qualification or task credit is part of this study.

## Frozen inputs

Use the public checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`,
`scenes/sightmove.json`, all eight ordinary worktop categories cup, mug,
bowl, plate, spoon, block, scrubber and palmbrush. Keep the five requests
per category, lighting, fixed single right post and chassis at rest.
Verify each original image, initial state and room against the public
checkpoint. Use the original right depth frame R and a new R2 draw
from [cxview01](protocol.md) with the same mount errors and independent
range noise and dropout. Here R2 means a later frame from the same
stationary pose. Slot order has no effect on a static raycast.
Save the nine unique synthetic depth arrays per request in a private
local binary file. Verify the archive and image digests before analysis.
This permits exact reuse across CPU and GPU software versions. No
scene parameters, labels or filenames enter a camera decision.

| Final observation | Physical scene when observed | Assumed at dispatch |
|---|---|---|
| repeat | Unchanged, new noise and dropout | Unchanged |
| forward | Target moves +20 mm in chassis X | As observed |
| lateral | Target moves −20 mm in chassis Y | As observed |
| can | Add a 58 mm diameter, 124 mm tall canister 210 mm toward −Y from target center | As observed |
| dusk | Unchanged, low-light holes | Unchanged |
| glare | Unchanged, missing and biased returns | Unchanged |
| drift | Unchanged, shifted calibration | Unchanged |
| outage | Unchanged, entire depth image zero | Unchanged |
| late_lateral | Identical to repeat | Target moves −20 mm in Y after the check |
| late_can | Identical to repeat | Canister appears after the check |

A 20 mm shift is twice the inherited center tolerance. Test two
directions separately. Canister size and rendering are inherited
from `home_room.furnishing`. Preserve existing obstacles in absolute
coordinates. Check support and initial separation of changed objects
from other clutter. Dusk, glare and drift use exactly the amplitudes
in the [optical protocol](protocol.md), applied only to R2. Late cases
share the actual repeated image and decisions. They are counterfactual
orderings with no modeled motion time between endpoints. They expose
the unobservable interval including depth processing and command
dispatch. Never attribute a repeat false positive to detecting a late
change. No independent sample credit for these aliases.

## Rules fixed before scoring

Compute the first S estimate from task, camera calibration and depth.
Separate upstream refusals. In the primary comparison condition on
frames permitting an original S estimate. No assertion that a motion
planner would accept that estimate. Also retain the direct observations
for the full forty-case panel. No camera method receives labels, scene
geometry, scenario, seed, timing, an event mask, the new target position
or future information. One new exposure maximum, no compensation for a
moving base.

- **N** keeps the old estimate without a check.
- **F** fits S again. Compare centers in the original chassis frame,
  ignoring changes in the recommended parking position. Pause on a
  change over 10 mm XY, 5 mm surface height, 5 mm span, 6 mm article
  height, or 6° axial angle for long objects. Pause on a changed side
  set, a side plane displacement over 5 mm or loss of one-to-one
  correspondence of observed neighbors within 15 mm XY and 10 mm
  vertical. Failure of either fit returns unknown.
- **D** compares depth directly, using only two calibrated images.
  Select former returns in a fixed chassis crop 0.373–1.83 m forward,
  within ±0.55 m laterally and 0.365–1.623 m high. Pause as unknown
  with fewer than 1,200 paired returns, retention below 80%, or at least
  31 former returns lost in any 7 × 7 window. Missing comparable patches
  or a different calibration also produce an unknown pause. Treat depths
  outside (0, 3,000] mm as missing. Unknown values never
  count as free space or as a measured geometric change.
- On valid paired returns divide signed depth differences by their
  nominal joint noise. A frame at optical range z metres contributes
  variance `[1.2 (0.5 + 0.5 z²)]² + 1/12` in mm² including integer
  quantization. Clip each normalized difference to ±4. Sum in every
  5 × 5 window with at least 15 pairs. Divide by the square root of the
  pair count and pause for a maximum absolute score above 8. This
  requires several coherent returns and bounds individual outliers.
  It is an engineering threshold, with no probabilistic interpretation
  for correlated artifacts. When coverage fails, its unknown pause
  takes priority over the window score.
- **V** pauses if either F or D pauses. Label an explicit observed
  difference in either detector as changed, otherwise a failed check
  as unknown. Keep separate latency for each input.

## Outcomes and gate

Tabulate changed, unknown and unflagged separately for each policy and
condition, including the original S refusals. For a visible change only
an explicit change counts as detected. An unknown pause prevents an
immediate dispatch but receives no detection credit. For unchanged scenes
count every pause as a cost, including justifiable uncertainty on degraded
inputs. Record false changes separately. For late cases all 40 changes
are intrinsically unobserved. Report how many would be left unflagged
on the S-eligible set. No extrapolation to risk of contact or injury.

The primary candidate D advances only to a nominal stationary action
stress test if at least 35 original S estimates are available, at least
90% of eligible changes are explicitly detected in **each** visible
change group, every outage produces an unknown pause, the repeat pause
rate is at most 5%, and the 95th percentile D CPU cost is at most 50 ms
across unique second-frame cases. Include both CPU and wall times.
Exclude raycasting, sensor exposure, transfer, depth computation and
the original S fit from this processing budget. Record the cost of
the first fit separately. Report nuisance performance, especially
false changes, outside this nominal decision. V and F are diagnostics.

Report Wilson 95% descriptions per primary fraction, matched gains and
losses relative to F with 10,000 resamples of intact task groups.
Repeated conditions reuse two seeds and fixed rooms. These intervals
describe the panel only. Exclude aliases from timing and sample counts.
Run under the shared single-CPU storage and thermal guards with CUDA
off. Use `resume` only after a supported interruption with identical
source and protocol.

```sh
python -m cx.cool cxsense.refresh run
python -m cx.cool cxsense.refresh report
python -m cx.cool cxsense.refresh csv
```
