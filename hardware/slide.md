# Can a free slide hold a fraction of a newton?

This is a proposed passive test for an isolated guide. There are
no physical measurements yet. In the [low-force comparison](../evidence/pinport.md)
the two models assign up to a quarter newton differently
even near 1 N. A subthreshold slope could separate them
without a motor. At the same time it tests the combined
assumptions about dry friction, viscous damping and preload.
It cannot identify them separately.

## Where this belongs

1. Measure the existing tools by hand and try the
   [unpowered fit strip](cad/strip.md) first. The strip
   answers a geometry question for about $0.39 in filament.
   It cannot measure friction.
2. If an appropriate captive guide and scale are already
   available, this second test may need no new purchased
   parts. Otherwise defer until a candidate guide is justified.
   The [guide prices](hand-cost.md) are for a pair of hands,
   including a quantity discount on one source. They are
   not quotes for a single sample. Keep the test stand and
   instrumentation in the development budget.
3. A later, separate installed test must measure breakaway,
   seal drag, force buildup and creep with the actual load
   distribution, preload and contact dynamics. A loose
   carriage cannot represent rack side loads, wrist motion
   or tool reaction. No powered tests are proposed here.

## Proposed setup

Use a captive linear guide on a rigid support. Keep the end
catches installed, limit free travel and shield the travel
path. Use a securely retained inert mass on the moving
block. Exclude the springs, motor, cables, gear drag and
external touch. Do not attach weight to printed fit models.
Use a fixed camera normal to the guide and a stationary mm
scale at the marker plane. Check both ends for parallax.
Keep hands clear of the travel path. Do not proceed with
unrestrained parts or if capture, travel or mounting is
uncertain.

Aim for about 111–113 g total translating mass from the
[CAD estimates](../evidence/end64.md). Weigh the translating
assembly including the block. Record its total mass and
error. If the actual mounting method changes preload, label
the setup separately. Do not use a time-lapse recording.
Measure release time and two readings with a common clock.
Use a fixed signed axis along the guide for all readings.

- Use nominal 0°, 5° and 10° for each direction. Positive
  slope means the positive end is lower. Keep the same
  coordinate origin. Level trials are separate after each
  change of direction. Record the actual signed tilt including
  leveling error. Require the entire bounded interval within
  1° of the nominal signed value.
- Start at rest without a push. Read the marker at 0.25 and
  2.25 s after release. Record times from actual timestamps.
  Each timing interval must lie within 50 ms of the target.
  Account for release and frame ambiguity. Include image
  blur, reading, scale error and out-of-plane movement in
  each position bound. Example design targets are 1 g,
  0.1°, 20 ms and 0.15 mm per reading.
- Repeat each condition five times. A visible impact, block
  leaving view or reaching a stop is a `stopped` attempt.
  An invalid release or setup is `rejected`. Preserve those
  rows even if more measurements are made. If the model
  domain is exceeded or a control fails, do not increase
  the slope to obtain a decision.

## Local worksheet

Use a new file per guide and mounting. In the CPU environment
create the blank sheet once, fill it locally and run the reader.

```sh
source scripts/env.sh
python -m scripts.rail_release rail-left.csv --blank
python -m scripts.rail_release rail-left.csv
```

The file lives in ignored `private/`. The generator refuses
to overwrite it. The reader prints all 30 results locally.
The first three columns are condition keys. Leave them
unchanged. Set state to `read` for a valid measurement.
Use `pending`, `rejected` or `stopped` otherwise. Enter
all ten numeric fields for a reading. Errors are positive
absolute bounds in the stated units. Keep the local source
video, calibration, mounting details and rejection reasons
with the private sheet. Do not upload these artifacts.

| Inputs | Meaning |
|---|---|
| `mass_g`, `mass_error_g` | Total moving mass, error per weighing in g |
| `angle_deg`, `angle_error_deg` | Signed tilt and error in degrees |
| `t0_s`, `t1_s`, `time_error_s` | Actual first and second frame times, error per frame in s |
| `x0_mm`, `x1_mm`, `position_error_mm` | Signed positions, error per reading in mm |

## How to read the result

The hard rule predicts zero travel if the full gravity
component interval stays below 0.28 N in magnitude. This
is a model assumption. The second rule uses the
[continuous response](../evidence/tilt.md) with nominal
damping and impedance. Travel increases in magnitude with
mass for a fixed nonzero tilt. The decay rate decreases
with mass, increasing the integral of the positive velocity
response. Travel also increases with absolute angle and
with the observation interval. Evaluate all interval corners
and include zero on a sign crossing. Worst-case displacement
error uses the sum of both position errors. None of these
intervals covers release impulses or unmodeled physics.

Both level series must be complete and each observed interval
must include zero. Each incline result requires all five
readings. `excluded high` means every observed interval is
above the predicted one, `excluded low` means every interval
is below. `overlap` and `mixed` are inconclusive. A model
excluded at even one valid condition needs revision. If both
are excluded, preserve the result and measure the actual
force–velocity curve before further grip claims. No outcome
qualifies a loaded hand or authorizes actuation.
