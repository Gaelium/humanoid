# F43a–c · cut patterns and the first timing rejection

![Panel boundaries and commanded descent](figures/stitch.svg)

**Both two-panel patterns have the intended open boundaries
at both pitches.** A mechanical unit test of the link forces
passes on Warp CPU. The first 16 return plans all exceed
the descent limit. Keep the rejected references separate
from dynamic cloth trials.

## Where the panels connect

| Pattern | Envelope (mm) | Area per side (m²) | Joined (mm) | Openings | Links at 10 / 5 mm |
|---|---:|---:|---:|---:|---:|
| Tee | 320 × 400 | 0.0898 | 900 | 4 | 94 / 184 |
| Pants | 400 × 280 | 0.1016 | 1,360 | 3 | 139 / 275 |

The tee retains an open neck, two sleeves and the lower hem.
The trouser cut retains two ankles and the waist. Each trial
uses two independent membrane charts with self collision.
Massless tensile links along selected edges represent a
distributed seam. Each vertex receives half the length of
each adjacent joined edge. The free link length is the 3 mm
effective spacing. At positive extension the force is the
tributary length times stiffness times the nonnegative part
of extension plus 40 µs times separation velocity. Slack
links carry zero load. No table or hand connection exists.

## Verify implementation, leave calibration open

Eight CPU trials exercise two shapes, pitches and diagonal
phases. Each applies 96 prescribed probes with two directions,
three line stiffnesses, relative speeds up to 0.4 m/s and
extensions between −0.25 and 2 mm. The test compares forces
on the actual seam nodes with a closed-form reference.
Worst normalized error is 0.3049 parts per million, with
a 1 mN denominator floor. All 144 deliberately overextended
probes cross the 1.5 mm diagnostic limit. Each 0.25 mm
static probe at 80 kN/m² returns 20 N/m of sewn line.
The solver also passed an independent energy gradient
and damping sign check. A live 60-step CPU contact test
under gravity starts with a uniform 0.25 mm extension.
It recovers the 0.20 N peak on a 10 mm tributary and
the center of mass follows the discrete gravity update.

These loads verify an implementation. Local stiffness and
thickness are assumptions. Neither adult garment sizes nor
thread failure nor bending of a real seam are established.
See [the design and sources](../design/garments.md).

## Reject the first request before scoring a grasp

The same 36 mm opening and two locations per cut place
the jaws 1 or 48 mm in from the open edge. The revised
return takes 2.0 s, lowering the peak request from
155.34 to 108.74 mm/s under a 120 mm/s limit. At 200 Hz
all corrected commands meet the kinematic screen. The
minimum calculated shoulder reach surplus is
314.2 mm, and the two
rectangular housing envelopes leave 12 or 16 mm between
them. A trajectory check cannot certify arm forces or
contact acquisition. The dynamics comparison is a
separate batch.

## Reproduction

Inspect [the edges](openings.csv), [768 force probes](threadloads.csv)
and [16 motion pairs](hemlift.csv). Run `python -m scripts.stitch_report`
in the native project environment. For CPU link tests use
`source scripts/gpu-env.sh` then
`"$GPU_PYTHON" -m robot.run batch stitchcpu --workers 1`.
The [integrator check](../accelerated/garment_checks.py) uses
the same accelerated lock on CPU.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [stitchcpu](configs/stitchcpu.json) | [1](runs/stitchcpu.0000.jsonl) | 8 | 8 | 0 | 0 |
| [garmentlift](configs/garmentlift.json) | [1](runs/garmentlift.0000.jsonl) | 16 | 0 | 0 | 0 |
