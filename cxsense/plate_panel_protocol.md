# cxplate02 · Plate transfer, pad loads and observation rate

The [single-request pilot](cxplate01.md) retained 9 mm/s on two
camera estimates. Its 200 Hz monitor missed the largest native S
load, and slowing the drive slightly increased one peak pad load.
Check whether the same intervention is worth keeping across different
plate geometries and rooms before changing the hand or the dwell.

## Four additional requests

Use all four remaining G8 plate requests in `scenes/sidescan.json` at
checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. These are
development data. Select only the original side-aware S estimator,
one right frame and the unchanged two-hand grip and landing planner
from `9824e719022a6a34198d291a9e92998af14a4aaa` through `cx.frozen`.

| Request | Room | Plate |
|---|---|---|
| nominal | Reference | 210 mm diameter, 25 mm high, 380 g |
| same | Familiar draw | Near-nominal dimensions, dry |
| item | Same familiar draw | Wider, shallower and slicker |
| both | Changed draw with side return | Same changed plate |

Use the original seeds, dimensions, materials and labels. For each
request report the actual diameter, height, mass, friction, base ratio,
surface height, yaw, selected hold, commanded gap and force, arm
branches, wrist landing settings, delay, dropped packets, losses and
timing. The optical controller receives only the inherited input frame
and calibration. Keep the original `sight.brief` boundary and plan with
seed zero. Retain checkpoint and fxsight07 links for each control,
checking image, state, room, rounded clearance, credit and 200 Hz
support peak. Record disagreements explicitly.

Each pair of executions uses copies of one frozen reference.
Execute native (15 mm/s) and slow9 (9 mm/s) with fresh feedback states.
Use `closure.py` and `reactions.py` unmodified from
`93fe29aebb3a0e43397500a82c044256aa4360be`. The only assignment is
the series regulator's speed limit for the first 340 ticks of each
delayed finite grip command. Keep reset, aperture trim, opening, effort,
dwell, trajectory, timing, serial drive, landing feedback and all other
channels fixed. Verify identical motion and configuration hashes,
physical XML, initial state, command prefix before closure and delay
stream within each pair. Count all failures and refusals. Do not swap
in alternate grasps. Eight physical runs maximum.

## Force and time channels

Retain official G8 credit without changing the 200 Hz monitor. Record
the same 4 kHz support and four individual pad reactions and continuous
20 Hz local tapes as cxplate01. Verify all aligned monitor samples and
the trace and tape digests. For each pad report its own peak, time,
aperture of its hand at first positive contact after the delayed closing
command and before release, and at
peak load, and sampled time above 12 N (diagnostic only). Report all
increases per pad relative to its matched native reading, including
increases below the retention limit. A change in the worst pad alone
can hide a load transfer.

For the plate, use summed normal support force less true article weight
after the same 300 ms startup exclusion. Compare the full-rate peak
and its phase, total and longest time above 10 N and area above 10 N.
Measure the contiguous width of the peak at half its height above
weight. Report each hand's full aperture at peak support, when both
pads first carry positive load, the time from simultaneous four-pad
load to planned lift and credited contact within the inherited last
120 ms before lift. Retain the 108 ms acquisition threshold.

**Sampling diagnostic only.** Evaluate 50, 100, 200, 250, 500, 1,000,
2,000 and 4,000 Hz from each original 4 kHz trace without rerunning
physics. For each rate use every integer sample phase. Report minimum,
median and maximum peak across phases, counts of phases detecting a
strict >10 N event, and counts measuring at least 90% of the solver
peak. Compare instantaneous samples with causal rectangular averages
of total load over one period ending on each sample. Use only windows
entirely after startup. Subtract weight and clamp at zero after
averaging. All phases share one trajectory and are not independent
trials. These idealizations cannot establish a physical sensor rate,
filter, contact pressure, material limit or safety qualification.

## Decisions and reproduction

Primary comparison is the worst 4 kHz support excess across the four
additional requests, slow9 versus native. Retain slow9 for independent
tests only if all four official transfers succeed, every slow9 peak
is ≤10 N, at least two individual peaks decrease and the worst peak
falls by at least 1 N. The latter is one tenth of the support gate.
Require no individual pad peak to rise by more than 10% over its own
native peak. Report raw failures, acquisition and drift, paired gains
and losses, descriptive Wilson 95% summaries, and a paired interval
from 10,000 resamples of complete layout groups. The two familiar
draws share a layout. Only two request seeds recur across these
cases. This test cannot establish performance in new homes.

The pilot remains separate. Its stored signals may be analyzed with
the same postprocessor, preserving every original file. Do not use
the pilot to decide this study's outcome. A fresh pilot is optional
only for a reviewer lacking access to those original signals.

Use one assigned CPU under the project storage and thermal guards.
The last command optionally analyzes the local pilot. Keep CUDA
disabled. Use `resume` only after a supported interruption with
matching source.

```sh
python -m cx.cool cxsense.plate_panel run
python -m cx.cool cxsense.plate_panel report
python -m cx.cool cxsense.plate_panel csv
python -m cx.cool cxsense.plate_panel pads
python -m cx.cool cxsense.plate_panel rates
python -m cx.cool cxsense.plate_panel pilot
```
