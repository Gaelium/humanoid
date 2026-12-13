# Sizing the slide and fitting the gear pair

![Combined load and running clearance](figures/gear.svg)

## F39c · one guide per moving jaw

The MGN9H block and a 100 mm rail per side are the only
combination to pass all six load and space screens. The
longer 12H handles larger moments but leaves only 0.10 mm
at the rail ends. No candidate preserves the initial 11 mm
front web. The 9H leaves 4.6 mm. Two blocks and two
rails add up to 128 g per hand.
The front linkage and all other moving parts still count.

| Size | Passed | Worst margin | Guide pair (g) | End (mm) | Web (mm) |
|---|---:|---:|---:|---:|---:|
| MGN7C | 0/6 | 0.406 | 64 | 11.45 | 6.6 |
| MGN7H | 0/6 | 0.679 | 74 | 7.30 | 6.6 |
| MGN9C | 0/6 | 1.037 | 108 | 8.05 | 4.6 |
| MGN9H | 6/6 | 2.306 | 128 | 2.55 | 4.6 |
| MGN12C | 0/6 | 1.991 | 198 | 5.45 | 1.6 |
| MGN12H | 0/6 | 4.431 | 238 | 0.10 | 1.6 |
| MGW7C | 0/6 | 1.075 | 142 | 6.90 | 5.6 |
| MGW7H | 0/6 | 2.129 | 160 | 2.00 | 5.6 |

At 36 N normal and up to 30.6 N tangential per jaw the
three independent moment peaks on the selected slide are
2.50, 2.89 and 2.81 N m about X, Y and Z. The worst
simultaneous normalized sum is 0.434, above the 1/3 limit
for a tripled reaction. This rejects the impact screen.
The nominal margin is the reciprocal of that sum. Apply
each of the 32 sign choices to the normalized force and
moment vector. For each, maximize the linear form on the
disk by adding the tangent limit times the Euclidean norm
of its two coefficients. Convexity in each position
coordinate permits testing only corners. This checks a
static design rule. Measured preload, load sharing, shock
and life remain open.

See [HIWIN, printed pp. 88–89](https://s3.amazonaws.com/www.motionusa.com/hiwin/2025/Linear-Guideway-Catalog-2025.pdf#page=91)
for load, moment, mass and envelope inputs. The data refer
to rated products. A different vendor needs separate tests.
Source file digest `b9445d5ada1b19ec0d3fd1e702a78f45a77b638024a7eed786a6e4b256ee50fc`.

## F39d–e · clearance before calibration

The first screen passed 0/36 when both fit and lost motion
were required. A coarse angular bound rejected one ideal
mesh that clears after refinement. With ±20 µm center
error and ±20 µm combined flank error applied together,
the best refined running pair still has a one-way bound
of 88.03 µm including the hub. The prior 45 µm allowance
cannot be assumed for this mechanism.

| Parent | Phase samples | Pitch gap (µm) | Error (µm) | Min (µm) | Max (µm) | Max + hub (µm) |
|---|---:|---:|---:|---:|---:|---:|
| 18 | 720 | 20 | 0 | 4.545 | 15.526 | 45.526 |
| 18 | 5760 | 20 | 0 | 9.318 | 10.754 | 40.754 |
| 25 | 720 | 60 | 20 | -2.734 | 62.803 | 92.803 |
| 25 | 5760 | 60 | 20 | 2.039 | 58.033 | 88.033 |
| 28 | 720 | 100 | 20 | 17.266 | 82.804 | 112.804 |
| 28 | 5760 | 100 | 20 | 22.039 | 78.033 | 108.033 |

Min and max bound one-way movement at the pitch radius
over a complete pitch, including unsampled phases. The
minimum is a lower bound on room to run. The maximum
is an upper bound on clearance to take up. A reversal
can cross both sides of the gap. Relative to the nearest
sample, allow tip motion 11 Δq/10 vertically, and that
amount plus rack travel Δq horizontally. Here Δq is half
a pitch divided by the phase count. Clip each flank at
the tip plane before bounding horizontal clearance. Apply
this expansion both ways. Bound the root and finite ends
independently. This represents straight polygon segments,
rigid teeth and zero shaft deflection.

The fit coupon uses `toothfit-0028-ff5911ce` and 48 facets per
involute flank. An independent planar intersection test
in the [CAD environment](../hardware/cad/rack_check.py)
verified 12,978 clear positions at nominal and ±25 µm,
and 8,652 intersections at ±100 µm. These are 721 rigid
poses over each of three pitches at the start, middle and
end of travel, two racks and five offsets. They verify
phase and orientation. The certification above also checks
between poses. Neither method tests rubbing or tooth
strength. Preserve case 28 for the assembly. Carry its
extra downstream play into command and contact tests.

## Reproduce

Run `python -m scripts.guide_trials`, `python -m scripts.tooth_trials`
and `python -m scripts.gear_refine`, then the corresponding
batches below. After `bash scripts/cad-setup.sh`, run
`.local/cad/bin/python -m hardware.cad.rack_check` for
the [independent intersections](../hardware/cad/rack_check.json).
Run `python -m scripts.gear_report` for [guides](jawguide.csv),
[teeth](toothfit.csv) and the plot.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [jawguide](configs/jawguide.json) | [1](runs/jawguide.0000.jsonl) | 48 | 6 | 0 | 0 |
| [toothfit](configs/toothfit.json) | [1](runs/toothfit.0000.jsonl) | 36 | 0 | 0 | 0 |
| [gearstep](configs/gearstep.json) | [1](runs/gearstep.0000.jsonl) | 3 | 1 | 0 | 0 |
