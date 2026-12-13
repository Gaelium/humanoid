# F41b–c · measuring relative motion around the axle

![Reader layout](figures/opposed.svg)

**The revised package fits in the solid model. The
readout is still unqualified.** At 50 µm eccentricity
an opposed pair of triplets on each face reduces
the largest sampled displacement error from 37.04
to 0.57 µm under an idealized optical response. Add
a 0.5% channel uncertainty and the assumed fast timing.
The worst-case bound becomes 21.25 µm. Only 3.75 µm
remains for zero registration, elastic response and
any additional drift. A slower reading fails.

## Measure across the coupling

The actuator winds one plate against a spring drum
that drives the pinion. The dead axle leaves no central
magnet location. A slide encoder would include lost
motion between pinion and rack. Instead place a
reflective annulus on each rotating face. Use two
diametrically opposed sets of three readings per face.
Each set views a pattern at 120° electrical spacing.
Both faces use the same positive rotation in Y–Z.
The input faces backward and the output faces forward.
Compensate for that orientation when assembling them.

Use 10 optical periods per revolution. At the gear pitch
radius of 10 mm, half a period is 3.141593 mm of
equivalent stroke. The [revised stop](early_fit.md)
at 2.70 mm leaves 441.59 µm to a phase wrap. In an
ideal sweep of 78,120 points this uniquely decodes
relative displacement. The [12-period rejection control](optical_wrap.csv)
aliases 2,880 readings by 5.236 mm. The difference
needs a known relative zero. Absolute opening and
the motor turn count cannot be inferred from it.

## What fits

[First solid record](../hardware/cad/optical.json) and
[revised record](../hardware/cad/boards.json) retain all
nine poses of the 64 mm wrap and earlier spring shoulder.
Each has 63 solids and 1,953 pairs per pose. No positive
intersection above 0.001 mm³. Both deliberate 0.58 mm
reader shifts into their labels give 0.40 mm³ overlap.
A separate support check rejects the original stepped
rear shoulder with just 220.57 of 401.50 mm² behind
the film. The new R23.3 mm shoulder supports the whole
annulus. The first front boards left four angled packages
overhanging by 0.00349 mm. Extending their inner edge
by 0.8 mm leaves 0.79651 mm minimum nominal margin there
and 0.60 mm on the rear boards.

The revised neutral assembly was exported, re-imported
and rebuilt twice with identical files. Modeled carried
fixed components rise from 236.2419 to 239.4240 g.
Slide properties stay unchanged. Excluded hardware in
the earlier fit remains excluded. Hub covers, control
board, seals, cable loads and mounting tolerances can
increase that figure. See the [fit notes and rebuild](../hardware/cad/readers.md)
and [incremental budget](../hardware/readout.md).

## Ideal projection and independent bound

![Runout and error budget](figures/opposed_error.svg)

For one group at stationary azimuths αⱼ, model the
normalized AC signal as cos(n(αⱼ − θ)) where n = 10.
Multiply each by exp(i n αⱼ), sum, and scale by 2/3.
The DC term cancels for equal gains. The ideal complex
result is exp(i n θ). Average the two opposing group
outputs. The argument of input times conjugate output,
multiplied by 10,000/n, is the input minus output
displacement in µm. Reverse the sign for the spring
stretch convention. Reject nonfinite readings and
contrast at or below half nominal. That test cannot
detect all plausible reading errors.

The [sampled sweep](optical_sweep.csv) covers every
degree of common rotation and ±2,700 µm in 25 µm
steps. Offset the two centers in opposite directions
along each of 16 bearings per nonzero radius. Use
one zero-offset control and round each reading at
1,536 peak counts in a 12-bit range. The maximum is
over actual sampled pairs. No print noise, delays or
deformation enter these numbers.

| Offset at each face (µm) | One group per face (µm) | Two groups per face (µm) |
|---:|---:|---:|
| 0 | 0.4005 | 0.4005 |
| 25 | 18.9257 | 0.5199 |
| 50 | 37.0390 | 0.5736 |
| 100 | 73.8739 | 0.8720 |

For the [error budget](optical_budget.csv), take arbitrary
bounded offsets at each face. Let u = eccentricity /
21.3 mm. A single observation changes by at most
n asin(u) in normalized AC units. For opposite
readers the mean angle error is at most asin(u²)/2.
This follows from the product of the two bearing
corrections (1 − w)(1 + w) for complex |w| ≤ u.
Their phase difference also attenuates the average.
Using 1 − cos(z) ≤ z²/2 gives a combined normalized
sample error no greater than

`n asin(u²)/2 + (n asin(u))²/2`.

Add a half-count, residual channel error relative
to AC amplitude and the within-face timing error.
For three equally spaced phasors with independent
bounded errors e, the maximum perturbation of the
scaled sum is 4e/3, attained at corners of the
error cube. Thus each phase error is at most
asin(4e/3) if the resulting disk stays inside
the unit circle. Add both contributions in displacement
units. Also add movement since acquisition of each
face at 36 mm/s. This conditional bound assumes
rigid tracks, no clipping, correct zero and no
other systematic error outside the stated budget.

| Age of newer face (µs) | Skew (µs) | Spread each side (µs) | Total (µm) | Remaining (µm) |
|---:|---:|---:|---:|---:|
| 0 | 0 | 0 | 15.01 | 9.99 |
| 70 | 20 | 5 | 21.25 | 3.75 |
| 200 | 50 | 5 | 31.69 | −6.69 |
| 1,070 | 20 | 5 | 93.25 | −68.25 |

These examples use 50 µm offsets and 0.5% residual
per channel. At fast timing the permitted residual
before any further errors is only 0.641%. A negative
allowance in the CSV means no feasible nonnegative
residual. At 100 µm with fast timing and 0.5%, the
bound grows to 23.67 µm. This is a four-load screen
only. Spring hysteresis and direction-dependent error
remain unresolved. It gives no permission to run a
powered hand. The [stored motion study](../design/transmission.md)
still requires a separate physical limitation on stored energy.

## From an ideal signal to a part

The [Vishay VCNT2020 data sheet](https://www.vishay.com/docs/80362/vcnt2020.pdf)
identifies a 940 nm emitter, peak sensitivity near 0.5 mm,
and 10/15 µs typical rise/fall times with 70 µs maxima
under the specified load and current. Those values do
not measure end-to-end delay. The 70, 200 and 1,070 µs
cases here are assumptions. Spot size, near-infrared
contrast, print accuracy, adjacent illumination, wet
contamination, channel gain mismatch, settling and noise
are all uncertain. A readable visible pattern cannot
establish performance. Include a print and aperture
test before selecting this geometry.

Run `python -m scripts.opposed_report` with the local
fit files. For a Git-only check use
`python -m unittest tests.test_opposed`.
