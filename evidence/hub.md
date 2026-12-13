# Can a pair of stock springs reproduce the grip curve?

![Nominal response and calibration sensitivity](figures/hub.svg)

## F39a · static layout

Eight of 36 nominal combinations pass. None passes every
uncalibrated tolerance case. The closest uses two opposing
LCM055B 05 M springs at 14.55 mm and two LCM080B 02 M
springs at 17.90 mm, with only one from each pair active
per direction. The letter M specifies plated music wire.
The catalog rates for this geometry are 2.24 and 18.38 N/mm.
Keep water away from the assembly. Neither life nor corrosion
resistance has been established.

A pin follows the angle of the input disk relative to the
output disk. Each pin pushes against a flat follower.
At pitch radius R, relative travel x gives θ = x/R. In each
channel, pin radius r gives compression equal to the positive
part of r sin θ minus the tangential gap. Multiply by spring
rate and the arm r(cos θ ± μ sin θ), sum both torques and
divide by 2R to obtain the equivalent reaction per jaw.
The two plungers act on opposite sides. Their torques add
and their side forces oppose. Relative rotation is symmetric.
Nominal μ is zero. The sign changes with sliding direction.
Linear radii come from the small-angle rates. Matched radii
fit the [ideal profile](knee.md) at 2.3 and 36 N, then round
to 0.05 mm before evaluating the same nonlinear law.

The outside radius includes a 4.90 mm channel, 1.5 mm pin
radius, 1 mm follower and 1 mm enclosing web. Free lengths
are 12.50 and 8.00 mm. Use 30 µm equivalent play after
adjustment and 1.545 mm secondary engagement. At each
nominal layout check 128 combinations of ±10% spring rates,
±0.05 mm pin radii, ±15 µm equivalent play error, ±25 µm
secondary setting error and both signs of μ = 0.10. Only
one sign is independent per stroke. Eight nominal passes
are shown below. The [full table](hub.csv) includes both
metals, all misses and all tolerance extrema. A passing row
in the run ledger is a nominal result only.

| Case | Method | LCM055B / 080B | Arms mm | Radius mm | Stroke at 36 N | Max compression % | Corners / 128 |
|---|---|---|---|---:|---:|---:|---:|
| 0 | linear | 04 / 01 | 13.65 / 15.15 | 22.037 | 2.698 | 73.3 | 68 |
| 1 | linear | 04 / 02 | 13.65 / 17.35 | 24.780 | 2.694 | 63.8 | 71 |
| 3 | linear | 05 / 01 | 14.65 / 15.15 | 23.776 | 2.697 | 73.2 | 70 |
| 4 | linear | 05 / 02 | 14.65 / 17.35 | 24.780 | 2.693 | 63.8 | 71 |
| 18 | matched | 04 / 01 | 13.60 / 15.70 | 22.442 | 2.623 | 71.0 | 70 |
| 19 | matched | 04 / 02 | 13.60 / 17.90 | 25.286 | 2.628 | 62.1 | 73 |
| 21 | matched | 05 / 01 | 14.55 / 15.70 | 23.700 | 2.623 | 71.0 | 70 |
| 22 | matched | 05 / 02 | 14.55 / 17.90 | 25.286 | 2.628 | 62.2 | 74 |

Case 22 (hubcell-0022-ed7817d2) reaches 36 N in 2.628 mm
nominally and up to 2.846 mm at the tested corners. Maximum
compression reaches 72.9% of the free-to-solid interval.
At the 3 mm stop there is at least 0.463 mm before solid.
The largest individual pin force, net side load and near
bearing reaction through 36 N are 37.1, 29.8 and 73.4 N.
Using a 91.4 mm load plane and bearing centers at
97.55 and 101.75 mm gives a large overhang multiplier.
For an initial screen compare with half the static rating
(132.4 N). A shielded bearing does not waterproof a hand.
Worst radius 25.356 mm leaves only 0.044 mm
to the provisional radial limit. Verify the swept housing,
mounting plates, spring retention and protruding fasteners.
The calculation omits rack imbalance, rolling friction, impact,
servo bearing capacity, backlash outside the joint and fatigue.

## F39b · calibration of the same cartridges

On each assembly, sweep rising and falling equivalent loads
of 0.8, 1.6, 2.7, 3.1, 6, 14, 24, 30 and 32 N. Use the mean
travel at each point and interpolate to the four other loads.
A measured calibration is represented here by bounded inputs
of ±0.10 N and ±0.015 mm. The response is monotone on each
stroke, and the interpolation weights are nonnegative.
Evaluate both extremes at each score point, including a
further travel error of both signs. Only two cartridges
clear every package and calibrated static check before adding
execution error. The other six still lack stroke or compression
margin at one or more corners. The [calibration table](hub_calibration.csv)
gives geometry misses, all four force ranges and counts.

| Case | Prior | Ideal | Bounded | ±12.5 µm | ±25 µm | ±50 µm | Travel allowance µm |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0 | 68 | 88 | 88 | 88 | 88 | 0 | 25.39 |
| 1 | 71 | 120 | 120 | 120 | 120 | 0 | 25.39 |
| 3 | 70 | 89 | 89 | 89 | 89 | 0 | 25.26 |
| 4 | 71 | 120 | 120 | 120 | 120 | 0 | 25.26 |
| 18 | 70 | 110 | 110 | 110 | 110 | 0 | 25.67 |
| 19 | 73 | 128 | 128 | 128 | 128 | 0 | 25.67 |
| 21 | 70 | 110 | 110 | 110 | 110 | 0 | 25.78 |
| 22 | 74 | 128 | 128 | 128 | 128 | 0 | 25.78 |

All counts are out of 128. Bounded includes gauge error.
Travel allowance only concerns force and excludes any
additional drive, shift or play errors. The selected candidate
is case 22 (hubcal-0007-73cb0626). No corners breach 36 N at the
31.5 N request after calibration even with ±50 µm travel
error. At that uncertainty every corner misses the 1.07
and 20 N precision limits.

| Request | Original N | Calibrated N | ±25 µm N | ±50 µm N | Allowed error µm |
|---|---|---|---|---|---:|
| 1.07 N | 0.94–1.25 | 0.93–1.22 | 0.86–1.28 | 0.80–1.35 | 25.78 |
| 2.3 N | 2.00–2.60 | 2.14–2.47 | 2.08–2.53 | 2.02–2.60 | 112.35 |
| 20 N | 17.06–23.70 | 19.04–21.07 | 18.22–21.92 | 17.41–22.78 | 27.26 |
| 31.5 N | 26.89–36.65 | 30.19–32.91 | 29.41–33.74 | 28.62–34.58 | 52.11 |

The force gates use ±20% at 1.07 and 2.3 N, ±10% at 20
and 31.5 N, plus the 36 N cap. A 100 µm encoder rounding
error can already reach ±50 µm. The motor's 4,096 positions
per turn contribute another 15.34 µm increment at 10 mm
radius. These errors need a dynamic experiment with actual
feedback and independent loads. The tolerance count is a
stress test with assumed bounds, without a probability model.
A static calculation cannot qualify tools or cloth.

## Sources and reproduction

See the Lee Spring [primary](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=128)
and [secondary tables](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=129)
and the [SMB bearing sheet](https://www.smbbearings.com/firebrick/ckeditor/plugins/upload/Uploads/Documents/bearingpdfs/MR126ZZ-miniature-bearing-6x12x4mm.pdf).
Catalog parameters were transcribed for these six parts.
The stainless comparison uses the catalog's 5/6 rate factor.
The provisional 80% compression screen is a project choice.
No catalog life or delivery claim is inferred. The Lee PDF
digest is `4cb16825eab738baea82fc528c6c5af46a4778698c76955c594ad96a6029a436`.

Run `python -m scripts.hub_trials`, then the hubcell batch.
Follow with `python -m scripts.hub_refine`, the hubcal batch
and `python -m scripts.hub_report`. Both use the default
environment. Each table build recalculates the static inputs.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [hubcell](configs/hubcell.json) | [1](runs/hubcell.0000.jsonl) | 36 | 8 | 0 | 0 |
| [hubcal](configs/hubcal.json) | [1](runs/hubcal.0000.jsonl) | 8 | 2 | 0 | 0 |
