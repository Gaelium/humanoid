# F39i–j · direct pressure sensing and delay at a blocked grip

![Sensing and stop sensitivity](figures/padsense.svg)

Reject this bar inside the current pad. The proposed assembly is
21.7 mm thick and exceeds the available thickness by 5.7 mm.
The 10 kg version falls short of the proposed twofold rating
reserve under eccentric load. The 5 kg version can exceed its
nominal single-axis rating. All 96 configurations retain the
missing multiaxis and wet-service qualifications.

## F39i · separate error from load rating

Use the [supplier drawing](https://cdn-shop.adafruit.com/product-files/4542/C14641+C14642+C14643+datasheet.png)
as a planning hypothesis for both bars. Its local SHA-256 is
`51a7cdd8f7a4f39883541b87b2f12620cf7b10702cf796a8caccce7136830632`.
The [20 kg listing](https://www.adafruit.com/product/4543) links to a
[drawing for 1–10 kg](https://cdn-shop.adafruit.com/product-files/4543/4543_diagram.jpg).
Exclude that higher range pending confirmation. Use the
[supplier sizing suggestion](https://www.adafruit.com/product/4542)
as a screening factor only. It cannot rate a load at an arbitrary angle.

The 75 × 12.7 × 12.7 mm bar has pairs of holes 10 mm apart,
44 mm between the inner pair. The mean attachment at each end
is 27 mm from the center. With a 2 mm contact layer and two
3 mm plates separated from the bar by 0.5 mm stand-offs, a normal
contact at the edge of the 104 mm pad has a 52 mm lever.
Tangential force on the 11.85 mm offset adds another 9.243 mm at
a shear ratio of 0.78. For each N of grip at a projected corner
take the cross product of (X − 151, −11.85, Z) mm with the force
(tₓ, 1, t_z). For independent signs on shear and the three moment
errors maximize the signed sum over the whole tangential disk.
This is exact for the rectangular supports and the stated linear
error model. The pad uses the [F39c](gear.md) projected corners,
excluding round-nose contact beyond X = 176 and flex of the backing.

Primary bending at 36 N corresponds to 81.66 N on the nominal lever.
The rated-to-equivalent ratios are 0.600 and 1.201.
At the [56.92 N spring extreme](cell.md) the equivalent reaches 129.11 N.
The torsional and transverse bending lever bounds are 34.24 and 45.00 mm.
The component maxima need not occur together. Even a larger rated
capacity would not resolve unsupported torsion, reverse bending,
jacket clearance or bending stress at the fasteners.

A rectangular aluminum envelope at an assumed 2.70 g/cm³ gives 32.66 g
per bar before holes, gauges and wiring. Four envelopes total
130.6 g before replacing any core material or mounting plates.
The 65 g compensated face mass is an assumption. Retest mass and
all wrist limits if a sensor is integrated.

## Error over 610 commands

For each design let B bound additive force error and a the
fractional error from shear and moment sensitivity. Even with
exact regulation of the reading to R, possible true load extends
from max(0, (R − B) / (1 + a)) through (R + B) / (1 − a).
The largest admissible B is the minimum over all requests and
both sides of the [previous tolerance band](cell.md). Here a
0.5% assumed residual coefficient gives a = 0.03361.
Use the sum of both absolute shear components and the three
absolute moment errors divided by 27 mm, after subtracting
the calibration moment. The residual coefficient is unmeasured.

| kg | Condition | B (N) | B allowed (N) | 1.07 N range | 2.30 N range | 31.5 N range | Misses /610 | Misses /4 |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 5 | Bench | 0.0986 | 0.1708 | 0.940–1.209 | 2.130–2.482 | 30.380–32.697 | 0 | 0 |
| 5 | Moving | 0.1456 | 0.1708 | 0.894–1.258 | 2.084–2.531 | 30.335–32.746 | 0 | 0 |
| 5 | Warm | 0.2511 | 0.1708 | 0.792–1.367 | 1.982–2.640 | 30.233–32.855 | 11 | 1 |
| 5 | No tare | 0.9065 | 0.1708 | 0.158–2.045 | 1.348–3.318 | 29.599–33.533 | 113 | 2 |
| 10 | Bench | 0.1673 | 0.1708 | 0.873–1.280 | 2.063–2.553 | 30.314–32.769 | 0 | 0 |
| 10 | Moving | 0.2143 | 0.1708 | 0.828–1.329 | 2.018–2.602 | 30.269–32.817 | 6 | 1 |
| 10 | Warm | 0.4251 | 0.1708 | 0.624–1.547 | 1.814–2.820 | 30.065–33.035 | 33 | 2 |
| 10 | No tare | 1.0806 | 0.1708 | 0.000–2.225 | 1.180–3.498 | 29.430–33.714 | 152 | 2 |

The table uses the stepped pad, 0.78 shear ratio and 0.5% residual.
The encoder case has 172 ramp misses but clears all four nominal
loads. Direct sensing can move the failure to the lightest targets.
Across the [whole screen](padsense.csv), 26 envelopes pass the
measurement calculation alone. Worst-case summation assumes
errors can align. It gives no statistical yield. B includes 0.14%
of full scale for bridge and corner effects, 0.02 N reference and
0.01 N electronics targets. Moving adds gravity compensation and
acceleration uncertainty. Warm adds three minutes of creep and
5 °C drift. No tare loses the gravity compensation. Keep the
unverified terms in the [protocol](../paper/experiments.md).

## F39j · when do the loads become unacceptable?

Test all 128 Early variants. A shaft advancing against an already
blocked rack loads the coupling. Add 18 N s/m times speed to its
spring reaction. Solve for the deflection when the sensor can last
reach the threshold, then add speed times assumed stopping delay.
Check the first possible 2.65 mm hard stop. End the elastic model
there. A rigid path can transmit much more load. This optimistic
screen assumes instant arrest after the delay. It excludes impact,
inertia and subsequent controller action. Only 38/120 combinations
remain within both upper bounds at every corner. The pressure test
checks excess force only. No positive grip or power-loss hold follows.

| Reading | N | mm/s | Time to task limit (ms) | Time to 36 N (ms) | 1 ms | 3.125 ms | 5.125 ms | 14.5 ms | 27 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Exact | 2.3 | 4.5 | 14.990 | 236.335 | 2.31 | 2.34 | 2.36 | 2.69 | 4.58 |
| Exact | 2.3 | 15 | 10.335 | 76.475 | 2.34 | 2.42 | 2.50 | 4.86 | 11.13 |
| Exact | 2.3 | 24 | 7.277 | 50.778 | 2.36 | 2.50 | 2.62 | 6.74 | 16.70 |
| Exact | 2.3 | 36 | 4.847 | 36.497 | 2.39 | 2.60 | 2.79 | 9.25 | 24.46 |
| Exact | 31.5 | 4.5 | 20.519 | 29.343 | 31.65 | 31.98 | 32.29 | 33.73 | 35.64 |
| Exact | 31.5 | 15 | 6.154 | 8.800 | 32.01 | 33.10 | 34.12 | 38.90 | Hard |
| Exact | 31.5 | 24 | 3.845 | 5.499 | 32.32 | 34.06 | 35.69 | 43.29 | Hard |
| Exact | 31.5 | 36 | 2.563 | 3.665 | 32.73 | 35.34 | 37.78 | Hard | Hard |
| 5 kg | 2.3 | 4.5 | 0.771 | 217.053 | 2.80 | 3.13 | 3.44 | 4.90 | 6.84 |
| 5 kg | 2.3 | 15 | 0.237 | 65.767 | 3.15 | 4.22 | 5.23 | 9.94 | 16.29 |
| 5 kg | 2.3 | 24 | 1.904 | 44.096 | 2.70 | 3.18 | 4.80 | 12.31 | 22.15 |
| 5 kg | 2.3 | 36 | 1.268 | 32.051 | 2.73 | 2.94 | 3.50 | 14.77 | 29.89 |
| 5 kg | 31.5 | 4.5 | 11.703 | 20.528 | 33.01 | 33.33 | 33.64 | 35.08 | 36.99 |
| 5 kg | 31.5 | 15 | 3.510 | 6.156 | 33.37 | 34.45 | 35.47 | 40.24 | Hard |
| 5 kg | 31.5 | 24 | 2.193 | 3.847 | 33.67 | 35.41 | 37.04 | Hard | Hard |
| 5 kg | 31.5 | 36 | 1.462 | 2.564 | 34.08 | 36.69 | 39.13 | Hard | Hard |
| 10 kg | 2.3 | 4.5 | -5.384 | 215.898 | 2.98 | 3.31 | 3.62 | 5.08 | 7.02 |
| 10 kg | 2.3 | 15 | -1.893 | 64.756 | 3.34 | 4.44 | 5.48 | 10.34 | 16.79 |
| 10 kg | 2.3 | 24 | -1.240 | 40.545 | 3.63 | 5.38 | 7.04 | 14.79 | 25.04 |
| 10 kg | 2.3 | 36 | -0.821 | 29.689 | 2.91 | 4.06 | 6.48 | 17.68 | 32.75 |
| 10 kg | 31.5 | 4.5 | 10.530 | 19.355 | 33.19 | 33.51 | 33.82 | 35.26 | 37.17 |
| 10 kg | 31.5 | 15 | 3.158 | 5.805 | 33.55 | 34.63 | 35.65 | 40.41 | Hard |
| 10 kg | 31.5 | 24 | 1.973 | 3.627 | 33.85 | 35.59 | 37.22 | Hard | Hard |
| 10 kg | 31.5 | 36 | 1.315 | 2.417 | 34.26 | 36.87 | 39.30 | Hard | Hard |

Peak forces are in N. Hard means at least one physical corner
reaches the rigid stop. Negative time means the upper task bound
could already be exceeded at first detection. The two modeled bars
use warm service. The 10 kg case can first read 2.30 N at 2.82 N
true load, above the allowed 2.76 N. At 31.5 N and 15 mm/s, only
3.158 ms remain to the task limit, 5.805 ms to 36 N. With perfect
measurement the same deadlines increase to 6.154 and 8.800 ms.

The [NAU7802 rate register](https://www.nuvoton.com/export/resource-files/en-us--DS_NAU7802_DataSheet_EN_Rev2.7.pdf#page=28)
offers up to 320 samples/s. The [cycle-start description](https://www.nuvoton.com/export/resource-files/en-us--DS_NAU7802_DataSheet_EN_Rev2.7.pdf#page=26)
gives four sample periods for a fresh conversion. The 3.125 ms
sample period and 12.5 ms fresh conversion time do not measure
continuous filter latency. Measure the full signal path including
mux polling, processor and motor. Retain a physical force limit.
Without monitoring, the static spring reaction could already reach
53.65 N at the earliest hard limit or 56.92 N at the latest.
Removing power does not prove relaxation or continued retention.
This model establishes neither overload protection nor a safety rating.

## Incremental cost for both hands

US planning prices checked 2026-12-13 UTC. Keep existing axial
cells, position sensors and contact strips. Choose one bar row.
Give each bar a dedicated converter. A local switch at each palm
addresses the duplicate I²C addresses. Link length, addressing
of the two switches, polling time and bus integrity remain open.

| Item | Qty | Each | Basis | Availability |
|---|---:|---:|---|---|
| [4541 bar 75 mm 5 kg](https://www.adafruit.com/product/4541) | 4 | $3.95 | listed | ordering shown verify at checkout |
| [4542 bar 75 mm 10 kg](https://www.adafruit.com/product/4542) | 4 | $3.95 | listed | ordering shown verify at checkout |
| [4538 dedicated NAU7802 per pad](https://www.adafruit.com/product/4538) | 4 | $5.95 | listed | ordering shown verify at checkout |
| [2717 TCA9548A switch per hand](https://www.adafruit.com/product/2717) | 2 | $6.95 | listed | ordering shown verify at checkout |
| [Two load plates and spacers per pad](https://www.mcmaster.com/) | 4 | $5.00 | estimate | unquoted custom fit |
| [Cable anchors shielding connectors and moisture protection per palm](https://www.digikey.com/) | 2 | $6.00 | estimate | unverified sealing |

This adds $85.50 before tax and $92.34 at 8% tax,
assuming consolidation with existing orders and zero extra freight.
The [pooled economy scenario](../hardware/hand-cost.md) rises from $2,693.06
to $2,785.40. The change includes $32.00 of estimates
before tax. Machining, addressing changes and sealing may cost more.
Use the [item ledger](../hardware/pad_sense.csv) as a rejected
option. Do not add these parts to the recommended machine.

## Minimum next check

Use one spare 10 kg beam on the bench with a light coupon and a
known weight. Compare center and both ends, then vary direction
and add a lateral load. Reverse each load in the dry fixture.
Measure return to zero after 3 minutes and after a temperature
change. For a 1.07 N reading, error over 0.214 N in any condition
already contradicts the light test. Record any load bypass and
stop on binding or damage. Do not power a grip from these bounds.
Compare a thinner force path and a mechanical overload release.

Regenerate with `python -m scripts.pad_report`. [Blocked approaches](loadstop.csv)
include corner counts, worst tolerances, travel to the hard stop and
unbounded force flags. The model is static with a prescribed delay.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [padbridge](configs/padbridge.json) | [1](runs/padbridge.0000.jsonl) | 96 | 0 | 0 | 0 |
| [loadstop](configs/loadstop.json) | [1](runs/loadstop.0000.jsonl) · [2](runs/loadstop.0001.jsonl) | 120 | 38 | 0 | 0 |
