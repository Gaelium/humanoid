# Opposed optical readout · planning cost · 2026-12-13 UTC

This is a packaging candidate. It has no physical
calibration, wet rating or verified bill of materials.
The cheaper [single-chip allowance](hand-cost.md) has
an unresolved axle conflict. Replace both the two
AS5048A parts and their magnet kits, a $28.60 credit.
Keep the original local controller, wrist instrumentation,
pressure strips, guards, brakes and all other items.

| Two hands | Qty | Each | Extension | Basis | Availability |
|---|---:|---:|---:|---|---|
| [VCNT2020 reflective SMD qty 25 for 24 positions](https://www.digikey.com/en/products/detail/vishay-semiconductor-opto-division/VCNT2020/7560297) | 25 | $0.49480 | $12.37 | listed | 32769 shown confirm cut tape |
| [STM32G431CBT6 separate local reader controller](https://www.digikey.com/en/products/detail/stmicroelectronics/STM32G431CBT6/10231567) | 2 | $7.04 | $14.08 | listed | 1882 shown verify pin and ADC availability |
| [Sensor boards and host PCB per hand](https://jlcpcb.com/) | 2 | $6.00 | $12.00 | estimate | panel layout and board quote open |
| [Analog front ends references and protected logic interface per hand](https://www.digikey.com/) | 2 | $9.00 | $18.00 | estimate | sampling and isolation not validated |
| [Local leads connectors securing tabs and optical baffles per hand](https://www.digikey.com/) | 2 | $4.00 | $8.00 | estimate | strain relief open |
| [Matched printed films for two plates per hand](https://www.avery.com/) | 2 | $2.00 | $4.00 | estimate | adhesive and near infrared response unverified |

| Belt | Guides | New sensing | Delivered change | Complete | Over | Adverse |
|---|---|---:|---:|---:|---:|---:|
| US stock | Distributor | $68.45 | $43.04 | $2,921.34 | $421.34 | $3,346.80 |
| US stock | Economy | $68.45 | $43.04 | $2,788.83 | $288.83 | $3,214.29 |
| Pooled | Distributor | $68.45 | $43.04 | $2,868.61 | $368.61 | $3,294.07 |
| Pooled | Economy | $68.45 | $43.04 | $2,736.10 | $236.10 | $3,161.56 |

The quantities and stock are cached distributor listings.
The 25-piece tier costs less than 24 pieces at the ten-piece
rate. Verify the current break and inventory at ordering.
No purchases. One reader controller per wrist is a design
allowance. Reserve 12 analog channels locally per hand.
The [STM32G431CB](https://www.st.com/en/microcontrollers-microprocessors/stm32g431cb.html)
has two fast 12-bit ADCs and a CORDIC unit, which makes
local phase calculation worth testing. ADC throughput
alone cannot establish the number of usable external pins,
source settling time, installed accuracy or control latency.
A final pin map, interlocks, power budget and timing
measurements are outstanding.

Allow for pooled delivery with the electronics at the
same 8% planning tax rate as the [belt ledger](BOM.md).
The adverse case keeps the existing estimate uplift
and freight reserve. Numbers are rounded at display.
Other freight, machining, baffle tooling, analog stages,
interface isolation or order minimums can increase cost.
Prototype characterization, development instruments and
failed builds stay separate. The pair is **$43.04 more**
delivered than the blocked sensor estimate. A bare
[AEDR-9830-102](https://www.digikey.com/en/products/detail/broadcom-limited/AEDR-9830-102/13401264)
was listed at $40.37 with one in stock. Four would cost
$161.48 before code wheels or calibration at that unit rate.
Its [data sheet](https://docs.broadcom.com/doc/AEDR-9830-DS)
describes a 318 lines per inch reader with
interpolation. Incremental motion would still need an
initial reference. There is no fit or price credit for it.

## Proposed measurement chain

For each face, keep both groups of three currents
separate through digitization. Measure bias and
response with a restrained sample at known angles.
Record channel time, clipping, dark reference, amplitude
and the difference between opposing groups. A face
without current validity invalidates the pair.
Reject stale timestamps, clipping, a gap in sampling,
excess mismatch or a failed zero check locally. A
held value cannot be used as fresh force feedback.
No automatic zeroing under load. Validate timestamps
with independent reference instrumentation rather than
the controlling processor's own time base.

The [conditional error budget](../evidence/opposed.md)
does not include all these errors. Keep the [fixed
drive threshold](../design/transmission.md) and independent
passive limitations separate from this observer.
No command path or firmware is enabled. Generate the two
tables from [the schedule](optical.csv) with
`python -m scripts.optical_cost`.
