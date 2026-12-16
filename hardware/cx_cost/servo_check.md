# Check the whole servo order before substituting motors

## Decision · 16 December 2026 UTC

Price all fourteen original 12 V servos together first. The
[checkpoint listing](https://www.waveshare.com/st3215-servo.htm?sku=22414)
showed a four-or-more tier of $20.63 in a four-month-old indexed
snapshot. The direct page could not be reopened in this check.
The [model table](https://docs.waveshare.com/ST3215_Servo) distinguishes
the 12 V part. Verify selection of SKU 22414, fourteen available units,
delivery, included horns and the total for the US destination. The
[vendor terms](https://www.waveshare.com/help/shipping-terms.htm)
leave international charges with the buyer. No order was placed.

| Substitute c01 once | Merchandise USD | Evidence and open charges |
|---|---:|---|
| 14 original at $26 | 364.00 | Fable estimate used for the expected case |
| 12 C047 at $22 plus 2 original at $28.34 | 320.68 | Two listings, mixed technical and freight assumptions |
| 14 original at $20.63 | 288.82 | Historical tier still indexed, quantity and landed price unconfirmed |
| 14 C047 at $22 | 308.00 | Arithmetic only, includes unqualified jaw motors |

The [RobotShop US page](https://www.robotshop.com/products/waveshare-30kg-serial-bus-servo-high-precision-torque-w-360-deg-encoder)
still listed $28.34 including tariffs. Its current stock section
showed a restock message without a quantity I could verify. Keep
the prior twelve-unit observation separately. The [Seeed listing](https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html)
showed $22 plus checkout charges. Its accessory list includes two horns,
screws and a lead per servo. Do not budget a second set unless the
actual SKU lacks them or the mechanical design requires a different part.

Both possible Seeed merchandise amounts fit under the vendor's
[advertised US group-order threshold](https://www.seeedstudio.com/blog/2025/04/16/navigating-u-s-tariff-changes-a-makers-essential-guide/).
The service and stock still need checking for this order. No free
freight assumption. Keep the original allowances while comparing
net changes. One of two $26 motor parcels is already assigned to
servos. Do not add full shipping on top of that amount. Reconcile
the domestic parcel with the existing domestic pool. Charge only
incremental freight and uncovered import expense after any applicable
prepayment. No new contingency has been added.

## Sourcing thresholds

The [calculator](servo_check.py) replaces both c01 lines, checks
the count, and recalculates merchandise and tax before rounding.
It holds the [conditional inboard bill](rollup.md) fixed otherwise.
The headroom field gives the largest *additional* charge rounded
to cents that keeps the result strictly below $5,000. A negative
value is a shortfall. None of the scenarios includes unresolved
wet protection, physical commissioning or new geometry. Preserve
the expected cost until delivery and feasibility are demonstrated.

| c01 replacement | Economical dry USD | Expected dry USD | Economical with owner finishing USD | Expected with owner finishing USD |
|---|---:|---:|---:|---:|
| Current inputs for each case | 5,017.86 | 5,256.47 | 4,924.98 | 5,163.59 |
| Original at historical tier | 4,983.45 | 5,175.28 | 4,890.57 | 5,082.40 |
| 12 C047 and 2 original | 5,017.86 | 5,209.69 | 4,924.98 | 5,116.81 |
| 14 C047 | 5,004.17 | 5,195.99 | 4,911.29 | 5,103.11 |

The [order calculations](servo_check.json) show that the historical
tier could save $34.41 against the economical case or $81.19
against the expected case, after the existing tax assumption. The
economical case can absorb only **$16.54** of additional charges
and remain strictly under $5,000. With owner finishing it can absorb
$109.42. Both require the same mechanical fit, safety and reliability
qualifications. Even the cheapest servo order combined with owner
finishing leaves the expected case $82.40 over the target before
additional charges. No new task capability is attributed to pricing.

## A servo's serial rate cannot settle the control comparison

The [C047 data sheet](https://files.seeedstudio.com/products/Feetech/108090003_FEETECH_ST-3215-C047-Datasheet.pdf#page=4)
lists a 12 V, 45 rpm motor under no load, 10 kgf cm rated,
0.9 A rated and 2.7 A stalled. Its half-duplex link supports the
assumed 1 Mbit/s and 8N1 framing. The nominal body dimensions
fit inside the axes of the [bounding box](../cad/servo.json)
after reordering, but offsets, mounting holes, mating splines
and cable exit still need a common drawing and a fit check.
A 0.5° backlash allowance at the servo output spline
corresponds to 5.69 position counts. With [44 teeth driven](../../design/drives.md)
it alone would allow about 0.71, 0.40 and 0.67 mm of arc
per 100 mm of perpendicular lever arm on yaw, pitch and roll
respectively, if fully taken up on reversal. This bound neither
predicts accumulated end-effector error nor validates torque
sharing between two pinions.

The [existing packets](../../evidence/wire.md) leave only 70 µs
per wrist read and 240 µs in the grouped write slot. Jaw slots
leave 90 and 110 µs. The C047 sheet describes an open-loop motor
mode on page 5 and lists a 1 ms position update on page 8. It
does not establish the age of each returned count or the timing
of the duty latch. Sensitivity below adds two *hypothetical*
1 ms delays separately. Both wrists are sampled in parallel.

| Sensor and latch delay added | Ages of six readings at actuation, µs | Later than corresponding stress slot |
|---|---|---:|
| Neither | 2000, 1750, 1500, 1250, 1000, 750 | 0/6 |
| Sensor only | 3000, 2750, 2500, 2250, 2000, 1750 | 3/6 |
| Sensor and latch | 4000, 3750, 3500, 3250, 3000, 2750 | 6/6 |
| Previous stress control | 3500, 3000, 2500, 2000, 1500, 1000 | Reference |

The previous stress solve lengthened serial slots. It did not
bound asynchronous sampling or latch delay even when its total
scheduled delay was longer. Recover measured or documented worst
sensor age, response, jitter, protection behavior and duty application
before claiming equivalence. A wire-time fit alone cannot authorize
a change. Keep both original jaw units in the mixed estimate.
Recompute with `python -B -m hardware.cx_cost.servo_check` and
`python -B -m unittest tests.test_cx_servo_check` in the native
environment under the CPU guard.
