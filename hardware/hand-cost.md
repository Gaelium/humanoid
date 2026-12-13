# Planning the cost of two compliant hands · 2026-12-13 UTC

The [belt ledger](BOM.md) includes $34 for two jaw sets. Subtract that line once.
Keep the fourteen existing wrist and jaw motors, control contact strips, brake, guard,
fixture and spare sleeve allowances. Add the two hands below. The alternatives change
the guide and bearing suppliers together. They carry the same geometric requirements.
Neither source has verified preload, sealing, hole locations or load ratings for this design.
The price of the calibration electronics is only a placeholder for the sensing function.

| Belt supply | Jaw source | Pair | Added delivered | Total | Above target | Adverse total |
|---|---|---:|---:|---:|---:|---:|
| US stock | Distributor | $320.36 | $334.27 | $2,878.31 | $378.31 | $3,295.67 |
| US stock | Economy | $215.35 | $201.76 | $2,745.80 | $245.80 | $3,163.16 |
| Pooled | Distributor | $320.36 | $334.27 | $2,825.57 | $325.57 | $3,242.93 |
| Pooled | Economy | $215.35 | $201.76 | $2,693.06 | $193.06 | $3,110.42 |

Even the pooled belt at $2,491.30 has only $36.59 of pre-tax
jaw scope left once the $34 credit and $5.90 extra shipping are included.
The less expensive rail set alone is $59.76. Substituting guides and
bearings saves $132.51 delivered, conditional on equal fit and drag.
Estimated merchandise in the lower total comes to $1,268.00.
There is no qualified within-target configuration. Recovering the difference would
require changes outside the rail purchase, even with free guide stock.
Keep the lower source as a fit and drag test, with no credit for catalog load ratings.

## Incremental merchandise for the pair

| Component | Qty | Each | Extended | Basis | Availability |
|---|---:|---:|---:|---|---|
| [MP-LR9-100 rail 100 mm and MGN9H carriage](https://abra-electronics.com/3d-printers-en/linear-movement/linear-rails/mgn/mp-lr9-100.html) | 4 | $32.95 | $131.80 | listed | delivery in 2 to 3 weeks per seller |
| [MR126 ZZ 6 x 12 x 4 mm VXB 1112-6512](https://vxb.com/products/mr126-zz-ball-bearing-double-shielded-bore-di) | 4 | $9.99 | $39.96 | listed | confirm pack stock and load |
| [LCM055B 05 M 12.5 mm primary](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=128) | 4 | $4.00 | $16.00 | estimate | minimum and price unknown |
| [LCM080B 02 M 8 mm secondary](https://www.leespring.com/sites/default/files/2021-02/compression-springs-lee-spring-us.pdf#page=129) | 4 | $4.00 | $16.00 | estimate | minimum and price unknown |
| [Spine and driver plate blanks per palm](https://www.onlinemetals.com/) | 2 | $6.00 | $12.00 | estimate | cut stock and local finishing needed |
| [Axle dowels spacers retainers rail and skin screws per palm](https://www.mcmaster.com/) | 2 | $7.00 | $14.00 | estimate | shoulder and retention open |
| [Drum rack and shoe fabrication per hand](https://www.xometry.com/) | 2 | $18.00 | $36.00 | estimate | no tolerance or shop quote |
| [Captive float end stops centering springs and sealing per palm](https://www.mcmaster.com/) | 2 | $8.00 | $16.00 | estimate | layout open |
| [Cast grip material per hand](https://www.smooth-on.com/) | 2 | $5.00 | $10.00 | estimate | cure bond and wet service open |
| [AS5048A-HTSP-500 cost reference bare IC](https://www.digikey.com/en/products/detail/ams-osram-usa-inc/as5048a-htsp-500/3188615) | 2 | $8.30 | $16.60 | listed | layout blocked by axle calibration open |
| [Two magnet board cable and mounting kits](https://www.digikey.com/) | 1 | $12.00 | $12.00 | estimate | routing and sealing open |
| [100 mm MGN9H with carriage lot threshold 4](https://www.ebay.com/itm/397972466757) | 4 | $14.94 | $59.76 | listed 4+ tier | seller shows more than ten inspect fit preload and drag |
| [MR126ZZ 6 x 12 x 4 mm pack of ten](https://www.ebay.com/itm/265863214286) | 1 | $6.99 | $6.99 | listed | seller shows more than ten verify price and rating |

The last two rows replace the first two for the economy scenario. Buy quantities
in the model include one ten-pack of bearings with six spares. Spring pricing uses
piece estimates with no known minimum. Links on estimated rows indicate sourcing
channels only. No order was placed. Web listings are cached snapshots. Confirm variant,
availability, full pack prices, fees and destination before using them.

Apply the same 8% merchandise tax, $125 or $150 base freight and adverse case as
in the original estimate. Add $25 assumed freight with distributor parts or the
listed $5.90 shipping for the alternate bearings. The alternate rail tier assumes
free shipping for the listed location. Pool the other lines with existing orders.
Any further minimum, cutting charge, freight or duty is additional. Printed yokes,
stems and cores for both hands need [0.34 kg](../evidence/end64.md) including
a provisional 20% for waste. This leaves 1.66 kg of the shared 2 kg allowance.
Check that against the remaining printed parts. Four covers need about 52.5 g
before waste. The $10 casting allowance is unverified at retail pack sizes.

The [cold fit](cad/README.md) uses solid geometry and assumed material densities.
There is no shop quote for the 0.05 mm follower gap or for loaded gear accuracy.
The encoder magnet conflicts with the shaft. Moving it or adding individual force
sensors could change both cost and control. The [calibration limits](../design/transmission.md)
are unresolved. The $16 contact-strip allowance cannot establish calibrated force.
Bench instruments, prototype reprints and destructive tests are separate development
expenses. Existing wear and replacement caveats apply. Recompute with
`python -m scripts.bom` and `python -m scripts.hand_cost`.
