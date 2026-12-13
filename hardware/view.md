# One depth camera on the moving base

Use the right post provisionally. It covered 75/75 requested regions
from stow. The [view comparison](../evidence/onboard.md) does not
address visibility during a transfer or in another home. The original
desktop placement studies assumed external cameras at specific chores.

![Right-post placement](../evidence/figures/view_mount.svg)

## Envelope and fit check

The optical origin is 2 mm forward of the chassis origin, 235 mm
to the right and 1,475 mm high. Aim at (873, 74, 807) mm in the
same frame, x forward, y left, z up. Assume a 108 × 34 × 34 mm
package with its front face 8 mm behind the simulated ray origin.
These are collision envelopes. They overlap within a rigid assembly.
The actual sensor dimensions, optical offset, connector position,
mount pattern, weight and calibrated field of view are unknown.

Before printing an adapter, use a paper or cardboard envelope. Mark
the post top at 1,365 mm. Put a 132 mm riser against the post with
the bracket center at (−46, −235, 1,494) mm. Use a dummy envelope
only. Check cable routing down the fixed side of the post and clearance
to the entire counterweight and lift stroke with templates. Reject
interference, a cable crossing moving parts, uncovered pinch locations
or any mount that depends on the cable for retention. Retain a separate
secondary attachment. No physical work or operation has been performed.

Before a physical qualification, measure the intrinsics, depth scale,
camera-to-chassis transform and flex under movement. Use fresh known
lengths at the near and far supports, and compare pose errors and missing
returns with G8. A 0.4 mm simulated spoon clearance is already smaller
than the assumed camera placement errors. Reject blind contact commands.

## Marginal cost · 2026-12-13 US planning allowances

Start from the rounded [outboard estimate](access.md) of $2,766.01.
The existing camera and laptop are supplied. Added parts are included
below. The base machine already budgets local actuator control and radio.
That link has no demonstrated way to capture this camera.

| Configuration | Extra incl. planned tax and freight | Machine | Camera assembly added |
|---|---:|---:|---|
| Right or left post | $11.55 | $2,777.56 | 232 g |
| Center instead | $27.73 | $2,793.74 | 497 g |
| Right post and conditional bridge | $153.05 | $2,919.06 | Bridge mass and draw open |

Use the [stock costs](parts.csv) to allow 132 mm of riser at the
extrusion rate ($89 per 5.6 m), 80 g of print stock at $20/kg, and
$7 for fasteners, clamp, secondary retention and cable restraint.
The center adds 132 mm for the second riser, a 496 mm tie and $5
in fittings. Use 8% tax on merchandise with no assumed extra freight
for pooled frame parts. The assembled camera in the simulation adds
116 g sensor, 47 g seat and restraint, 69 g per riser and 196 g
for the center tie. These are unverified mass allowances.

### Getting images off the robot

One 512 × 384, 16-bit depth frame is 393,216 bytes. The estimator
needs one frame at rest per initial fit. Ten uncompressed updates per
second would require 31.46 Mbit/s before overhead. A static development
connection can test sensing. A trailing cable is unacceptable evidence
of free movement between rooms. Confirm whether the existing depth
camera has a wireless or host requirement. Log frame age, stale data,
loss and timestamps independently of actuator messages.

If a mobile relay is necessary, a conditional cost case follows. The
[Pi 4 product brief](https://pip-assets.raspberrypi.com/categories/545-raspberry-pi-4-model-b/documents/RP-008344-DS-7-raspberry-pi-4-product-brief.pdf)
lists dual-band networking, USB 3 and a 5 V, 3 A supply requirement.
Do not assume the supplied camera supports this host or can draw its
power from the board. No driver installation, test purchase or fit
is implied. An incompatible camera invalidates this option.

| Added item | Qty | USD each | Basis and availability |
|---|---:|---:|---|
| [Raspberry Pi 4B 1 GB SC0192](https://www.pishop.us/product/raspberry-pi-4-model-b-1gb/) | 1 | 35.00 | Listed at PiShop US, stock unconfirmed. Relay only, laptop computes |
| [Official blank 32 GB A2 V30 card](https://www.pishop.us/product-category/raspberry-pi/sd-cards/) | 1 | 19.95 | Listed, availability at checkout unknown |
| [Pololu D24V50F5 regulator](https://www.pololu.com/product/2851) | 1 | 32.95 | Single quantity list, backorders allowed. Candidate, supply verification open |
| Ventilated cover and retention | 1 | 8.00 | Estimate using frame and print stock |
| Protected low-voltage branch, cable and connector | 1 | 12.00 | Estimate, independent of logic supply |
| Appropriate camera cable and relief | 1 | 12.00 | Estimate, confirm actual port and length |

Merchandise $119.90, tax 8%, $12 added freight allowance. Round at
scenario total. Recompute with `python -m scripts.view_cost`. The
onboard relay case is about $419 over target and requires a concrete
benefit before selection. It potentially removes a tether. There is
no measured task gain. Keep the extra board, its power conversion and
mount out of qualified results until driver support, current including
camera startup, transient headroom, heat, mass distribution, duty time,
watchdog isolation and radio behavior have been measured. Retain the
[existing electrical safeguards](BOM.md) and recheck the total load.
