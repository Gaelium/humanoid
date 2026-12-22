# R2 skin · First service decision

**Start with the local cap in a future material comparison.** It
uses 28.65% of the exchangeable volume of the continuous face,
leaves the original heel alone and has no joint within 12 mm of
the round end's tangent. Keep the continuous face as a control
for snagging at the shoulder. Mechanical retention of either
surface still needs design and physical validation. Compare
smooth low-tack silicone, nitrile rubber and polyurethane as
[specified here](FACES.md). No part or cost is approved.

## Fit and serviceability

[Seven STEP bodies](face-fit.json) were exported and reread.
Both sets of four bodies use one unchanged, common core. The
[section calculation and CAD](faces.py) reproduce the original
1 mm cover to within 0.001 mm³. The largest readback volume
discrepancy was below 0.000001 mm³. All six pairwise combinations
per design had zero solid overlap. A deliberate 0.05 mm shift
of the backing into the substrate produced 41.600 and 265.429 mm³
of overlap respectively. This detects a misplaced attachment
layer. Nominal fit provides no tolerance for excess adhesive.

| Per jaw | Cap | Continuous |
|---|---:|---:|
| Contact material, cm³ | 1.663 | 5.781 |
| Attachment envelope, cm³ | 0.175 | 0.632 |
| Total exchanged, cm³ | 1.838 | 6.414 |
| Extra mass for 0.1 g/cm³ denser exposed material, g | 0.166 | 0.578 |

The current bill already allows a cover. Replacement stock,
backing, surface preparation, lifetime and labor are open. Divide
an actual pack cost by its usable yield once known. Keep changing
density and center of mass out of the controlled contact study.
A later design freeze requires updated slide inertia, installed
dimensions, attachment peel resistance and a measured release.

The dry solid check took 23.32 s including 20.48 s suspended
on one CPU lane, peak 77 °C. Exact CAD operations and STEP
import are necessary to verify that the cover really fits the
archived core. They perform no robot dynamics. The local archive
is `.local/fit/cxskin01/face01/R2-surfaces.zip`, SHA-256
`bfab19c78f9439b253d8d89dac905afe6c3758a3ed1040f7f3d4b7b37e9c4a17`.
Use only an empty measurement sheet outside private storage.

## Which portions could contact the textile?

The [CPU preflight](../../cxcloth/results/cxcloth19_setup.json)
verified both original grip and full reports, reopened both full
449-frame recordings and projected the upper material sites
into the actual strip frame on each loaded side at 25 Hz. Counts
are finger samples, with a 1 mN minimum. Subtract the 2 mm
upper cloth half thickness from the closest distances.

| Original control | Loaded samples | Min heel margin, mm | Min margin to exposed side insert bounds, mm |
|---|---:|---:|---:|
| Revised Short | 263 | 7.554 | 3.175 |
| Revised Long | 80 | 12.699 | 0.878 |

No such sample was within 0.02 mm of either boundary. This
supports prioritizing a cap for these patterns. The side of the
Long insert still needs special attention. Only sampled sites,
a subset of the 4 kHz updates, are covered. No blanket geometry
or actual face friction has been measured here.

Together with the new [loaded operator checks](../../cx/CUFF_FACE.md),
this took 173.79 s under supervision including 153.38 s suspended,
peak 72 °C. The CUDA device was deliberately hidden for the
independent CPU comparison. The hand operator's measured limiting
tangential to normal force ratios were within 0.00000006 of the
two selected inputs. The lower stiffness produced 0.25193 N
instead of 0.31491 N at the same indentation on the Short
control stencil. All four tests unloaded and cleared memory.
This validates the intended perturbations, without certifying
a material, physical holding force or simulated pickup.
