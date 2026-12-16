# cxhand02 · can a second guide block save the 36 N grasp?

**Defer the tandem.** The strongest candidate adds about 131 g on hand A
and $379 delivered in a price sensitivity. It still depends on micrometre
alignment, an unverified load split and an unproved screw joint. No change
to the controller, CAD archive, cost baseline or household score. Recheck
the [single guide](hand-fit.md) first with the actual grasp locations,
force peaks and uncertainty. Its projected worst-case 64/48 limit is
31.77 N before overshoot. A software command alone cannot enforce that.

## Reaction check

The [original rule](../../evidence/gear.md) adds absolute transverse forces
and moments divided by their respective static limits. A factor of three
means utilization at most 1/3. Use 36 N normal, the full 30.6 N tangent
disk and the same projected 64 mm heel, 48 mm nose, jaw and tooth extremes
as cxhand01. One MGN9H per slide gives **2.65**. Compare two blocks per
slide on each of two 150 mm rails. Both fit the original 164 mm carrier
width on paper, with the leading screws retained at Y = +6 mm. All inputs
and references below were checked on 2026-12-16 UTC.

| Blocks per slide and spacing | Rail end reserve mm | 65/35 including roll | 65/35, all roll on one | 80/20, all roll on one | 90/10, all roll on one |
|---|---:|---:|---:|---:|---:|
| MGN9C pair, 56 mm | 5.05 | 3.43 | 2.80 | 2.27 | 1.72 |
| MGN9H pair, 50 mm | 2.55 | 5.14 | 4.29 | 3.59 | 2.96 |

These are lower bounds on the **rigid** model's factor without preload.
The split limits each block's share of transverse stiffness. Each contact
distribution is symmetric about its block center and lies inside the
[full block length](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=91).
For unit total stiffness, let V be the weighted sum of within-block
variances. A fraction V / (k₁ k₂ L² + V) of the moment about the stiffness
centroid remains local, with spacing L. [tandem.py](tandem.py) encloses
the centroid and local shares independently. It maximizes the linear
projections over all 32 sign combinations, using the exact disk support.
This accounts for changing grip position and direction. The commercial
block's actual angular stiffness and roll sharing are unknown.

## Alignment and bracket sensitivity

[HIWIN](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=84)
gives MGN9H radial stiffness of 86 or 165 N/µm per block at Z0 and Z1.
With the 80/20 rigid bound, even a 1.4 or 0.7 µm differential mounting
step respectively consumes the remaining conservative allowance when the
force and moment bounds are added. A compliant member changes both preload
and sharing. [tandem_elastic.py](tandem_elastic.py) solves one
[coupled beam element](https://teachbooks.tudelft.nl/computational-modelling/structural_linear/euler_bernouilli.html)
with translations and slopes at both blocks. It places the load at the
front block and a height error at the rear. Assume equal radial and lateral
stiffness, uniform contact over 29.9 mm of metal and all roll on one block.

| Ribbed member at bolt row | Factor at zero step | Step limit, tripling total | Tripled use at 30 µm | Tripled use at 7 µm plus 4 µm run | Use at 30 µm tripling external load alone |
|---|---:|---:|---:|---:|---:|
| Z0 | 3.77 | 17 µm | 1.19 | 0.91 | 0.90 |
| Z1 | 3.39 | 6.9 µm | 1.62 | 1.09 | 1.07 |

Use above one fails that screen. [Pair height spreads](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=83)
are 30, 15 and 7 µm for C, H and P accuracy, respectively. Adding full
running parallelism in the adverse direction is a sensitivity. Treating
assembly error as a fixed preload changes the Z0 decision. Concentrating
the assumed springs at the metal ends drops the zero-step Z1 factor to
2.99. Neither calculation identifies actual contact locations, nonlinear
clearance, rail and plate compliance, shock, thermal drift or fatigue.

[tandem_web.py](tandem_web.py) screens the trailing 2.6 mm web. At a
drilled section, adding a return flange and rib drops tripled nominal
bending stress from 675 to 70 MPa in a simply supported comparison.
Assume [typical 6061 properties](https://asm.matweb.com/search/SpecificMaterial.asp?bassnum=MA6061T6).
A separate [rectangular torsion](https://ris.utwente.nl/ws/files/6062044/thesis_S_Haanappel.pdf#page=90)
estimate with solid strips in parallel gives 0.39 mm edge motion under
full roll versus 0.40 mm nominal stem clearance. Hole effects, warping
restraint and joint slip are unmodeled. The [reduced M3×5 head](https://belmetric.com/content/A-PDF_Drawings/MSFSH3X5SS.pdf)
leaves only 0.28 mm above the recess, with up to 460 N axial increment
per screw in the tripled rigid screen. The [standard 7.5 mm end distance](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=88)
does not center an eight-hole pattern on 150 mm. Five-millimetre ends,
anti-runoff stops, tap depth and pinion clearance require drawings and
verification. This analytic rejection preceded new CAD or fabrication.

## Cost and repeatability

One A hand uses two [double carriage rail sets](https://www.zyltech.com/zyltech-mgn9-linear-rail-with-single-or-double-carriage-block/)
at the $74.95 family ceiling as a proxy, replacing $30 budgeted. Add
[$112.79 for 6061 stock](https://www.onlinemetals.com/en/buy/aluminum/2-x-3-aluminum-rectangle-bar-6061-t6511-extruded/pid/1190),
[16 reduced screws](https://belmetric.com/m3x0-5-phillips-reduced-flat-head-screw-stainless-jis-b1111/)
and six added anchors at $0.20 each, two optimistic extra shop hours
at $43, 8% tax and $30 freight. The [dry scenario](README.md) rises
to $6,401.17. The price proxy lacks HIWIN ratings, matched precision,
an exact cut price and a delivered quote. The mass estimate includes
90 g more guides, 78 g more brackets and 37 g saved by the trimmed
long-seat pads, before extra anchors and guards.

```bash
python -m hardware.cx_cost.tandem
python -m hardware.cx_cost.tandem_elastic
python -m unittest tests.test_cx_tandem
```
