# F38s · transfer a wet plate through the same guide

![Matched widths](figures/nosearea.svg)

Advance the 14 × 64 mm end to the other chores. At the same
28 mm offset the tip now reaches 4 mm below the nominal plate
tangent. The original 44 mm end stopped 6 mm short. Across
the eight paired M routes, the worst wet drift falls from
10.919 to 0.668 mm. Test the same hardware with cloth and tools
before choosing it for fabrication.

## Motion and contact

Each shape uses two motors, two dish starts, both directions
and two integration rates. Require original success, drive
limits, 2 mm guide clearance, 8 mm drift and at most 1 mm
change across the two rates. The full and 14 × 44 controls
come from [the initial transfers](early.md). The new trials
add 48 motions and preserve 39 interrupted attempts. No new
scene, sensing or autonomy claim.

| Pad (mm) | Operating /16 | Target /16 | Pairs /8 | Worst drift (mm) | Max clock change (mm) | Min guide gap (mm) | Min end share at peak |
|---|---:|---:|---:|---:|---:|---:|---:|
| Full | 16 | 16 | 8 | 0.979 | 0.067 | 7.095 | 34.5% |
| 14 × 44 | 15 | 14 | 5 | 10.919 | 4.276 | 7.132 | 0.0% |
| 8.5 × 44 | 16 | 16 | 7 | 3.750 | 2.343 | 7.281 | 0.0% |
| 14 × 64 | 16 | 16 | 8 | 0.668 | 0.043 | 8.934 | 60.0% |
| 14 × 80 | 16 | 16 | 8 | 0.988 | 0.311 | 6.789 | 59.0% |

The 8.5 mm projection passes all 16 single runs. On route 110,
cases 0 and 24 differ by 2.343 mm. This rules it out under the
same agreement requirement as [the 10 and 12 mm tips](heelspan.md).
Both wider 14 mm tips pass all pairs. Advance the narrower one.
The full pad remains an eligible control.

| Pad | Max load drift (mm) | Max unload drift (mm) | Peak-path max (mm) | Tangential Z at peak (mm) | End active / samples | Impulse share |
|---|---:|---:|---:|---:|---:|---:|
| Full | 0.874 | 0.979 | 2.288 | -0.541 to 0.910 | 2641 / 2641 | 36.6%–42.5% |
| 14 × 44 | 10.919 | 6.569 | 10.761 | 0.919 to 9.519 | 0 / 2643 | 0.0%–0.0% |
| 8.5 × 44 | 3.750 | 2.533 | 4.155 | 0.894 to 3.434 | 0 / 2642 | 0.0%–0.0% |
| 14 × 64 | 0.578 | 0.668 | 1.098 | 0.056 to 0.423 | 2644 / 2644 | 62.0%–64.2% |
| 14 × 80 | 0.573 | 0.988 | 2.069 | -0.532 to 0.537 | 2643 / 2643 | 62.4%–64.0% |

Tangential path integrates the load-weighted magnitude of
relative tangential velocity up to peak drift. Z is the signed
integral along the local vertical. End share counts the short
strip and round cylinder across both jaws. On the full face
it counts the cylinder only. No sampled end drops below the
0.05 N threshold after becoming active. Neither 44 mm end
became active. The 100 ms contact samples cannot exclude
shorter losses. The impulse sums use the finer observer.
For the 64 mm tip the maximum spring load is 35.854 N,
only 0.146 N below the modeled limit.

## Does 65 g fit the envelope?

Use the exact half-cylinder and boxes, counting no overlap.
Assume a 1 mm covering on both long faces and the R8 arc,
leaving the axial ends and step edges bare. Assume 4 g per
finger at −14 mm for mounting. For an illustrative mass
check use [Smooth-Sil 940](https://www.smooth-on.com/products/smooth-sil-940/)
at 1.18 g/cm³ and [PolyLite PETG](https://wiki.polymaker.com/polymaker-products/more-about-our-products/documents/technical-data-sheets/petg-pet/polylite-tm-petg)
at 1.25 g/cm³. Manufacturer data consulted 2026-12-13.
No adhesion, friction, compliance or food-contact claim.

| End | Flat side (mm²) | Envelope (cm³) | Wrap (g) | PETG (g) | Solid fraction | Center shift (mm) |
|---|---:|---:|---:|---:|---:|---:|
| Full | 5200 | 93.66 | 15.16 | 45.84 | 45.4% | -0.506 |
| 14 × 44 | 4840 | 81.86 | 12.65 | 48.35 | 54.4% | -0.498 |
| 8.5 × 44 | 5170 | 87.14 | 13.42 | 47.58 | 50.2% | -0.572 |
| 14 × 64 | 4960 | 85.79 | 13.48 | 47.52 | 51.1% | -0.509 |
| 14 × 80 | 5056 | 88.94 | 14.16 | 46.84 | 48.7% | -0.511 |

Solid fraction includes external walls, ribs and fastener
bosses. Slicer infill alone cannot set it. Flat side is the
available planar face before curvature, not realized contact.
Full uses a bookkeeping split at 14 mm without a physical
seam. Negative shift means toward the palm compared with the
uniform-density model used above. Retest this shift and the
mass distribution. Verify actual force, slip, compression,
wear, fastener retention and cleaning before any load trial.

[Motion data](nosearea.csv) · [Mass assumptions](nosemass.csv) ·
[Geometry](../scripts/pad_mass.py) · [Tests](../tests/test_pad_mass.py).
Rebuild with `python -m scripts.area_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [nosearea](configs/nosearea.json) | [1](runs/nosearea.0000.jsonl) · [2](runs/nosearea.0001.jsonl) · [3](runs/nosearea.0002.jsonl) · [4](runs/nosearea.0003.jsonl) · [5](runs/nosearea.0004.jsonl) · [6](runs/nosearea.0005.jsonl) | 48 | 48 | 0 | 39 |
