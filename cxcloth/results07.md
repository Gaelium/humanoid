# cxcloth07 · Keeping the traveling pressure band sampled

**Advance stagger12 to a moving-cloth test.** On the same settled
sock and the two recorded hand trajectories, the original spatial
rule cleared 135/264 pressure checks and stagger12 cleared 263/264.
The change gains 128 checks and loses none. The material site count
across the pile rises from 41,883 to 45,645, about 9%. This result
qualifies a numerical method for the next test. Both original pickups
remain failures.

## Why this changes the next experiment

The [rigid replay](results05.md) recovered intermittent force despite
geometric overlap on the inboard pad. At 65 poses the original moving
trial recorded zero inboard load while the stationary reference
exceeded 0.001 N. At **all 65** of those poses the original contact
sites also produced zero on the frozen surface, 37 on R2 and 28 on
R8. Stagger12 missed none. A spatial integration error alone can
produce those dropouts. The comparison does not measure how much
damping or changing shape also contributed in the moving trial.

At the first 4 mm opening, 11.31125 s, the independent stationary
reference gives 14.189 mN on R2 and 22.396 mN on R8. The original
nodes give zero for both. Stagger12 gives 14.310 and 22.496 mN.
The opposing finger remains detached for both ends. Correcting the
inboard load cannot by itself produce an opposing contact.

## All methods

Each radius has 66 positive inboard and 66 detached outboard cases.
The table separates the positives so the detached cases cannot
inflate the apparent gain. Every method passed all 132 detached
cases across the two radii.

| Contact rule | Total sites | R2 positive pass | R8 positive pass | Mean abs. error R2 / R8, mN¹ | Gains / losses² |
|---|---:|---:|---:|---:|---:|
| Original nodes | 41,883 | 2/66 | 1/66 | 14.298 / 18.777 | — |
| Orbit12 | 45,645 | 3/66 | 24/66 | 2.152 / 1.867 | 24 / 0 |
| Aligned12 | 45,645 | 13/66 | 58/66 | 1.307 / 0.668 | 68 / 0 |
| **Stagger12** | **45,645** | **65/66** | **66/66** | **0.201 / 0.170** | **128 / 0** |
| Aligned24 | 50,181 | 65/66 | 66/66 | 0.071 / 0.112 | 128 / 0 |
| Stagger24 | 50,181 | 66/66 | 66/66 | 0.076 / 0.112 | 129 / 0 |
| Aligned48 | 59,253 | 66/66 | 66/66 | 0.064 / 0.107 | 129 / 0 |
| Stagger48 | 59,253 | 66/66 | 66/66 | 0.064 / 0.107 | 129 / 0 |

¹ Scalar normal sum on the positive observations, using all 66 per
end. Qualification also checks the force vector and pressure center.
² Paired pressure checks versus the original nodes over both radii.
These are repeated poses from two trajectories on one layout. They
supply no independent chore trials or reliability interval.

The single stagger12 failure occurred at tick 41,120 on R2. The
transverse pressure center differed by 2.1695 mm against a 2 mm
limit. Its 0.2467 mN scalar error passed narrowly. At the same site
count the aligned rule fails 53 R2 and eight R8 positives. Varying the
position of the fixed material sites across the width recovers most
of those errors. The original orbit rule eliminates complete misses
but falls short on overall accuracy. At higher counts the staggered
layout has little advantage. Aligned24 even has slightly smaller
mean R2 error than stagger24. Retain the larger controls for
convergence checks.

## Scope and audit

[Procedure](protocol07.md), [fixed-site and clipped
operators](material_sites.py) and [analysis](site_replay.py) ran at
`94e9c475ba82413387b41cd401a39c6f7950db5e`. Use the
[full table](results/cxcloth07.csv) for individual failures and
[compact scores](results/cxcloth07.json) for provenance and hashes.
Both original 4 mm pilelift controls use the same settled material
positions. The reference clips each integration ray to the active
pressure band, then integrates the finite endcaps. Doubling the
integration orders changed the largest scalar or resultant by less
than 0.00071 mN. All 264 reference checks passed.

The [registered commands](protocol07.md#reproduction) took 5.89 s
inside the analysis process with 125,688 KiB peak RSS, one CPU and
no GPU. The outer supervisor sampled up to 78 °C and suspended the
process for at least 1.216 s. No dynamics, interventions, physical
measurements or hardware changes. The recorded poses came from the
original reactions. They cannot predict how a new contact rule would
alter the cloth, friction history, arm load or grasp.
