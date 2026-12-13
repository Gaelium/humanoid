# Which part of the 155 mm hand needs more stock?

F40e–k · Unpowered CAD and finite elements. Development only.

Keep the cover cut and add a 0.35 mm layer to the inside of the tab.
The cut alone misses one slide count of drive compliance. The extra
stock brings it below 0.10 mm at both modeled restraints. It clears
the bearing block by only 0.35 mm. Verify that dimension on a loose
part first. A remote load still produces considerable shoe motion.
Keep the web alternatives for the grip comparison.

![Motion under the 36 N screening load](figures/elastic.svg)

## The interference and the fix

The old tab collides with each new blank by 234 mm³.
Relieving 602.7 mm³ leaves 2.15 mm to the rack and
2.00 mm to the block in the cut check. The selected buildup stays
inside the outside envelope. At the nine checked poses, each with
2,080 solid pairs, no interference above 0.001 mm³ was found.
Both covers have 0.40 mm nominal separation and 0.20 mm at the
inward tolerance. Each added land leaves 0.35 mm to the block,
0.50 mm to the rack and 5.85 mm to the rail. These are static
positions. Intermediate motion and tolerance stacks are unverified.

## Screening the load paths

The 0.58 mm results below use the worst of six cases per part.
The margin subtracts the maximum **norm** in the covered band
from the 0.20 mm gap. The modulus lower bound and displacement
changes use both 0.64 and 0.58 mm meshes. Changes compare drive
and covered band separately against the finer result. The stroke
is external work divided by 36 N. It includes remote shoe movement.
The original remains a control because it interferes.

| Solid | Δ g / slide | Drive mm | Margin mm | Stroke mm | Min GPa¹ | Δ mm | Δ relative | Motion and mesh |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Original | +0.000 | 0.09603 | 0.09573 | 0.80163 | 1.9206 | 0.00230 | 3.10% | Pass |
| Cut | -0.747 | 0.10858 | 0.08395 | 0.84754 | 2.1759 | 0.00430 | 4.91% | Miss |
| Tab | -0.577 | 0.08997 | 0.09400 | 0.80955 | 1.8010 | 0.00172 | 2.27% | Pass |
| Web | +0.537 | 0.08568 | 0.10659 | 0.52557 | 1.7135 | 0.00460 | 5.48% | Pass |
| Both | +0.707 | 0.07143 | 0.12808 | 0.50594 | 1.4286 | 0.00171 | 2.68% | Pass |

¹ Linear scale at unchanged geometry and Poisson ratio. For a strictly
positive remaining margin, the limiting modulus must be exceeded.
Both tab and web include the cut. Both together is the heaviest option.
Only the selected reinforcement has the complete assembly check.

The final pair passes the 0.025 mm and 10% displacement tests in
30 of 30 comparisons. A coarse pair can mislead. The local
support mask depends on the actual mesh nodes. On the tab the
finest two local masks contain 373 and 456 nodes, respectively.
This is a change test, with no estimate of error at zero mesh pitch.

## Where the movement occurs

Under the 155 mm load with local fastener restraints, the cut
moves the drive 108.58 µm. Applying a drive-only virtual load gives
7.63, 43.35, 54.72 and 2.89 µm from rack, bridge, web and stem.
These regions carry 0.9%, 8.8%, 55.3%, 35.0% of working strain energy.
Regions are X bands, so added web material beyond 121.4 mm counts
in the stem band. This diagnostic motivated changing both surfaces.

For the selected tab, drive movement of 0.08997 mm accompanies an
equivalent -0.71958 mm at the extended load. The actual seat patch
moves -0.20184 mm in the weighted mean. The extrapolation requires
184.7 and -148.7 N signed nodal totals on the patch to impose the
moment. A joint would have to transmit tension. Screw preload, slip,
contact opening and a flexible pad could change this result substantially.
The two restraint assumptions do not bound those effects.

The selected peak stress rises from 54.2 to 69.4 MPa over the
final pair for this load. Volume-weighted p99 is 8.64 MPa overall and
5.31 MPa in the neck. Largest strain component reaches
3.79%. Singular clamps and the small-strain assumption limit
interpretation. No material strength, durability or wet rating follows.

## Numerical checks and resource cost

144 load cases on 24 primary meshes plus 24 checks on four
reordered meshes. Worst primary balance errors are 6.5e-11 N,
8.4e-09 N mm and 6e-13 relative work error.
The reordered direct solve uses nested dissection. Each repeat has
the same geometry, force and support hashes. Timings include concurrent
jobs and show one slower repeat. One interrupted 0.58 mm original
solve was resumed from the same inputs. Times cover completed solves.

| Case | Direct s | Ordered s | Direct MiB | Ordered MiB | Max Δ mm |
|---|---:|---:|---:|---:|---:|
| original-0800 | 40.83 | 17.39 | 1035 | 678 | 3.7e-13 |
| original-0640 | 576.94 | 45.86 | 2496 | 1275 | 9.2e-14 |
| taper-0800 | 33.97 | 42.41 | 763 | 606 | 2.3e-13 |
| taper-0640 | 168.65 | 44.25 | 2206 | 1186 | 5.3e-13 |

Local compressed meshes and fields for these comparisons total 131.7 MiB.
[Load cases](elastic.csv) · [Adjacent meshes](tab_change.csv) · [Work](tab_work.csv) ·
[Solver repeats](tab_order.csv) · [Compact fields summary](../hardware/fea/results.json) ·
[Assembly checks](../hardware/cad/backed.json) · [Rebuild and bench plan](../hardware/fea/README.md)
