# cxcloth17 · Moving one fabric pitch farther in

The [fixed approach](../cx/CUFF_REACH.md) moves both fingers
4 mm farther along the cuff axis and uses a 44 mm lift. It
keeps the original R2 drive and force, material discretization,
contact and scoring thresholds. Both [programs](results/cxcloth17_setup.json)
passed their reference and kernel controls. These are two new
motions on known simulated patterns. They do not replace any
result of [cxcloth15 or cxcloth16](results15.md).

## Contact before the lift

| Measurement | Long | Short |
|---|---:|---:|
| Independent audit | [296 frames](results/cxcloth17_reachlong_grip_audit.json) | [296 frames](results/cxcloth17_reachshort_grip_audit.json) |
| Loaded on both sides in final 120 ms | 480/480 | 480/480 |
| First opposed contact, rigid tick | 45,823 | None |
| Minimum sampling margin, mm | 10.108 | 10.237 |
| Peak rise at front, mm | 1.448 | 7.070 |
| Reaction on lower cloth, N | 0 | 0 |
| Monitor | Collision at 11.455 s | Clear |

**Moving farther in did not solve Long.** Its [outer barrel](results/cxcloth17_reachlong_grip.json)
accumulated 13.47 mm of relative closing travel where the pressure
was resolved. Only 23% of the corresponding impulse on
[Short](results/cxcloth17_reachshort_grip.json) was covered by this
local measurement. Do not interpret the partial integral there as
a total slip distance. Grip contact and the later tracked material
slip are separate quantities.

### What moved before the fingers met?

[The geometric comparison](results/cxcloth17_edge.json) independently
reloaded all 49 authenticated blocks on each of four grip recordings.
It used the original triangle chart and measured cylinder transforms
at 25 Hz. The [reader](../cx/cuff_edge.py) advanced zero dynamics
steps. It took 90.08 s with CPU pacing, including 78.95 s suspended,
peak package 68 °C. Reading the stored coordinates allows a direct
decision about aperture versus changing vertical reach.

| Grasp | Midspan bottom at 10.20 s in mm | Free-edge median position at 10.60 / 11.80 s, mm | Projected gap at 11.80 s, mm |
|---|---:|---:|---:|
| Long 5.5 mm | 8.766 / 8.767 | −5.080 / −6.845 | −0.002 |
| Long 9.5 mm | 8.767 / 8.767 | −4.755 / −4.779 | −0.002 |
| Short 5.5 mm | 8.764 / 8.764 | −5.154 / −2.358 | 7.718 |
| Short 9.5 mm | 8.764 / 8.764 | −4.732 / +0.551 | 7.689 |

Heights use the table plane. Edge positions refer to the original
edge, positive inward, restricted to material vertices in the nominal
central 64 mm. Project the nose centers onto the original closing
axis and subtract both radii. A small negative projection is not
a penetration measurement. The actual contact monitor decides.

The two patterns reached nearly identical tip heights. At 9.5 mm
aim both edges moved outward by almost 5 mm before developing
different motions. The Short edge returned while its two tips
retained a gap. Six of 21 Long edge vertices projected beyond
the initial middle layer by up to 6.97 mm, versus none of 19
on Short. The Long edge also moved downward more at one end.
The projections are static geometric clues. They do not establish
where a flexible layer carried load or explain the failure by
themselves. The [next motion](../cx/CUFF_OPENING.md) reduces the
initial distance to the outside finger while preserving actual
closing effort and the original release opening.

## Full pickup and return · 19 December 2026 UTC

**Short passed. Long failed.** The common approach does not meet
the two-pattern requirement. For Short, the inboard approach
reduced peak tracked displacement by 0.878 mm relative to the
[earlier 44 mm motion](results15.md#follow-up-cxcloth16--one-additional-short-pickup-and-return).
It increased minimum held height by 0.722 mm. This repeat used an
independent new grip on the same known article. No other shape
or pose was evaluated. The two measured quantities have different
references.

| Independent full audit | Paired carry / 6,120 | Paired hold / 1,400 | Minimum held rise, mm | Raised mass ≥25 mm | Peak hand-relative patch slip, mm | Result |
|---|---:|---:|---:|---:|---:|---|
| [Long](results/cxcloth17_reachlong_full_audit.json) | 648 | 0 | 0.026 | 0% | 43.440 | Collision, contact loss, lift and slip |
| [Short](results/cxcloth17_reachshort_full_audit.json) | 6,120 | 1,400 | 50.318 | 24.76% | **10.824** | Pass |

The commanded hand rise was 44 mm on both. Held rise measures the
upper article relative to its pre-grasp position. Slip tracks the
original material patch relative to the tool, including rotation
and deformation. Keep the 12 mm limit. On [Short](results/cxcloth17_reachshort_full.json)
the weaker pad stayed at or above 2.182 N throughout the 350 ms
hold. No lower load was detected. It withdrew 85.165 mm to a
35.995 mm final opening with zero tail load. On
[Long](results/cxcloth17_reachlong_full.json) the deepest observed
inter-pad overlap was 0.05777 mm at 11.46125 s. There was no retained
grasp through hold. Its large tracked displacement includes the
hand moving away from material left behind. An unloaded ending
does not make that a successful release.

### Execution cost and independent review

| Completed device stage | New Warp steps | Useful s | Steps/s | Guard / with admission, s | Worker SM mean / peak | MiB | Peak package / GPU °C |
|---|---:|---:|---:|---:|---:|---:|---:|
| [Long grip continuation](results/cxcloth17_reachlong_grip_usage.json) | 492,000 | 2,576.83 | 190.9 | 2,694.90 / 2,994.96 | 3.01 / 6% | 192 | 75 / 47 |
| [Short grip](results/cxcloth17_reachshort_grip_usage.json) | 580,920 | 2,572.81 | 225.8 | 2,680.90 / 2,980.97 | 3.54 / 6% | 166 | 74 / 47 |
| [Long after grip](results/cxcloth17_reachlong_full_usage.json) | 1,471,140 | 2,017.75 | 729.1 | 2,193.89 / 2,493.96 | 12.24 / 25% | 192 | 79 / 56 |
| [Short after grip](results/cxcloth17_reachshort_full_usage.json) | 1,471,140 | 2,139.42 | 687.6 | 2,332.10 / 2,632.31 | 10.10 / 21% | 166 | 80 / 54 |

The Long continuation excludes 1,482 exchanges already preserved at
the [earlier cutoff](results/cxcloth17_reachlong_grip_jobs.json)
and the intervening [launch stop](results/cxcloth17_reachlong_grip_launch_stop.json).
See the [schedule history](../cx/SCHEDULING.md). Both complete
motions contain 34,201 exchanges, 172 blocks and 449 independently
verified frames each. Replay adds zero new steps. The full stages
passed 33 and 35 loaded minutes. End-to-end rates through admission
were 589.9 and 558.9 fresh steps/s. SM values use PID samples
during useful work only. Long reached the existing 1:1 adaptive
rest schedule at 1,199 steps/s. Short stayed at 1:2 during its
last 18,319 exchanges at 930 steps/s. The hotter package peak on
Short is a reason to keep feedback active.

The independent CPU reads took 10.83 and 10.92 CPU seconds or
96.07 and 97.23 s under pacing, peaks 66 and 72 °C. They reconstruct
the recorded frames, original 4 kHz load history and 200 Hz scalar
checks separately from CUDA. They advance no new dynamics. Keep the
[additional surface comparison](../cx/CUFF_FACE.md) on the
original higher motion to separate contact effects from this
change to the approach.
