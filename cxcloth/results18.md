# A narrower approach still collides on both garments

The [16 mm opening study](../cx/CUFF_OPENING.md) used the
same 9.5 mm aim and 44 mm programmed rise on the original broad
gripper. The measured approach gaps confirm the commanded change.
Each grip passed 480/480 final bilateral pressure checks with zero
lower article load. Both tripped the collision monitor. That
rules out advancing this setting even if contact persists through
withdrawal. Preserve both trajectories to measure what happened
after closure, with the original limits.

## Acquisition

Each row contains 9,682 exchanges, 580,920 new shell substeps and
296 independently verified frames. SM percentages average reported
worker PID samples during fresh work only. No desktop load enters
the measurement. Gaps in worker utilization remain unmeasured.

| Pattern and audit | Gap, mm | Collision, s | Worker SM / samples | Peak MiB | Fresh steps/s | Fresh / guard / with admission, s | CPU / GPU peak, °C |
|---|---:|---:|---:|---:|---:|---:|---:|
| [Long](results/cxcloth18_openlong_grip_audit.json) | 16.148 | 10.790 | [3.11% / 1,533](results/cxcloth18_openlong_grip_usage.json) | 192 | 190.78 | 3044.90 / 3157.36 / 3457.41 | 78 / 46 |
| [Short](results/cxcloth18_openshort_grip_audit.json) | 16.152 | 10.785 | [3.46% / 1,488](results/cxcloth18_openshort_grip_usage.json) | 192 | 204.78 | 2836.83 / 2947.45 / 3247.47 | 79 / 46 |

Short completed its numerical audit but missed the thermal
qualification at minute 30. Preserve the measurements and withhold
qualification credit. See the [separate full-stage entry](results19.md)
for the required sequence.

## Long · Full motion

**Failed acquisition safety and retention.** The [unchanged
motion](results/cxcloth18_openlong_full.json) kept the collision
at 10.790 s. Both fingers registered load at the end of closure.
That signal was insufficient for pickup. The [independent
audit](results/cxcloth18_openlong_full_audit.json) recovered the
same score from all 449 frames, 172 contiguous blocks and 34,201
exchanges. Paired pressure remained on 648/6,120 carry checks and
0/1,400 hold checks. Pair, lift and slip all failed.

| Measure | Long with 16 mm opening | Requirement |
|---|---:|---:|
| Minimum highest-point rise during hold | 0.046 mm | ≥40 mm |
| Raised mass fraction | 0% | ≥5% |
| Peak tracked patch displacement | 43.462 mm | ≤12 mm |

Peak rise was only 0.143 mm. With the cloth nearly stationary,
the hand moved away from the tracked patch. Keep that displacement
separate from lift height. Lower load and residual load were zero.
Final gap was 35.861 mm with 85.328 mm withdrawal. Unloaded withdrawal
after loss cannot demonstrate a controlled release.

### Cost and qualification

[The job chain](results/cxcloth18_openlong_full_jobs.json) retained
the original 9,682 grip exchanges. The full stage added 24,519
exchanges or 1,471,140 new shell substeps. Fixed 1:7 on both
budgets, no promotions. Fresh timing was 7,521.19 s at 195.60
substeps/s. The worker took 7,718.56 s including restoration and
checks, 190.60/s. With admission it took 8,018.79 s, 183.46/s.
The independent CPU frame reconstruction took 135.47 s after its
own admission and peaked at 63 °C.

**No sustained qualification.** Of 125 complete fresh minutes,
minute 48 reached a package p95 of 72 °C against the 65 °C limit.
Minute 49 had no positive worker SM sample. Keep both vetoes even
though the final five minutes passed. Package peak 81 °C, GPU peak
50 °C, no hardware counter change. The [worker PID
record](results/cxcloth18_openlong_full_usage.json) averaged 3.24%
reported SM over 4,085 fresh samples, peak 6%, longest gap 108.37 s
and peak process allocation 192 MiB including setup. No desktop
activity or inferred utilization fills the gap. The sealed local
review digest is
`b3387786a0a152bf635d746096a841e9297810643b6042ddd24279e60f8c8e2f`.
Keep this result in the comparison. No retry or faster pacing.
