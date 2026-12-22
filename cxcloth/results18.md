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
