# Long cuff with a softer high-friction fingertip

**Acquisition passed.** On the same Long cuff, making the contact more compliant preserved every opposed grip check without picking up the lower article. Both face laws passed. The softer surface showed lower peak forces and slightly more space to the exposed edges in the sampled poses. The comparison ends before lifting. Retain the original broad R2 hand and the registered friction-only full motion as the next transfer test.

The [registration](../cx/CUFF_COMBINED.md) changed only the effective normal stiffness from 50 to 40 MN/m³ at μ = 0.975, keeping the 2.3 N effort, 36 mm opening, 5.5 mm aim and geometry fixed. The previously completed [friction-only acquisition](results/cxcloth19_friclong_grip_audit.json) is the paired comparator. It was not repeated.

| Measurement | Friction only | Friction and compliance |
|---|---:|---:|
| Opposed checks at 50 mN | 480/480 | 480/480 |
| Peak lower load | 0 N | 0 N |
| Jaw peaks in recorded order | 2.601, 2.621 N | 2.455, 2.468 N |
| Loaded pad observations | 74 | 74 |
| Minimum heel clearance | 5.805 mm | 6.512 mm |
| Minimum insert-end clearance | 7.089 mm | 7.279 mm |
| Near heel or insert end at 0.02 mm | 0 | 0 |
| Monitor events | 0 | 0 |

The [two-step CPU control](results/cxcloth20_setup.json) checked the actual 47,741-site stencil. In the saturated control 256 sites loaded, normal force was 0.8000 of the comparator and traction divided by normal force was 0.974999976. The contact memory cleared on separation. The [separate reader](results/cxcloth20_combinedlong_grip_audit.json) verified all 296 frames at 25 Hz against the [raw result](results/cxcloth20_combinedlong_grip.json). It took 57.39 s after a separate five-minute admission. CPU package peak was 62 °C.

No acquisition advantage was established. A one-grip comparison cannot establish repeatability, the 12 mm material-slip requirement, retention, release, a material coefficient or a build change. The physical blanket observation is partial lift under unknown force. It does not measure slip. Keep the [K5 checks](../cxreal/CLOTH_SERVO.md) open.

## Measured operation on 21 December 2026 UTC

One [bounded isolated run](results/cxcloth20_combinedlong_grip_jobs.json) completed 49 blocks and 9,682 coupled exchanges at fixed 1:7. The worker completed 580,920 new shell substeps with no replay. All 50 complete fresh minutes, the final rolling windows and the full-run checks passed. CPU package peak was 75 °C and p95 was 54 °C. The busiest monitored CPU lane reached 58 °C. The GPU reached 49 °C with at least 7,244 MiB free. No counter changed. The maximum supervisor gap was 0.0922 s.

| Elapsed interval | Seconds | New substeps/s |
|---|---:|---:|
| Fresh physics including rests | 3,035.84 | 191.35 |
| Successful worker including setup and maintenance hold | 3,304.98 | 175.77 |
| Including successful admission | 3,605.05 | 161.14 |

The [PID samples](results/cxcloth20_combinedlong_grip_usage.json) recorded mean 3.13% SM and maximum 6% across 1,613 reports. Peak worker memory was 192 MiB. The largest fresh reporting gap was 8.60 s. The full worker gap of 264.28 s includes setup and a maintenance hold before fresh work. Every complete fresh minute and each final rolling minute had a positive worker reading. These are sampled process readings, with no desktop utilization credited.

An earlier admission ended after 30.04 s when the observer exceeded its 1.2% CPU budget. It produced no worker, physics or qualification time. It remains an additional scheduling cost outside the table. After optimizing sensor reads, the next admission measured its own five full minutes under the same limits. Only the completed run counts.
