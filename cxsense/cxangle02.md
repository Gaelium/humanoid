# cxangle02 · Recovering visible mugs at arbitrary headings

**Advance the single-frame U estimator to a transfer test.** It recovered
all 23 body-fit refusals from the earlier direct-stem control B and
lost no correct target. It gave 38 correct targets out of 48, refused
ten and accepted no wrong headings. This met the [registered optical
criterion](axis_protocol.md). Actual manipulation remains a separate
[eight-request comparison](transfer_protocol.md).

## What changed

The checkpoint requires a fitted half-turn heading below 0.77 rad in
magnitude (44.118°) for the whole mug to qualify. U removes only that
restriction and keeps B's direct stem test. The audit reproduced each
S estimated room or refusal with the restriction enabled, then recorded
the same candidate fits before changing eligibility. **All 23 common
refusals were caused by the heading restriction.** The other 25
winning components stayed unchanged. For table/−67.5°, the true
folded heading was 41.93° in magnitude but the fitted value was
44.141°, just 0.024° beyond the cutoff.

| Layout, 12 requests each | S | U0 | B | U | Repeat UT | Opposite UV | U gains over B |
|---|---:|---:|---:|---:|---:|---:|---:|
| Table | 2 | 5 | 5 | 11 | 11 | 11 | 6 |
| Bench | 2 | 6 | 3 | 9 | 9 | 11 | 6 |
| Counter | 3 | 7 | 3 | 9 | 9 | 10 | 6 |
| Bar | 1 | 3 | 4 | 9 | 9 | 10 | 5 |
| **Total** | **8** | **21** | **15** | **38** | **38** | **42** | **23** |

A target requires the original pose tolerances and ≤15° directed
heading error. Removing the restriction while retaining S's folded
axis (U0) admitted all 48 body fits but gave 27 wrong headings. Requiring
direct stem evidence gained 21 and lost four correct targets against
U0. U's largest accepted heading error was 2.88°. All ten refusals
occurred at 0° or ±22.5° relative to the ray away from the camera.
No right frame had complete handle occlusion.

U scored 79.17% (Wilson 95% 65.74–88.27%) against 31.25% for B
(19.95–45.33%). The paired increase of 47.92 percentage points had a
conditional layout-mix interval of 43.75–50.00 points. This panel
reuses four development layouts and noise draws, so those intervals
cannot predict outcomes in new homes.

## Cost of another view

U took 28.8 ms median and 38.3 ms 95th percentile CPU time. The wall
95th percentile was 90.8 ms including thermal pauses. On ten ambiguous
stems a repeat recovered none. The opposite post recovered four with
no losses, short of the required five. Its incremental 95th percentile
was 15.2 ms CPU and 287.6 ms wall. The latter plus a 33.3 ms frame
exceeded the 100 ms screen. Keep one camera. The budget excludes
device transfer and depth processing.

All 192 archived S/B/BT/BV controls matched the original decisions
and frame identifiers. [Case data](cxangle02.csv), [all 77 fitted or
rejected components](cxangle02-candidates.csv) and [summary](cxangle02.json)
preserve the measured changes. Registration `66d6b4a`, run
`94e9c475ba82413387b41cd401a39c6f7950db5e`, 2026-12-16 UTC.
One CPU, 23.751 CPU seconds, 49.349 summed case wall seconds,
191,340 KiB peak RSS. No GPU or physical operation. Reproduction
commands are in the [protocol](axis_protocol.md).
