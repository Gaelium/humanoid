# Full garment motion after a counter change

19 December 2026 · Registered before motion. Keep [the face study](../cx/CUFF_FACE.md)
and [opening study](../cx/CUFF_OPENING.md) intact. Use the completed
49-block acquisitions. Run fricshort, softshort, wrapshort, friclong,
then openlong and openshort, with independent verification between
runs. A recorded collision stays a failure even if the garment lifts.
Keep the original unaligned 12 mm limit and unloaded separation check.

**Fixed qualification.** The seven earlier isolated full receipts
have a different counter set. Only for these two registered series,
a `fixed7:<grip audit>:<room receipt>` argument to
[the supervisor](../cx/isolated_device.py) allows a full motion at
1:7 wall rest and the original independent 1:7 CPU budget. Require
a sustained isolated GPU grip with worker coverage, 296-frame audit
and subsequent isolated CPU qualification on the same probe epoch.
Revalidate clocks, receipts and caps before and after the five-minute
admission. Preserve every guard. Save all minute records, suppress
every promotion and independently reconstruct the entire schedule.
No terminal reruns or reuse of a stale approval.

Only a qualified isolated **full** receipt and matching independent
449-frame review can enable the original adaptive wall policy. Retain
all full data including an unqualified result. If the guard stops,
review and preserve the prefix before any resumption. Report worker
SM samples, VRAM, fresh shell steps and rates separately from total
elapsed time. No simultaneous workers or new CPU qualification.

## Acquisition · all four grips independently read

Each row contains exactly 9,682 exchanges, 580,920 fresh shell
substeps and 296 verified frames. Both fingers registered pressure
on the upper garment at all 480 final acquisition checks. Peak lower
load was zero in all four. **Compliance alone already failed** the
collision gate at 11.45 s. Keep its remaining lift and release
measurements. No grip alone earns a successful pickup.

| Case and pressure audit | Event | Nearest heel / end, mm | Worker SM mean / samples | Peak MiB | Fresh steps/s | Fresh / guard / with admission, s | CPU / GPU peak, °C |
|---|---|---:|---:|---:|---:|---:|---:|
| [Short, friction](results/cxcloth19_fricshort_grip_audit.json) | Clear | 6.667 / 3.363 | [3.56% / 1,479](results/cxcloth19_fricshort_grip_usage.json) | 192 | 227.83 | 2549.78 / 2657.07 / 2957.13 | 77 / 47 |
| [Short, compliance](results/cxcloth19_softshort_grip_audit.json) | Collision | 13.608 / 3.467 | [3.52% / 1,587](results/cxcloth19_softshort_grip_usage.json) | 192 | 225.61 | 2574.88 / 2682.22 / 2982.35 | 77 / 50 |
| [Short, both](results/cxcloth19_wrapshort_grip_audit.json) | Clear | 6.922 / 3.336 | [3.41% / 1,552](results/cxcloth19_wrapshort_grip_usage.json) | 192 | 219.56 | 2645.78 / 2755.87 / 3055.89 | 76 / 46 |
| [Long, friction](results/cxcloth19_friclong_grip_audit.json) | Clear | 5.805 / 0.756 | [3.01% / 1,833](results/cxcloth19_friclong_grip_usage.json) | 166 | 188.77 | 3077.44 / 3186.19 / 3486.23 | 79 / 46 |

Worker SM means use returned PID samples in the fresh interval.
Sample gaps are unmeasured. The rate includes paced rest within
that interval. Guard time additionally covers setup and teardown.
Each grip has 74 loaded finger frames. No heel or insert end came
within 0.02 mm of a sampled upper cloth site after allowing for
textile thickness. Long approached the insert end most closely.
This supports checking the replaceable cap through lift and
release. It does not yet establish a seam location or a physical
material. Keep the [manual comparison](../hardware/cx_gripper/FACES.md)
qualitative.

## Friction alone on Short · full pass

The [original](results/cxcloth15_short1_full.json) missed only
the slip limit. The [higher-friction trial](results/cxcloth19_fricshort_full.json)
used the **same higher lift**, 5.5 mm aim, 36 mm approach,
2.3 N effort, R2 shape, pressure stiffness and solver. Increasing
effective fingertip μ from 0.780 to 0.975 reduced maximum tracked
patch displacement by **2.819 mm**. This is a single matched
simulation, pending cross-review. The unchanged 12 mm gate now
has 2.039 mm margin. The manual blanket lifts do not measure this
displacement or establish the coefficient of any physical covering.

| Short measurement | Original | Friction alone |
|---|---:|---:|
| Tracked displacement, mm | 12.781 | 9.961 |
| Minimum of highest point's rise through Hold, mm | 73.858 | 75.192 |
| Minimum mass raised ≥25 mm during Hold | 35.93% | 38.10% |
| Weaker pad minimum through carry, N | 1.388 | 2.092 |
| Weaker pad minimum during 350 ms Hold, N | 2.121 | 2.171 |
| Final opening, mm | 35.854 | 35.866 |
| Withdrawal, mm | 85.112 | 85.128 |
| Residual load, N | 0 | 0 |

[Independent readback](results/cxcloth19_fricshort_full_audit.json)
matched all 449 frames and 172 blocks. Bilateral pressure persisted
for 480/480 final grip checks, 6,120/6,120 carry exchanges and
1,400/1,400 hold exchanges. No lower contact force, monitor event
or unresolved release. Lower lift and drag were 0.482 and 0.167 mm.
The lowest cloth point stayed 1.262 mm above the work surface.
Settled speed was 0.00391 mm/s. The closest sampled heel and
insert end margins across 264 loaded finger frames were 6.483 and
3.317 mm. These support keeping the replaceable cap in consideration.
The model omits adhesion, so even this release cannot rule out
sticking to an actual covering.

[Device readback](results/cxcloth19_fricshort_full_usage.json)
and [job chain](results/cxcloth19_fricshort_full_jobs.json) cover
24,519 new exchanges from the signed grip. Fixed 1:7 throughout.
**114/114 full fresh minutes qualified**, with positive worker
samples every minute. The 1,471,140 new shell substeps took
6,897.65 s, 213.28/s. The guard took 7,077.33 s, 207.87/s, or
7,377.61 s with admission, 199.41/s. Worker SM averaged 3.29%
over 3,940 returned fresh samples, peak 6%, longest sample gap
15.00 s. Peak worker memory 192 MiB, minimum free 7,254 MiB.
CPU peak 79 °C, p95 54 °C, GPU peak 48 °C. The separate native
frame and pressure reader needed 129.92 s after admission and
peaked at 70 °C. It independently reconstructs the coupled
measurements and earns no additional simulated steps.

This is the first matched higher-lift success on Short with the
original aim. The [lower lift](results15.md) and [inboard
grip](results17.md) remain separate controls. Keep Long as the
required transfer test and the prior four failures intact.

## Compliance alone on Short · full failure

[Reducing pressure stiffness](results/cxcloth19_softshort_full.json)
at unchanged μ gave 480/480 initial checks, but the pads collided
at 11.45 s. Maximum overlap was 0.05735 mm. The [independent
read](results/cxcloth19_softshort_full_audit.json) matched all 449
frames. Only 549/6,120 carry exchanges and 0/1,400 Hold exchanges
retained opposed pressure. No mass reached the hold criterion.
Highest point rise through Hold fell to 0.001 mm. The 67.702 mm
tracked displacement includes the tool leaving the material behind.
The lowest cloth point stayed 1.457 mm above support. Lower load was
zero. A 35.861 mm opening, 85.344 mm withdrawal and zero tail force
after losing the grip give no controlled-release credit. All four
failures stand, covering collision, pairing, lift and slip.

[Worker measurements](results/cxcloth19_softshort_full_usage.json)
and [job history](results/cxcloth19_softshort_full_jobs.json) cover
1,471,140 fresh substeps in 1,954.20 s, 752.81/s. The guard took
2,132.00 s, 690.03/s. Including admission it took 2,432.17 s,
604.87/s. All 32 complete minutes qualified. CPU peak 82 °C,
p95 58 °C, GPU peak 55 °C, peak worker 192 MiB. Fresh SM mean
11.97% across 1,893 samples, peak 25%, longest gap 7.00 s.
The independent CPU read took 94.05 s after admission and peaked
at 73 °C. Adaptive GPU wall rest advanced from 7 to 5, 3, 2 and
1 under the same 1:7 CPU guard. The fastest segment measured
1,232 fresh steps/s. The rate with admission was 3.03 times
that on the fixed high-friction run. The cloth states differ,
so this ratio does not isolate scheduling cost.

## Combined change on Short · full pass

The [combined trial](results/cxcloth19_wrapshort_full.json) kept
opposed loads for 480/480 final acquisition, 6,120/6,120 carry and
1,400/1,400 hold checks. The [449-frame review](results/cxcloth19_wrapshort_full_audit.json)
found no monitoring event, lower contact or tail load. Minimum
paired force was 1.976 N through carry and 2.124 N through the
350 ms hold. The minimum highest-point rise was 74.916 mm, mass
fraction raised 38.10%, lowest cloth height 1.259 mm above the
counter and slip 10.386 mm. Final gap 35.862 mm, withdrawal
85.126 mm. Among 264 loaded finger samples, minimum heel and
insert-end clearances were 6.675 and 3.265 mm.

Friction alone retained a 0.425 mm larger slip margin. Both passed
at the higher motion. Compliance alone lost the garment. The
combination's effective μ times pressure stiffness equals the
original product, yet they gave different outcomes. A single
static shear-capacity number cannot rank the resulting motions.
Prefer the friction-only intervention for transfer testing. All
results describe one known setup, with no material calibration.

[Worker](results/cxcloth19_wrapshort_full_usage.json) and [job
history](results/cxcloth19_wrapshort_full_jobs.json) measured
1,471,140 fresh steps in 1,973.78 s, 745.34/s. The guard took
2,150.13 s, 684.21/s, or 2,450.34 s with admission, 600.38/s.
The earlier interrupted admission produced zero steps. All 32
complete fresh minutes qualified. Mean SM 11.93% over 1,970
samples, peak 25%, longest gap 8.60 s, peak allocation 192 MiB.
CPU peak 81 °C, p95 58 °C, GPU peak 56 °C. The independent frame
audit took 97.69 s after admission and peaked at 71 °C.

## Friction transfer to Long · 21 December UTC

**Full pass on the original higher motion.** The [resumed run](results/cxcloth19_friclong_full.json)
kept the broad R2, initial 36 mm opening and 2.3 N command. Only
effective fingertip traction changed relative to revised Long. The
[independent read](results/cxcloth19_friclong_full_audit.json)
verified 172 contiguous blocks, 34,201 exchanges and all 449 frames.
There were no events. The two fingers stayed loaded on 480/480
acquisition, 6,120/6,120 carry and 1,400/1,400 hold checks. Minimum
paired force was 1.959 N in carry and 2.194 N in the 350 ms hold.

The highest point stayed at least 75.889 mm above its starting
reference during hold. The raised mass fraction was 30.17%. Peak
tracked slip was **7.161 mm** against 12 mm. Minimum cloth height
1.267 mm above the counter. No lower load. Residual load was zero,
final opening 35.894 mm and withdrawal 85.147 mm. The 265 loaded
finger samples left at least 5.625 mm to the heel boundary and
11.423 mm to the insert end. These clearances describe the
simulated contact region. They do not specify an edge tolerance.

| Higher lift | Revised control, slip | Friction alone | Hold samples retained, control → friction | Final result |
|---|---:|---:|---:|---|
| Short | 12.781 mm | 9.961 mm | 1,400 → 1,400 | Fail → pass |
| Long | 67.700 mm | 7.161 mm | 0 → 1,400 | Fail → pass |

Higher effective friction at the original stiffness now passes both
known patterns. The [four original failures](results15.md) remain
0/4. In the separate face study three of four interventions passed.
Softer contact alone failed on Short. The [additional combined Long
grip](results20.md) has acquisition evidence only. Prioritize a
replaceable flush high-friction face and check both sticking and
marking. The uniform simulated law cannot select a material, explain
uncontrolled manual effort or validate a taped edge.

### Continuity and cost

The [two recorded attempts](results/cxcloth19_friclong_full_jobs.json)
include the owner travel stop after 800 new exchanges. Its incomplete
sampler earns no qualification. The return worker restored 10,482
exchanges from 53 blocks and first advanced tick 48,001. The complete
motion retained 628,920 prior substeps and added 1,423,140. No replay
credit. The two worker intervals together cost 7,549.00 s without
admission or downtime. The old and new counters are separate.

The [return PID](results/cxcloth19_friclong_full_usage.json) averaged
3.23% reported SM across 3,569 fresh samples, peak 6%, longest fresh
gap 10.80 s and peak allocation 166 MiB. The full worker sample gap
including restoration was 135.52 s. Fresh timing was 6,926.73 s,
205.46 substeps/s. Including restoration and checks, 7,115.03 s,
200.02/s. With cool admission, 7,415.31 s, 191.92/s. Fixed 1:7.
All 115 complete fresh minutes passed. CPU package peak 75 °C,
p95 54 °C and GPU peak 47 °C. No counter increase. The separate
CPU reader took 134.81 s after its own admission and peaked at
60 °C. No timing comparison across different textile states
establishes the effect of the clock cap.
