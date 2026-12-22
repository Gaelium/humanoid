# cxcloth15 · Public shape and mass variation

The [panel](protocol15.md) changes the upper pattern, mass and
pose without changing the two lower articles. Each controller
pair used the same initial state and pressure sites. Both kept
the registered 1:7 light guard for setup on the CPU. The earlier
nominal pickup and these two new sizes must be counted separately.

## Initial checks

All four planned trajectories passed the native reference checks.
The [verified meshes and kernel results](results/cxcloth15_setup.json)
have 10,317 vertices and 45,611 pressure sites for Short, and
10,718 vertices and 47,741 sites for Long. The lower articles
retain all 37,454 lower sites in each case. The two motions
differ in the approach displacements only. Maximum isolated
barrel force error was 2.82 µN and maximum residual when
summing hand and textile force was 8.67 nN. The tangential
state cleared on separation. No complete pickup is implied.

Run `bash cx/garment.sh check` inside the prepared checkout.
The native reference intentionally hides CUDA and uses Warp on
CPU. Warp can write initialization messages before the JSON.
Read the object beginning with the first standalone opening
brace. The private log and cache paths stay off Git.
This run took 102.03 s with 92.31 s suspended. CPU peak was 77 °C.

The separate [registration](../cx/garment_guard.py) adds only
the four known motion names to the existing supervisors in a
fresh process. Use `bash cx/garment.sh cloth-garment-short0-grip`
for the first device trial, `bash cx/garment.sh audit-grip short0`
for verification, and `cloth-garment-short0-full-resume` followed
by `audit-full short0` after all prefix checks. The other three
motion names follow the schedule. A stopped prefix requires
explicit review before appending `-resume`. Do not restart
a completed stage. The unchanged nominal archive serves only
as a source link on these changed geometries.

## Independent matched reader and film check

The [panel reader](transfer_table.py) authenticates both motion
pairs, every stopped and recovered launch, all scored prefixes,
the final two-way exchange, recorded film length, and the paired
decision. A new result cannot replace the historical R2 control.
Reconcile each private set of logs with
`cxcloth.transfer_table guard records short0 grip` in the native
environment. Repeat for each registered cell in order. Check
the public files with `cxcloth.transfer_table guard panel grip`.
Repeat for full only after all grip audits. Use the existing
storage reservation and CPU 28 at nice 15.

Once the whole panel is scored,
`bash cx/garment.sh cloth-view-short0-full` uses the same guarded
NVIDIA replay with the measured garment geometry, width, length
and mass in the title. Change the cell name for other motions.
Keep the image and video files local. Verify each basename under
the light CPU guard with the modern environment and `cx.film_audit`.
The independent decoder requires 449 complete frames matching
the earlier scored trace. Rendering adds no task credit.

## Grip comparison · 17 December 2026 UTC

The [four verified prefixes](results/cxcloth15_grip_panel.json) contain
9,682 exchanges, 49 blocks and 296 frame slots each. The earlier aim
never loaded the second pad. The revised aim and compression kept both
pads above 50 mN for the entire acquisition window on both patterns.
**The long revised motion also produced a collision.** It cannot pass
the all-events rule even with continuous measured pressure.

| Pattern and motion | Paired of 480 | Pad peak forces, N | First mapped pad contact tick | Monitor event |
|---|---:|---:|---:|---|
| [Short original](results/cxcloth15_short0_grip.json) | 0 | 0.010, 0 | 45,779 | collision at 11.44 s |
| [Short revised](results/cxcloth15_short1_grip.json) | 480 | 2.383, 2.360 | none | none |
| [Long revised](results/cxcloth15_long1_grip.json) | 480 | 0.657, 0.630 | 45,819 | collision at 11.45 s |
| [Long original](results/cxcloth15_long0_grip.json) | 0 | 0.011, 0 | 45,778 | collision at 11.44 s |

None showed a lower-article load during this interval. The
[long original audit](results/cxcloth15_long0_grip_audit.json)
reconstructed the score and geometry in 51.50 s with CUDA hidden.
The [attempt ledger](results/cxcloth15_long0_grip_jobs.json)
preserves three earlier overlap attempts and both
[isolated launches](../cx/HOST_TRIALS.md). Activity fields inherited
from the device guard contain desktop load. Use the sampled worker
statistics in the isolated report for simulation utilization.

Keep all four registered motions. Follow the isolated procedure in
[POSTBOOT](../cx/POSTBOOT.md) and [the frame audit](../cx/HOST_TRIALS.md)
in place of the historical launch instructions above. The grip panel
alone answers neither carry nor return. No hand selection follows.

## Complete pickup and return · 18 December 2026 UTC

**Neither motion transferred successfully to both sizes.** The
[paired result](results/cxcloth15_full_panel.json) is 0/2 original
and 0/2 revised, zero gains, zero losses. Do not advance the hand
based on this comparison. Each independently verified trial has
172 blocks, 34,201 exchanges, 449 complete frames and positive
material coverage. All 136,804 exchanges and 1,796 frames counted
once. There were no numerical substitutions or missing endings.

| Trial and independent audit | Both pads loaded, carry / 6,120 | Hold / 1,400 | Minimum hold height mm | Slip mm | Failures |
|---|---:|---:|---:|---:|---|
| [Short original](results/cxcloth15_short0_full_audit.json) | 0 | 0 | <0.001 | 67.467 | collision, acquisition, pair, lift, slip |
| [Short revised](results/cxcloth15_short1_full_audit.json) | 6,120 | 1,400 | 73.858 | **12.781** | slip |
| [Long revised](results/cxcloth15_long1_full_audit.json) | 550 | 0 | 0.036 | 67.700 | collision, pair, lift, slip |
| [Long original](results/cxcloth15_long0_full_audit.json) | 0 | 0 | 0.047 | 67.467 | collision, acquisition, pair, lift, slip |

Carry includes hold. The 4 kHz paired counts retain the 50 mN
diagnostic threshold. The independent readers also checked all 70
hold samples and seven saved hold meshes for each trial. No lower
layer registered load. The Short revision lifted at least 35.93%
of the article's mass by at least 25 mm through hold. Maximum
lower-article lift and drag were 0.55 mm and 0.12 mm respectively.
Withdrawal cleared 85.11 mm, with a free return. The original gate
still fails by **0.781 mm**. Long lost effective support less than
0.2 s into the lift, after inter-pad collision at 11.45 s.

### Why more force is a poor next experiment

The [material reader](../cx/cuff_slip.py) followed the original
88 Short and 73 Long vertices from the first lift tick. It
authenticated the saved chain through the terminal block, bracketed
the 200 Hz peak using 50 ms checkpoints and reconstructed individual
relative displacements at each available 200 ms TCP sample. The
[unaltered result and fitted components](results/cxcloth15_slip.json)
keep the original, unaligned 90th percentile for scoring.

On Short the 12 mm crossing occurred between 12.55 and 12.60 s,
and the peak between 12.80 and 12.85 s. At 12.80 s the material
centroid had translated by 2.78 mm relative to the hand. The
best rigid rotation was 31.86° and the 90th percentile residual
after rigid alignment was still 10.20 mm. These quantities are
descriptive and do not add as scalars. The patch changed shape
while both finger loads persisted. A single sliding displacement
at the fingertip would miss much of this motion. Long behaved
differently. At 13.20 s its material was 67.62 mm below its
original hand-relative position on average and fitted shape
residual was only 0.09 mm. The hand left it behind.

The next [fixed 44 mm lift](../cx/CUFF_LIFT.md) changes the rise
and the corresponding hold height after the verified Short grasp.
It keeps every gate. Control of the Long cuff needs a separate
solution before lift. Avoid closing the pads against each other.
No material calibration, folding or physical qualification follows.
See [throughput and thermal evidence](../cx/HOST_TRIALS.md).

## Follow-up cxcloth16 · One additional Short pickup and return

The separate [44 mm command](../cx/CUFF_LIFT.md) **passed** with
the unchanged 12 mm limit. The new [complete motion](results/cxcloth16_lift44_full.json)
retained the original 49 blocks through closure. The
[independent audit](results/cxcloth16_lift44_full_audit.json) verified
all 172 blocks, 34,201 exchanges and 449 frames. It found no event,
scalar violation or lower-layer load. This comparison reuses the
original grasp. It cannot demonstrate a second independent acquisition.

| Quantity | Original revised Short | Additional 44 mm command |
|---|---:|---:|
| Peak tracked slip | 12.781 mm | 11.702 mm |
| Held height | 73.858 mm | 49.596 mm |
| Both pads during carry | 6,120 / 6,120 | 6,120 / 6,120 |
| Both pads during hold | 1,400 / 1,400 | 1,400 / 1,400 |
| Full outcome | Slip failure | Pass |

The weaker pad remained at or above 1.423 N during carry and
2.131 N during hold. The raised mass fraction was 22.46%. Lower
layer rise was 1.039 mm, drag 0.021 mm. At release the tail load was
zero, the fingers reopened to 35.857 mm and withdrew 85.150 mm.
This shortened lift has only **0.298 mm** of slip margin. Preserve
all original paired failures. The earlier Long collision predates
this intervention and still requires a change before closure.

The [guarded run](results/cxcloth16_lift44_full_jobs.json) passed 35
complete loaded minutes with 75 °C CPU package peak, 57 °C p95,
61 °C worker peak, 54 °C GPU peak and no throttle increment.
The [worker sample record](results/cxcloth16_lift44_full_usage.json)
covers 1,471,140 fresh shell substeps in 2,134.43 s (689.24/s),
2,304.73 s with setup (638.31/s) or 2,604.78 s with cool admission
(564.79/s). Peak allocation was 192 MiB. The 2,001 fresh-work
worker SM samples averaged 10.02% and peaked at 22%.
Independent CPU verification used 12.13 s of process time, 106.57 s
elapsed plus its own admission. The CPU reader is necessary to
reconstruct the material motion and recompute every gate without
using the GPU solver as its own reference.

The measured CPU share was 4.56%. At 1:2 wall pacing the worker
completed 18,400 exchanges at 919.61 shell substeps/s across
1,200.51 s. Another five eligible cool minutes permitted 1:1
before the final 119 complete exchanges, 1,241.92/s across only
5.75 s. That final rate is too brief for a sustained claim. Mixed
transition intervals remain separate. No manual pacing change,
additional purchase, force change or retuning of the slip definition.
