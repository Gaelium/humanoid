# F36i · two hands on bare cloth

![Fold, loose starts and stack paths](figures/twohands.svg)

Both motor models can stack the two flat pieces from center grips
at either opening in this model. Neither completes the half fold
or spreading on either loose drop. These are separate motions,
not consecutive stages of a full laundry routine.

## Equal wrist commands, different closure

The reference uses two arms with 155 mm palms and the same stepped
44 mm ends on an uninterrupted horizontal surface. No grasp joint,
pinning, prepared edge or slot is used. Each slide has 116.33 g
moving mass. The direct guide has 40 g reflected inertia. The
powered cases add a 120 g floating carrier per hand, one sampled
drive with the Staged spring per pair, and the common rack
constraint. These changes are coupled. The comparison cannot
attribute a difference to any one of them.

All 30 commands pass the repeated 200 Hz inverse kinematics check.
Minimum reach margin is 49.20 mm and reference clearance
between finger sets is at least 52.0 mm. Peak joint speed is
71.5% of its limit. The wrists are guided. This omits
wrist tracking error and a moving housing clearance test. Contact
uses Warp at 48 kHz, second-order sampling, 10 mm mesh, friction
0.78 at the fingers and 0.35 at the table. The cloth is a proxy.
The [physical reference](startup.md) leaves material uncertainty.

| Motion | Guide | M1 | M6 | What mattered |
|---|---:|---:|---:|---|
| Flat half fold | 1/2 | 0/2 | 0/2 | Only 36 mm on the direct guide |
| Loose A | 0/2 | 0/2 | 0/2 | One M1 carry loss after a two-hand lift |
| Loose B | 0/2 | 0/2 | 0/2 | The other hand misses on the wider opening |
| Two flat pieces, center | 1/2 | 2/2 | 2/2 | Guide exceeds the speed gate at 36 mm |
| Two flat pieces, leading edge | 0/2 | 1/2 | 1/2 | Both powered grips need 36 mm here |

### Half fold on 240 × 320 mm

At 1.60 s in the 36 mm starts, the second hand still has
13.32 mm (M1) or 13.23 mm (M6) between the faces.
The direct guide shows 3.45 mm. These are rounded section
samples. All four fingers first reach 0.05 N simultaneously at
1.261, 1.608 and 1.605 s for guide, M1 and M6.
By the 3.05–3.35 s hold the powered hands have no sustained
bilateral contact. Their median folded registration errors are
130.00 and 130.00 mm. The guide at 36 mm has
13.16 mm median, 15.27 mm at the 90th percentile
and 1.72 mm median shift of the far half. Test closing
dynamics before changing scene estimation. Also test lifting
from the middle with an explicit change of fold orientation.

### Two loose drops

Case 7 lifts on both sides. At least 0.05 N on both fingers is
maintained for only 30.7% of carry on the first hand.
Lift drift is 15.03 mm against 12 mm. The tracked patch
moves 89.3 mm relative to this hand during carry.
Final projected coverage of 99.92% would hide both failures.
Reversing the drop changes which side loses the fold. No 22 mm
start maintains its grip on either side in the hold.

### Two loose 160 × 280 mm rectangles

The stack starts with the pieces separated on the table. It tests
lifting one and setting it on top of the other. There is no disentangling
or selection from a pile. Each grip has to clear the original contact,
slip, release, receiver displacement, alignment and coverage gates.

| Case | Path | Opening (mm) | Drive | Peak (mm/s) | Slide (mm) | Center (mm) | p90 (mm) | IoU | Ordered | Flags |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|---|
| 18 | Stack center | 36 | GUIDE | 43.3890 | 11.2553 | 0.3999 | 0.7576 | 0.9952 | 1.0000 | jaw_speed |
| 19 | Stack center | 36 | M1 | 22.8072 | 7.1944 | 0.2830 | 0.3198 | 0.9945 | 1.0000 | pass |
| 20 | Stack center | 36 | M6 | 22.4394 | 7.2165 | 0.0457 | 0.0543 | 1.0000 | 1.0000 | pass |
| 21 | Stack center | 22 | GUIDE | 36.2902 | 11.8085 | 0.0184 | 0.0348 | 1.0000 | 1.0000 | pass |
| 22 | Stack center | 22 | M1 | 23.4592 | 11.5778 | 0.0209 | 0.0540 | 1.0000 | 1.0000 | pass |
| 23 | Stack center | 22 | M6 | 22.2106 | 11.5545 | 0.0252 | 0.0352 | 1.0000 | 1.0000 | pass |
| 24 | Stack edge | 36 | GUIDE | 36.2903 | 85.1883 | 181.4678 | 181.4684 | 0.0000 | 0.0000 | lift dwell lost_grasp slide center alignment overlap order |
| 25 | Stack edge | 36 | M1 | 29.8560 | 3.0062 | 13.8047 | 13.9177 | 0.8405 | 1.0000 | pass |
| 26 | Stack edge | 36 | M6 | 30.4500 | 3.0512 | 13.9242 | 13.9284 | 0.8391 | 1.0000 | pass |
| 27 | Stack edge | 22 | GUIDE | 36.2903 | 81.5017 | 180.8470 | 180.8498 | 0.0000 | 0.0000 | lift dwell lost_grasp slide center alignment overlap order |
| 28 | Stack edge | 22 | M1 | 25.2347 | 81.5021 | 181.5169 | 181.5185 | 0.0000 | 0.0000 | lift dwell lost_grasp slide center alignment overlap order |
| 29 | Stack edge | 22 | M6 | 24.1122 | 81.5021 | 181.5161 | 181.5178 | 0.0000 | 0.0000 | lift dwell lost_grasp slide center alignment overlap order |

IoU is projected intersection over union. Ordered is the fraction
of overlap where the underside of the carried piece is at least
1.5 mm above the receiver. At the edge the two powered successes
leave little room to the 15 mm center tolerance. Start mesh and
clock refinement with the center pair at 36 mm, including actual
serial timing and the alternative Early spring.

### What remains open

All four geometric observers are clear on all 30 runs. The final
half-second load is at most 0.0000 N, with at least 104.8 mm
clearance. A release with no prior grip earns no pickup credit.
All 40 powered hand records meet the drive limits. Maxima include
26.92 mm/s shaft, 30.45 mm/s slide and 6.29 N spring.
No retries or interventions. These results say little about seams,
large towels, wrinkled edges, wet dishes or operation on carpet.

[All attempts](twohands.csv) and [120 contact checks](twohands_faces.csv)
preserve flags, individual hand measurements and first geometry events.
Regenerate with `python -m scripts.hands_report`.

## Device measurements

30 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 21,230 readings the device averaged 90.2% utilization.
Maxima were 99%, 63 °C, 33.7 W and 328 MiB for the process.
The whole device used up to 969 MiB. Host worker peak was
1645.4 MiB. The driver reported
73 software and 0 hardware thermal samples.
Recorded guard waits totaled 1.9 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [twohands](configs/twohands.json) | [1](runs/twohands.0000.jsonl) | 30 | 8 | 0 | 0 |
