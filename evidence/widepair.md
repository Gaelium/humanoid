# F36x · one contact package on seven motions

Four of fourteen completed trials pass. All four stack
flat sheets. No complete fold or loose spread clears
the original gates. Every hand ends clear, including
after failed pickups. These are two slide friction
hypotheses per motion at one resolution. Do not read
the fraction as a probability in a home.

![Where each motion failed](figures/widepair.svg)

## Hardware and setup

Each hand uses the 64 mm stepped contact strip projecting
14 mm from the 104 mm heel. Both M1 drives have Early
springs, nominal center pins, a 36 mm opening and a shared
bus with two command slots. Both cloth and jaws respond
to forces. Targets use known wrist motion and a 200 Hz
feasibility check. The common profile passed the earlier
[single-hand acquisition study](widecloth.md). Here the
model uses two hands, an uninterrupted work surface and
unconstrained sheet dynamics including self-contact at
10 mm pitch, order-two pressure and 48 kHz. No slots,
latches, folding panels, prepared tabs or pickup points.

Only the hard and slide endpoints isolate one change.
Earlier [hand pairs](twohands.md) and center lifts used
narrower ends and different transmission settings. The
[motion table](widepair.csv) identifies their source IDs
and outcomes. All earlier events stay in their own rows.
No retries, interventions, visual policy or physical
plate-and-cloth transfer. The full wrist cover mass is
still under separate [load tests](plateguard.md).

## Contact results

| Case | Motion | Loss | Lift (mm) | Shift (mm) | Hold (%) | Carry (%) | Drive (mm/s) | Face events | Result |
|---:|---|---|---:|---:|---:|---:|---:|---:|---|
| 0 | Edge fold | hard | -0.4 | 85.78 | 0.0 | 0.0 | 32.77 | 0 | dwell lost_fold lift slide alignment incomplete ordering area |
| 1 | Edge fold | slide | -0.4 | 85.78 | 0.0 | 0.0 | 32.76 | 0 | dwell lost_fold lift slide alignment incomplete ordering area |
| 2 | Spread 1 | hard | 41.2 | 85.91 | 0.0 | 0.0 | 40.12 | 3 | jaw_speed face_into_hand slider_speed dwell lost_fold slide covered span ridge |
| 3 | Spread 1 | slide | 73.9 | 56.70 | 100.0 | 53.3 | 24.77 | 5 | face_into_hand lost_fold slide |
| 4 | Spread 5 | hard | 32.8 | 87.45 | 0.0 | 0.0 | 34.04 | 9 | face_into_hand dwell lost_fold finger_penetration lift slide covered span ridge |
| 5 | Spread 5 | slide | 47.7 | 82.99 | 0.0 | 0.0 | 35.47 | 9 | face_into_hand dwell lost_fold finger_penetration slide covered span ridge |
| 6 | Stack center | hard | 61.4 | 11.63 | 100.0 | 100.0 | 26.88 | 0 | Pass |
| 7 | Stack center | slide | 61.5 | 11.62 | 100.0 | 100.0 | 27.27 | 0 | Pass |
| 8 | Stack edge | hard | 52.1 | 3.16 | 100.0 | 100.0 | 33.19 | 0 | Pass |
| 9 | Stack edge | slide | 52.1 | 3.15 | 100.0 | 100.0 | 33.20 | 0 | Pass |
| 10 | Center line | hard | 79.1 | 9.81 | 100.0 | 100.0 | 31.92 | 0 | anchor |
| 11 | Center line | slide | 79.1 | 9.91 | 100.0 | 100.0 | 31.95 | 0 | anchor |
| 12 | Center arc | hard | 79.1 | 9.81 | 100.0 | 100.0 | 31.92 | 0 | alignment anchor incomplete ordering |
| 13 | Center arc | slide | 79.1 | 9.91 | 100.0 | 100.0 | 31.95 | 0 | alignment anchor incomplete ordering |

Lift displays the lower of the two maximum side heights
through hold for the larger sheet. On a stack it is the
minimum clearance of the entire lifted piece. Shift follows
the original nearby material relative to each pair, taking
the worse 90th percentile during lift. Hold and carry show
the lower paired-force fraction. Carry also checks the
longest missed interval. Drive is the larger of motor and
slide speeds. The chart keeps release and withdrawal
independent of any earlier loss. Faces checks geometry
including triangle incursions. Finish includes every gate.

## Failure diagnosis

1. At 1 mm inset from the flat 240 × 320 mm hem, the
   two sides make brief contact around 1.61 s. Neither
   keeps opposing contact into the hold. Shift exceeds
   85 mm with both wrists lifting away. F44a changes
   support, width, friction and normal command before
   another approach adjustment.
2. Neither loose drop passes. Each has a rejected face
   crossing and a lift-shift miss. In case 3 both grips
   span the hold, but the weaker carry fraction falls
   to about 53%. One case exceeds 40 mm/s. Keep
   [contact limits and first crossings](widecontacts.csv)
   even where final coverage looks good. The other
   [powered cylinders](drumload.md) used a longer wait
   and different contact sampling. F35i matches those.
3. On the separated flat 160 × 280 mm pieces, the center
   route ends 0.05–0.13 mm from target. Its lift shift
   reaches 11.63 mm against a 12 mm limit. The leading
   route reduces shift to about 3.16 mm at the cost of
   13.48–13.49 mm final center error against 15 mm.
   Overlap reaches 91.56% or more, sampled order is
   100% and hand force on the receiving piece is zero.
   These flat starts exclude separation and regrasp
   of an existing fold. Check both margins at 5 mm.
4. A center fold moves both halves by design, conflicting
   with the original 45 mm stationary-half rule. Keep
   that verdict. In the extra orientation-specific score,
   the straight route still has 16.44 and 17.02 mm median
   error against 15 and about 22 mm height against 20.
   It holds the cloth. Test release drag and laydown.
   The arc has additional shape errors.

## Reproduction

Use the [isolated GPU environment](../accelerated/README.md)
and the exact replay line in each attempt. For example,

```bash
bash scripts/gpu-run.sh replay widepair-0000-b0b41fba
bash scripts/gpu-run.sh replay widepair-0006-a69af418
```

With the original logs use `python -m scripts.paired_end`.
The [registered finer inputs](../scenes/widefine.json)
change spacing and integration rate together. Preserve
all 14, including losses and shape failures.

## Device measurements

14 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 10,231 readings the device averaged 90.0% utilization.
Maxima were 99%, 66 °C, 33.2 W and 360 MiB for the process.
The whole device used up to 1001 MiB. Host worker peak was
843.7 MiB. The driver reported
29 software and 0 hardware thermal samples.
Recorded guard waits totaled 0.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [twohands](configs/twohands.json) | [1](runs/twohands.0000.jsonl) | 30 | 8 | 0 | 0 |
| [midfold](configs/midfold.json) | [1](runs/midfold.0000.jsonl) | 12 | 0 | 0 | 0 |
| [widepair](configs/widepair.json) | [1](runs/widepair.0000.jsonl) | 14 | 4 | 4 | 1 |
