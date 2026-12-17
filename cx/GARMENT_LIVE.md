# cxdual02 · Limit feedback to 1:2 and respond to sustained heat

## Why change the schedule?

The first [short1 Grip](results/cxdual02_short1_stop.json) selected
1:7 at one 83 °C warning after 305 s. Both neighbours (55, 63 °C)
qualified. It restored 1:5, 1:3, 1:2, 1:1 at the ends of minutes
8–11 as designed. The twelfth and thirteenth minute medians
were 55 and 57 °C. CPU package p95 was 63 and 65 °C. The native
observer separately reported a minute with median 57 °C and
p95 66 °C. At 00:55:39.623 UTC it recorded 85 °C during a rest
and the device guard followed 21 ms later with 88 °C, having
requested rest for 102 ms. Its observed worker and GPU were
both 50 °C. No CPU counter increase. The secondary device job
terminated. Intervention cannot be assigned to either worker
or another process. **The schedule restored throughput but
failed the sustained thermal test.** No automatic restart.

The verified prefix comprises 36 contiguous blocks and 7,082
exchanges. Over 781.275 s that is 9.06 saved exchanges/s,
23.65% device activity and −1.81 points primary worker duty.
The full numerical motion and independent readback are pending.
The prefix cannot earn task credit. Do not retry 1:1 on these
garments. Defer the separate cadence experiment at 1:1.

## New schedule

For the remaining short1 Grip exchanges, set 1:2 at entry
and as the absolute upper speed. Retain all [original
terms](GARMENT_LOAD.md) and immediate drops, five-minute
entry, mandatory terminations, measured CPU, service and
temperature holds, and the repeated-drop penalty. Additionally
reduce one step on **one** complete minute with median >55 °C
or p95 >63 °C. Restore at most one step after each five
consecutive qualified cool minutes, requiring p95 ≤63 °C
on top of the original recovery tests. No speed increase
after a single isolated sample beyond this conservative rule.
Do not modify the existing worker, motion or CPU control.

Use `bash cx/garment_live.sh run grip short1 resume` after
review and admission. Require all numerical gates, package
peak <85 °C and p95 ≤65 °C, worker peak ≤68 °C, maximum GPU
≤67 °C, minimum 3,072 MiB free, actual CPU ≤12.5%, no throttle
counter increases, primary duty loss ≤2 points, and ≥5 fresh
exchanges/s while loaded before extending this schedule.
Preserve all stopped attempts. Use original CPU audit and
the same receipt readers under the declared stage order.
Hardware sizing and novel garment conclusions remain open.
