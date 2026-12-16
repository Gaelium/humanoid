# cxdual01 · Queue independent laundry contacts on the GPU

After the [plate pilot](DUAL.md), ask how much the 1:7 wall
limit charges for a blocked host thread. Retain the independent
CPU-time limit, commissioning checks and all earlier stops.
Measure on the full-resolution [cxcloth10](../cxcloth/results10.md)
contact operator. The 24 poses are independent trials on fixed
cloth geometry. No robot-to-cloth feedback may be skipped in a
full motion. No new laundry credit is possible in this experiment.

## Methods

Use the original CUDA method with blocking synchronization after
each packet and the same kernels captured in one ordered CUDA
graph. The latter has the 24 inputs resident on the GPU and copies
every reaction, final vertex force, friction memory and numerical
flag into separate device storage before reuse. One batch is
four cells × six packets × 60 contact substeps. Read back the
reactions and flags on every sweep. This is also a test of whether
a larger cell bank can amortize host work. It cannot batch future
feedback from the same motion. Include the cost of uploading
immutable inputs and checking full contact state in total time.

Measure the unchanged method for ≥15 seconds at 1:7, then the
queued method at 1:7. If the latter passes, try 1:5, 1:3, 1:2,
1:1, 1:0.5, 1:0.25 and finally measured CPU time only. Finish
with queued and synchronous 1:7 repeats if all levels ran.
Record changes and preserve the slowest as well as fastest results.
An open wall window never releases the independent 1:7 measured
CPU limit. It permits host time waiting on CUDA while the device
works. The supervisor keeps all mandatory holds, load limits,
counters, shared lock and the earlier complementary abort
thresholds throughout. A controlled test cannot change native
production pacing or the existing device trial history.

## Decision before executing

Run `bash cx/feed.sh` under the same preflight and native admission
requirements as the pilot. Stop before a higher step unless
the previous complete group has ≥12 sweeps, ≥200 observations,
package p95 ≤65 °C and peak <85 °C, GPU ≤67 °C, worker ≤68 °C,
free VRAM ≥3,072 MiB, process CPU ≤12.5% of elapsed time and
bit-identical CUDA reaction output. Stop on an invalid sample.
Retain any partial stages. No automatic retry.

Require all archived CPU contact tolerances and exact CUDA reaction,
final fixed-point force and friction history in the loaded validation
sweeps before and after. Compare activity, process time and
throughput separately. Flag any reduction of >2 percentage points
in concurrent native duty and disclose double counting of desktop
graphics by NVML. Test a setting on the **coupled** solver only
after it produces ≥10% more exchanges/s than the matched queued
1:7 reference, with those gates intact. Do not transfer a contact
microbenchmark speedup directly to the 34,201-exchange simulation.
