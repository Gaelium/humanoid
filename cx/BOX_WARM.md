# cxbox01 · Separate compilation before dispatch timings

The [first CUDA call](results/cxbox01_stop.json) reached
the CPU compilation message. A partial local CUDA compiler
directory remained with source only. No timed batch started.
The guard aborted at 88 °C package with 42 °C device, 46 °C
on the observed worker, 7,321 MiB free. 43.43 s, 19.49%
whole-board activity, including desktop. No useful GPU
performance claim. During the surrounding 201 ms, the loaded
editor had only two ticks. CPU 26 accounted for 11 ticks
including ten system ticks. The interval also includes
termination and a CPU 28 execution after the sample. Attribution
remains unresolved. Never discard the stop or relax the cutoff.

After manual review and the same admission checks, use a slower
isolated preparation at 1:7 for CPU and GPU compilation, synthetic
stress and one batched mask comparison. Keep cache and binary
work local. Single device lease, 360 s bound, no automatic retry.
Verify the warmup receipts, zero omitted near pairs, package peak
<85 °C, p95 ≤65 °C, worker peak ≤68 °C and no >2 percentage
points native duty loss before any new timed comparison. A second
stop suspends the comparison pending review. Retain all existing
limits. Include all preparations in gross throughput accounting.

Run `bash cx/box_warm.sh`, then `python -B -s -m cx.box_warm_read
warmboxes-ID`. Use the original timing sequence in
[the screen protocol](BOX.md) only on passing. Force the
same verified mask when interpreting the new workload. The
[long CPU panel](BOX_STABLE.md) is its matched geometry source.
