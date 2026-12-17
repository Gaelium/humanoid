# cxdual04 · Can a lower ceiling after a single warning improve useful work?

Three long1 invocations reached the CPU package stop, including
one after a 30-minute slowdown. In the fourth, 1:7 restored one
step only as the job ended. A 600-exchange tail averaged 2.29/s.
Keeping the 1:2 maximum used on the short1 and long1 controls,
repeat **exactly the existing steady01 schedule** on the next
long0 pickup. This continues the numerical control at its
previous settings. The low rate prevents promotion. It does
not invalidate the authenticated short1 result or close the
long0 comparison. Preserve the separate incomplete cxdual03 test.

## Separate accounting

The 1:7 CPU-time budget is in series with the wall pacing. CPU
time cannot be accumulated during an idle period and used later.
Retain every temperature, hardware counter, CPU and GPU stop,
load hold, inner GPU pacing mechanism, memory limit, entry
condition and lease. The following policy runs **in replay**.
It affects neither the primary nor the live companion.

Keep the immediate 1:7 warning response. Retain at least 30
complete minutes at 1:7 after anything other than a single 83 °C
CPU sample in an otherwise cool minute. Require at least 1,000
samples, 3 s actual run time, median ≤55 °C, p95 ≤63 °C, worker
≤65 °C, GPU ≤60 °C, ≥3,072 MiB free and no other warning. A
qualification minute for recovery also requires peak ≤82 °C.
Reset the streak on any other minute. Fall by one level on one
minute above the median or p95 target. Never grant more than
one step per three new qualified minutes. Return to 1:2 only
after five such minutes at 1:3 **and** no single warning in
the preceding 30 windows. Limit to 1:3 after one isolated
warning, 1:5 after two and 1:7 after three or more in that
history. No global permanent fallback, no release after a stop.

## Decision before opening long0

Use the entire first long0 Grip invocation. Preserve any abort
as a veto. No replacement launch, sliding window selection or
splicing. Report projected mean wall allowance as the mean of
1/(1+opening rest ratio) over all complete minutes. It is an
upper-level scheduling metric, not measured throughput. Record
the trailing partial interval in the temperature and native
checks. A separate monitored trial may advance only after the
original CPU and numerical audits, ≥10 complete minutes with no
multi-sample warning or high-temperature step, no actual stop,
both package monitors <85 °C, p95 ≤65 °C, feeder ≤68 °C, GPU
≤67 °C, free ≥3,072 MiB, measured CPU ≤12.5%, primary duty
loss ≤2 points and projected mean allowance ≥10% higher. Report
failures at face value even if they occurred while a worker was
suspended. Do not infer actual rates from the replay.

Run `bash cx/garment_live.sh run grip long0` and the original
garment receipts. Use `python -B -s -m cx.device_cool` after
the first launch. A live trial would still require separate
code, guard tests, numerical equivalence and throughput checks
before deployment.
