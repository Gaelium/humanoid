# cxduty01 · No promotion after an early package cutoff

The [protocol](DUTY.md) required all five groups. The [only
attempt](results/cxduty01_stop.json) ended during the second.
At 00:19:56.605 UTC on 17 December the added 85 °C CPU stop
terminated the job on a 92 °C sample, 2.790 s after finishing
the first group. The faster setting was admitted, with no
complete group at that pace. Preserve the stop and the original
1:1 maximum. Do not estimate a rate for partial work or retry.

The completed group verified all four blocks against cxcloth09
deep8. The 800 fresh exchanges took 48.928 s (16.35/s) at
31.24% mean GPU, 28.79 W, 5.77% of one feeder CPU, 63 °C
package p95, 78 °C peak, and 52 °C maximum GPU. Including
reconstruction, the invocation took 187.01 s (4.28 verified
exchanges/s), averaging 22.48% GPU and 13.83 W. Peak device
worker memory 192 MiB, minimum free 7,287 MiB. The original
native benchmark's unsuspended fraction was 10.13% versus
9.49% in the preceding interval of equal length. The latter
comparison includes changing background load.

At the stop the feeder core was 55 °C and GPU 48 °C. The
supervisor had ordered rest for at least the preceding 156 ms.
CPU hardware counters did not increase. The native observer saw
68 and 66 °C on either side, 56 ms apart. Neither observer
identifies the process that produced this sample. Low average
heat and sparse sampling cannot qualify a faster setting.
A bounded passive observer began afterward. No change to the
original benchmark or to any thermal limit.

Reproduce the receipt locally with `python -B -s -m cx.duty_stop`.
The complete-trial reader deliberately requires five groups.
Keep the aborted receipt separate from any complete rate.
