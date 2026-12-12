# F7a–b · command gate and link availability

A watchdog pass means a correct response under the local rules. A
communication timeout interrupts the job, even when protection works.
Streams use integer milliseconds with loss and uniform integer delay.
The first few messages establish motion before faults are injected.

| Gate test | Correct response | Unexpected restarts |
|---|---:|---:|
| Original | 1300/1300 | 0 |
| Rate comparison | 1200/1200 | 0 |
| 40 seconds | 400/400 | 0 |

## Directed faults in the original streams

Worst time in milliseconds from the fault. Command distances integrate
the output velocity fraction and exclude inertia, slip and brake lag.
The unchecked distance assumes the last 300 mm/s request until the
end of the 1.8 s trace.

| Fault | Pass | Ramp or inhibit | Drive inhibit | Requested mm | Unchecked mm |
|---|---:|---:|---:|---:|---:|
| disconnect | 100/100 | 59 | 139 | 29.85 | 374.70 |
| burst | 100/100 | 59 | 139 | 29.85 | 374.70 |
| chain | 100/100 | 0 | 0 | 0.00 | 374.70 |
| feedback | 100/100 | 0 | 0 | 0.00 | 374.70 |
| deadline | 100/100 | 0 | 0 | 0.00 | 374.70 |
| invalid | 100/100 | 0 | 0 | 0.00 | 374.70 |
| overload | 100/100 | 0 | 0 | 0.00 | 374.70 |
| limit | 100/100 | 0 | 0 | 0.00 | 374.70 |

## Uninterrupted streams

Each cell contains 100 resets. The original and matched short sets run
for 1.8 s. In the matched set the rates share transmission slots and
seeds. The longer test uses new seeds. The 95% Wilson interval covers
40 s service only. These are synthetic streams, with no measurements of
actual Wi-Fi performance or microcontroller execution time.

| Loss | Delay | Original 50 Hz | 50 Hz | 100 Hz | 200 Hz | 40 s at 200 Hz | 95% |
|---|---|---:|---:|---:|---:|---:|---:|
| 2% | 10 ms | 97/100 | 94/100 | 100/100 | 100/100 | 100/100 | 96.3%–100.0% |
| 10% | 10 ms | 47/100 | 44/100 | 100/100 | 100/100 | 100/100 | 96.3%–100.0% |
| 40% | 10 ms | 0/100 | 0/100 | 32/100 | 97/100 | 70/100 | 60.4%–78.1% |
| 2% | 45 ms | 0/100 | 1/100 | 93/100 | 100/100 | 100/100 | 96.3%–100.0% |

Longest disconnect response example `watchdog-0278-804ec00d`.
The [analysis](../scripts/link_report.py) uses every row of the
[watchdog](configs/watchdog.json), [rate](configs/rate.json) and
[sustain](configs/sustain.json) inputs. The shards in [runs](runs)
contain 100 consecutive cases apiece. See the [controller](../native/supervisor.hpp).
