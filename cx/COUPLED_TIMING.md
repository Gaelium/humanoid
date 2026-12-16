# Serial cloth feedback, 16 December 2026 UTC

[Prospective conditions](COUPLED_LOAD.md) ·
[Control](results/cxdual01_shell.json) ·
[Treatment](results/cxdual01_weave.json)

| Matched deep8 comparison | 1:7 | 1:1 |
|---|---:|---:|
| Fresh work, 200 exchanges | 64.83 s | 9.74 s |
| Exchanges/s | 3.09 | 20.54 |
| Shell substeps/s | 185.10 | 1,232.44 |
| Mean GPU activity in fresh work | 14.95% | 37.67% |
| Mean GPU power in fresh work | 12.26 W | 30.27 W |
| Worker CPU in fresh work | 1.08% | 6.00% |
| Imports and fixtures | 29.22 s | 26.35 s |
| Setup and rigid replay | 137.70 s | 115.10 s |
| End checks and exit | 7.92 s | 10.06 s |
| Total elapsed | 239.69 s | 161.27 s |
| Whole observed worker CPU | 6.92% | 10.22% |
| Whole GPU activity | 17.20% | 17.50% |
| Whole GPU power | 9.50 W | 10.29 W |
| Device allocation peak | 166 MiB | 192 MiB |
| Minimum free | 7,313 MiB | 7,287 MiB |
| Peak GPU / worker / package, °C | 45 / 61 / 80 | 50 / 60 / 83 |
| Package p95, °C | 60 | 61 |
| Original native duty before | 10.15% | 10.52% |
| Original native duty during | 9.93% | 10.38% |

**6.66×** more fresh exchanges per second at 1:1. **1.49×**
faster end to end. Each attempt recomputed the entire rigid
trajectory to the same boundary. The treatment spent 141.44 s
before the first fresh exchange. That dominated the whole-job
mean. The 83 °C peak was one sample during setup, 16.3 s in,
with worker 56 °C and GPU 43 °C. Neither launch recorded a new
throttle increment. This timing comparison changes the wall
rest allowance while retaining 1:7 measured worker CPU and
all other holds. The original GPU kernels, host force feedback
and steps are unchanged. Both independently reproduced the
same final chain beginning `7fd24d999056`, all 12,000 new
steps and every monitored comparison with the archived reference.

The 9.74 s treatment contains 183 correlated device polls. NVML
averages include desktop activity, device clocks change with
load and the native workload was not controlled across windows.
The ordered pair supports a longer controlled trial, with no
claim about the mean across garments or final task success. A
checkpoint replay is especially costly on this workload. Keep
the separate native physics and original GPU timing controls.

```bash
python -B -s -m unittest tests.test_cx_coupled_load tests.test_cx_co_run tests.test_cx_feed
python -B -s -m cx.coupled_read shell-4b4a3d5fc7824e43946da6e895cfc53c
python -B -s -m cx.coupled_read weave-f50680de645b407aba4e08c7a9f1e73e
```
