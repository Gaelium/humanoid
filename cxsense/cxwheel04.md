# cxwheel04 · A drive alarm with time left for a simulated response

**Advance to [cxbrake01](response_protocol.md) only.** The primary
200 Hz digital observer flagged both sustained collisions and
remained quiet on the other 18 actions. The earlier 200 Hz
static test had alerted on all 20 before a valid event.
No action outcome changed during this comparison.

## Results on the same recorded actions

| Rule | Plate alarm, ms | Bin alarm, ms | Timely / 2 | Early / 2 | False / 18 |
|---|---:|---:|---:|---:|---:|
| Original post-step proxy | 5,125 | 5,200 | 0 | 2 | 18 |
| Held digital word | 5,140 | 5,200 | 0 | 2 | 18 |
| Low speed under demand | 5,860 | 6,215 | 1 | 1 | 0 |
| Braked, primary | 5,860 | 6,630 | 2 | 0 | 0 |
| Lift channels alone | 5,860 | 6,630 | 2 | 0 | 0 |

Both positive observations came from lift axes. On these two
cases there is no evidence that the rotational inputs helped.
Changing to a synchronized held word alone left the static
detector unusable. The speed checks reject high demands under
ordinary motion here. With the [registered timing rule](drive_protocol.md),
Braked gained 20 correct classifications and lost zero relative
to the 200 Hz proxy. This counts two **premature** alerts as
incorrect in addition to the 18 false alerts. No attempt is
made to transfer this gain to the earlier 20 Hz comparison.

| Event, ms from start | Plate, room change | Bin, room and item changes |
|---|---:|---:|
| First disallowed geometry pair | 5,835 | 6,205 |
| First sample of sustained sequence | 5,835 | 6,610 |
| Official collision start, backdated | 5,830 | 6,605 |
| Confirmation sample | 5,850 | 6,625 |
| Braked alarm | 5,860 | 6,630 |
| Delay from official start | 30 | 25 |
| Original support margin flag | 6,060 | 6,685 |
| Original traction flag | 6,665 | 6,875 |
| Lead to earlier flag after 5 ms | 195 | 50 |
| Lead to earlier flag after 45 ms | 155 | **10** |

The bin's first contact is 425 ms before Braked. The low-speed
rule triggers 10 ms after that initial contact, which the scorer
does not count as a sustained collision. Keeping both clocks is
important. Avoid inferring an absence of contact before the alarm,
a guaranteed stopping distance or a measured safety margin.
The support flag tracks a simulated margin violation.

## Limits and reproduction

The two collision trajectories informed detector design.
The 18 other actions reuse seven additional requests and two
positive-case scenes with other motion plans. The 20 actions
are dependent development examples from nine requests. Descriptive
95% Wilson intervals treating actions as independent are 34.2–100%
for 2/2 detections and 0–17.6% for 0/18 false alarms. The actual
uncertainty across unfamiliar homes is unknown. The selected
thresholds could miss slow, already loaded or sliding contact.

The [runner](drive_study.py) preserved the original Fable actions
under `9824e719022a6a34198d291a9e92998af14a4aaa` plus the
registered Codex alternatives. It checks the six selected
drive channels across 85,254 observations and regenerates every
archived 20 Hz state check. [Results](cxwheel04.json) contain
the hashes, episode clocks and every decision. Use native
`cxsense.drive_study prefix`, `resume`, then `report` under
`cx.cool --light` after cxwheel03. Run
`python -m unittest tests.test_cxsense_drive_result` on the public data.

The prefix began at `204e202259ae5223a5d2f8aa10a83536624a6a00`.
Four more records completed at
`c5bcdf36dce8fdba985a4fb28259d6c7ea8d1186` before the
[core 20 guard stop](../cx/GPU.md#system-load-and-core-20--cxthermal13).
The last fourteen ran at
`a88705e37eeef3bd4667a27141875c788849b0a8`. All 221 study
input hashes and all twelve earlier telemetry files matched
on restart. Active record CPU time 463.48 s. Including supervision,
rest and the interrupted attempt, the three runs took 4,108.14 s
with 3,629.12 s suspended. Peak CPU 93 °C. The final continuation
reached 92 °C, with unchanged hardware throttle counters.
