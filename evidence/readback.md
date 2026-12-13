# Separating drive delay from sensor delay

G8e corrects the timing interpretation of the [single-frame trials](sight.md)
and [near-wall trials](sides.md). All commands retain their original
20 ms delay and loss sequence. The added delay is four 5 ms samples
between observing aperture, touch strips and wrist normal force and
using those readings. Encoder and jaw loops remain local.
Both versions have the same scene, initial robot, observation,
planned route and refusal rules. No retries or interventions.
The three development groups share starts. Do not pool the rates.

![Observed table load under the two readout schedules](figures/readback.svg)

## Completion and contact

| Input | Requests | Moved | Wrist feedback | Final states changed | Completed, local → delayed | >10 N, local → delayed |
|---|---:|---:|---:|---:|---:|---:|
| E · Known scene | 75 | 70 | 8 | 8 | 63 → 63 | 0 → 0 |
| A · One frame | 75 | 69 | 8 | 8 | 54 → 54 | 2 → 2 |
| A · One frame with sides | 75 | 64 | 8 | 8 | 60 → 60 | 0 → 0 |

Individual acceptance changed on 0 of 225 matched requests.
All 179 executed
pairs without wrist regulation produced identical final states.
Every numeric metric outside the sensor record also matched in
those pairs. The wrist loop can change landing motion on the
plate and bowl. The largest absolute change in peak excess was
5.467 N for the bowl on
`readback-0025-498e4967` (3.406 to 8.872 N).
The largest absolute drift change was 0.004 mm
on `readback-0100-c47aaa95`. Forces are 200 Hz samples above static
weight on the spoon, plate and bowl. No continuous force bound follows.

## Do the strips and aperture detect loss?

Use the original physical scoring windows and count only executed
requests. A warning is a diagnostic. It does not change this policy.
A missed alert has physical loss with no corresponding signal.
A false alert is a signal without loss in the same scoring window.

| Input | Readout | Target | Executed | Detected | Missed | False | Correct clear |
|---|---|---|---:|---:|---:|---:|---:|
| E · Known scene | local | retention | 70 | 0 | 0 | 0 | 70 |
| E · Known scene | local | release | 70 | 0 | 0 | 0 | 70 |
| E · Known scene | local | drift | 70 | 0 | 1 | 0 | 69 |
| E · Known scene | delayed | retention | 70 | 0 | 0 | 0 | 70 |
| E · Known scene | delayed | release | 70 | 0 | 0 | 0 | 70 |
| E · Known scene | delayed | drift | 70 | 0 | 1 | 0 | 69 |
| A · One frame | local | retention | 69 | 6 | 0 | 0 | 63 |
| A · One frame | local | release | 69 | 0 | 0 | 0 | 69 |
| A · One frame | local | drift | 69 | 6 | 1 | 0 | 62 |
| A · One frame | delayed | retention | 69 | 6 | 0 | 0 | 63 |
| A · One frame | delayed | release | 69 | 0 | 0 | 0 | 69 |
| A · One frame | delayed | drift | 69 | 6 | 1 | 0 | 62 |
| A · One frame with sides | local | retention | 64 | 1 | 0 | 0 | 63 |
| A · One frame with sides | local | release | 64 | 0 | 0 | 0 | 64 |
| A · One frame with sides | local | drift | 64 | 1 | 0 | 0 | 63 |
| A · One frame with sides | delayed | retention | 64 | 1 | 0 | 0 | 63 |
| A · One frame with sides | delayed | release | 64 | 0 | 0 | 0 | 64 |
| A · One frame with sides | delayed | drift | 64 | 1 | 0 | 0 | 63 |

Closure requires 108 ms of bilateral contact over the last 120 ms.
The carry gate requires contact for at least 90% of the transport.
Retention means both tests passed. The strips do not identify the
contacting body. The aperture test can reject an empty grasp even
when both strips are active. The last 300 ms measure separation.
The drift rows compare the same retention warning to the separate
8 mm motion limit. A sliding object can remain in bilateral contact.
A clear reading is insufficient evidence of placement or task completion.
No physical latency, sensor noise or safety response has been validated.

[All paired inputs and outcomes](readback.csv) ·
[All scoring windows and confusion counts](readback_alerts.csv) ·
[Protocol correction](../paper/experiments.md)

```sh
source scripts/env.sh
python -m scripts.readback_report
python -m robot.run replay readback-0025-498e4967
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [sightmove](configs/sightmove.json) | [1](runs/sightmove.0000.jsonl) · [2](runs/sightmove.0001.jsonl) · [3](runs/sightmove.0002.jsonl) | 225 | 181 | 0 | 7 |
| [sidescan](configs/sidescan.json) | [1](runs/sidescan.0000.jsonl) | 75 | 60 | 0 | 4 |
| [readback](configs/readback.json) | [1](runs/readback.0000.jsonl) · [2](runs/readback.0001.jsonl) · [3](runs/readback.0002.jsonl) | 225 | 178 | 0 | 0 |
