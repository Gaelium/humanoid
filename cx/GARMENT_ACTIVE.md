# cxdual02 · Prospective recovery timing after one isolated sample

Keep all [existing terms](GARMENT_LOAD.md), including the
unchanged numerical worker, independent receipt, CPU budget,
admission, stops, maintenance and service holds and fixed
1:1 maximum. The [aborted wall trial](DUTY_STOP.md) disallows
any faster setting. This addendum applies only to subsequently
launched device runs starting with short1 Grip. No scheduling
change to the current native job or to its recovery study.

## Rationale and measurement

All three original attempts dropped to 1:7 after an isolated
83 °C package sample. The slow schedule recovered at most two
steps. The [shadow replay](results/cxdual02_shadow.json)
reproduces every original change and simulates the proposal
under the same observed samples. Attempt two could have returned
to 1:1 after 541 s. In attempt three the second 83 °C warning
would have immediately forced another drop. No simulated change
earns thermal or performance credit. Regenerate the schedule
with `python -B -s -m cx.garment_shadow`.

## Decision rule

An alarm still immediately selects 1:7. Shorten recovery only
if the trigger was a single ≥83 and <85 °C package sample from
the qualified 1:1 setting, with ≤70 °C on both sides within
150 ms each. Require all three samples to have worker ≤65 °C,
GPU ≤60 °C and free memory ≥3,072 MiB. Disallow early recovery
if another alarm occurred within 1,800 s, samples are sparse,
the window p95 exceeds 70 °C, or the original 30-window penalty
applies.

Discard the alarm window. Require two consecutive complete
60 s cool windows under the original criteria before restoring
one step. Require one more complete cool window per subsequent
step, with every original change of state and hold still in
force. Any nonqualifying recovery minute ends early eligibility.
Retain the slow rule and all new drops. An interruption calls
for explicit review each time. Keep the original instructions
for CPU readback. Use `bash cx/garment_active.sh run grip short1`
and then the registered order and resume flags. A policy receipt
and the full window evidence distinguish these runs. Count all
stops. Do not attribute performance differences across garments
to timing alone. Check delivered pace, native duty and new
thermal events at every completion.
