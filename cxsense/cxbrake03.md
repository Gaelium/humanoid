# cxbrake03 · Earlier detection and selective arm response

**Continue studying Slow with Proximal.** It was the only one
of five combined policies to [pass the fixed rule](relief_protocol.md)
on both interrupted approaches. The two original side-aware
motions still completed with no alarm and unchanged telemetry.
The two interrupted actions still collided and scored zero.
These are two selected faults from development data. A screening
pass gives no estimate of household reliability.

## Separate causes

The earlier Slow detector fired 10 ms after the bin's first
sampled disallowed contact and 390 ms before the original
official event. Keep its failed timing classification in
[cxwheel04](cxwheel04.md). The delayed channel changed the
applied command after another 45 ms, at 6.260 s. Waiting for
Braked instead delivered it at 6.675 s and left a support
fault. Even with the earlier signal, Settle triggered the
four wrist flags on each approach. Holding the distal targets
instead removed all four. On the plate both alarms fired at
5.860 s and the first modified command arrived at 5.905 s.
Each same-policy pair gave exactly equal observations, commands,
losses, forces, events and final states.

| Scenario | 1 s impulse N·s | Peak N | 1 s contact ms | Full remaining impulse N·s | Support mm | Wheel slip mm |
|---|---:|---:|---:|---:|---:|---:|
| Plate original A | 81.49 | 355.87 | 500 | 2,939.13 | 0.00 | 121.325 |
| Plate Slow + Proximal | 10.94 | 355.87 | 70 | 22.61 | 60.02 | 0.142 |
| Bin original A | 112.68 | 580.96 | 635 | 3,469.87 | 0.00 | 162.406 |
| Bin Braked + Proximal | 33.70 | 580.96 | 420 | 252.79 | 22.38 | 11.762 |
| Bin Slow + Proximal | 4.05 | 163.03 | 440 | 11.99 | 66.92 | 0.108 |

All windows now start at the same original first sampled
disallowed contact, including the bin transient at 6.205 s.
The earlier [cxbrake02 report](cxbrake02.md) used alarm-relative
windows. Values are simulated 5 ms samples. Finer contact peaks
may be missed. The unchanged plate peak occurred too early for
this response to avoid it. The support criterion was 30 mm.

The selected policy still accumulated **18.045 s** of disallowed
contact on the plate and **17.270 s** on the bin over the remaining
horizon. Most subsequent loads were small. Failing to clear the
obstruction is unacceptable for a recovery. Both missed acquisition,
pairing, lift, placement and release. The plate also missed
reorientation. Investigate a bounded withdrawal from remembered
positions and an independent clearance check. Preserve the S
side returns first. No new motion after a stop should count as
recovery without observing the obstruction and verifying the
actual task.

## Audit

The [machine record](cxbrake03.json) binds the six rescored
A results, eight fresh trials, sensor settings and prior
journal digest at `c4f3c53553f5c9a8d5575c32256e9ba73f7cd5cc`.
All six interventions used the registered 45 ms path. The
two S controls were unchanged through the end. The eight
local tapes hold 4,129 frames at 20 Hz. Reproduce with the
guarded native `cxsense.relief_study report` and the linked
private ledgers. Do not launch into an existing trial folder.

Total supervisor elapsed time was 2,149.30 s with 1,950.36 s
rest and a 92 °C peak, including the independently observed
[background pulse](../cx/THERMAL_PERIOD.md#fifth-pulse-result).
The eight jobs reported 195.914 CPU seconds and 347,740 KiB
maximum resident size. Separate verification took 9.77 s
including 8.56 s rest. No throttle counter changed.
