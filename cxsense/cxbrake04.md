# cxbrake04 · Which interrupted approaches stay clear?

**Retain PathBack for simulation.** On the plate and bin
approaches, a bounded return toward previous shoulder, elbow
and lift commands prevented prolonged recontact. Raising the
lifts alone failed on the bin. The two altered A approaches
still failed the task. The unaltered side-aware S plans completed
both tasks without alarms. Preserve S as the first choice here.

## Measurements

The same initial contact was present on every A replay. Both
postures submitted the first change 25 ms after the alarm and
delivered that change 45 ms after the alarm. The positive lift
change was 8 mm per arm. PathBack also used signed shoulder and
elbow changes of 14.1–32.6 mrad. Withdrawal started only after
250 ms of settling and used at most 17.45% of normal command
slew. See the [protocol](withdraw_protocol.md) and [signed
clearances, machine events and recorded loads](cxbrake04.json).

| Layout and response | Contact ms | First 1 s impulse N·s | Remaining impulse N·s | Peak N | Minimum late gap mm | Pass |
|---|---:|---:|---:|---:|---:|---|
| Plate Stay | 18,045 | 10.939 | 22.611 | 355.87 | ≈0 | No |
| Plate LiftBack | 70 | 10.939 | 10.939 | 355.87 | 7.13 | Yes |
| Plate PathBack | 70 | 10.939 | 10.939 | 355.87 | 9.30 | Yes |
| Bin Stay | 17,270 | 4.055 | 11.987 | 163.03 | ≈0 | No |
| Bin LiftBack | 16,815 | 4.081 | 12.005 | 163.03 | ≈0 | No |
| Bin PathBack | 25 | 3.721 | 3.721 | 163.03 | 5.61 | Yes |

Contact is the accumulated duration of 5 ms samples with any
disallowed pair, including the initial transient. Impulses
start at first sampled contact. The remaining interval includes
the first second. The minimum late gap covers every 5 ms
sample after one second from alarm through the end, 3,722
plate and 3,397 bin samples per policy. Near-zero values were
slightly negative in the model. The 2 mm gate removes any
dependence on the sign of a numerical residual near zero.

PathBack reduced impulse over the remaining motion by **51.6%
and 69.0%** versus Stay. Minimum support margins were 60.02
and 66.92 mm. Wheel slip changed from 0.142 to 0.151 mm
on the plate and from 0.108 to 0.101 mm on the bin. No new
disallowed pair arose. Importantly, the last PathBack contact
was already 40 or 25 ms after the alarm, before the earliest
changed signal. All responses on each layout shared the same
initial transient. The benefit was preventing **later** contact.
The bin's original scorer ceased to flag sustained collision,
even though the transient remained. Keep both failed outcomes
and both unchanged peaks visible.

The response is based only on command and sensor history
available to the sender. The clearance witness is privileged
simulator geometry for scoring. It cannot authorize continued
movement. No new attempt, no evidence of successful recovery
and no physical safety claim. Test paths with unexpected
obstacles behind the arm, false alarms on clean approaches,
and delayed sensor evidence of remaining load before considering
a retry. These two deliberately chosen failures cannot estimate
a household rate.

## Provenance and cost

Reproduce from `43a9433e97796e87ec350b01ad38f5efbe693f8c` and
the frozen Fable implementation in the prepared checkout.
Follow the protocol in a fresh local batch directory or use
`python -B -s -m cxsense.withdraw_study guard report` with
the existing journals. Keep the original storage guard, one
native worker and 1:7. The public summary can be cross-checked
with `unittest tests.test_cxsense_withdraw_result`. All eight
local tapes contain 4,129 frames in total at 20 Hz. The study
used 199.95 s of action CPU time and 416,216 KiB peak RSS.
The supervised job took 1,715.70 s including 1,512.46 s of
suspension, peak package 84 °C, no counter increment. These
times include simulation. The simulated command path retains
the registered delays. No new hardware or expenditure.
