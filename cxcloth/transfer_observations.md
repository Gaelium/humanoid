# cxcloth15 · Transfer observations on two public sock patterns

[Protocol](protocol15.md) · [Device schedule](../cx/GARMENT_LOAD.md) ·
[Evidence commands](../cx/EXPOSURES.md)

## Short control Grip · 17 December UTC

The nominal R2 motion missed the short cuff. The independent
[CPU replay](results/cxcloth15_short0_grip_audit.json) verified
296 frames, all scores, the chain and all 9,682 feedback
exchanges, with 18.74 mm coverage margin. No paired acquisition
sample reached the original threshold (0/480). No monitored
lower layer reaction. The [original monitor](results/cxcloth15_short0_grip.json)
reported collision at 11.44 simulation seconds. The acquisition
diagnostic cannot score a completed motion. Run all three other
Grip stages, then every complete continuation in the frozen
order. Preserve this collision through the full score.

| Invocation | Prefix restored | Fresh saved | Seconds | Mean GPU | Stop |
|---|---:|---:|---:|---:|---|
| First | 0 | 2,082 | 365.581 | 20.90% | Added package threshold |
| Second | 2,082 | 5,000 | 950.615 | 19.73% | Lease lookup |
| Third | 7,082 | 2,600 | 559.015 | 18.37% | Grip complete |

[All guard records](results/cxcloth15_short0_grip_jobs.json)
and the [independent audit](results/cxdual02_short0_grip_audit.json)
give 5.16 unique saved exchanges/s over 1,875.211 s of device
invocations and **19.56%** mean GPU activity at 14.23 W, including desktop,
import, replay, holds and shutdown. The separate CPU audit took
about 45 s. The waiting time between jobs is outside those
rates. The final solver measurement included 339 software thermal
and 480 power cap samples, zero hardware thermal samples and
102.48 s of internal guard waiting. The inner guard interval may
include outer suspension. Never sum both waits as independent
costs. No firmware controls were changed.

The 83 °C scheduler threshold caused fallback in *each* of
the three invocations after 222–249 s. The bracketing readings
were all 55–63 °C, with workers at 50–53 °C. The last invocation
also saw another high in window eight while already at 1:7.
No new CPU throttle counts. The first launch's 85 °C abort is
a distinct event and remains in the evidence. The second launch
demonstrated adjacent recovery, which was too slow to restore
1:1 before it stopped. The [timing study](../cx/DUTY.md) is
separate from the scored panel. No new physical inference.

## Short revised Grip · 17 December UTC

[Revised](results/cxcloth15_short1_grip.json) acquired the top
cuff for all 480 decision samples versus zero on the control.
No monitor event through 11.80 s, no lower reaction, peak jaw
loads 2.38 and 2.36 N. Collision was recorded only on the
control. The [independent replay](results/cxcloth15_short1_grip_audit.json)
checked 296 frames, 9,682 feedback exchanges, original control
and ≥14.22 mm coverage margin. These are *two correlated
simulations*, one per motion on the same short pattern. The 480
samples do not constitute 480 independent attempts. Both the
target and closure changed. A separate comparison would be
needed to assign their effects. No carry or physical credit.

Both [invocations](results/cxcloth15_short1_grip_jobs.json)
together took 1,230.109 s under the GPU guard (7.87 saved
exchanges/s, 22.94% elapsed mean whole-device utilization,
17.47 W). The initial 1:1 attempt stopped at 88 °C after
7,082 saved exchanges. The reduced 1:2 ceiling finished the
remaining 2,600 at 9.33/s over its loaded interval. Full
invocation activity 21.72%, GPU peak 52 °C, CPU package peak
83 °C. This comparison includes an interruption and differing
work. All controls and the [CPU audit guard](results/cxdual02_short1_grip_audit.json)
are retained. Continue long1, long0, then all four full motions,
even if acquisition failed.
