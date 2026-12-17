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
