# Parallel dynamics of the integrated G8 mug transfer

Can the same GPU model distinguish the immediate effect of a stale
motor command on another household article? Use the authenticated
[table transfer](JOIN.md), including every recorded approach, contact,
carry and release frame. No current or future state from this replay
may enter a live planner. This is a physics test, separate from the
recorded G8 result and the camera-only path comparison.

For each of the 348 recorded states, predict one controller interval
with the recorded motor command. From the second frame onward repeat
from that **same** position and velocity with the preceding recorded
command, 50 ms older. That is one extra tape interval, independent of
the original channel delay and losses. Do not interpolate or recover
missing command history. Map the 695 requests to bitwise distinct
triples and integrate each distinct triple once per batch. Rebuild the
original Fable execution model from the registered hardware and room
and verify against the stored asset and machine hashes.

Use the original [five-millisecond test](RIGID.md). Each forecast
starts at time zero with default solver state and twenty 250 µs steps.
Obtain one independent double precision endpoint per distinct state in
each native version. These two small reference passes are necessary
to measure version-specific contact failures and to check whether the
two commands give distinguishable predictions. They cannot be replaced
by the GPU solver under test. No CPU timing benchmark.

Compare individual GPU predictions against *both* controls with all
the original limits. Apply the same limits again to each pair's two
endpoints within each solver to identify a command-sensitive response.
For each solver report changed responses, including any native
disagreement and missed changes, even when the underlying GPU endpoints
passed. Keep all failures. Test the previously fixed transition and
fixed-support vetoes without tuning on this object. Either forecast's
veto withholds the pair. A CPU disagreement also blocks a joint decision.

Measure whether submitting a whole interval as one CUDA graph improves
useful throughput over twenty single-step graph launches. Preserve the
same reset, transfers, checks at every step and on-device contact
history in both modes. Use full determinism, one warm-up for each
and five alternating pairs. Check coordinates and flags bitwise.
Keep host transfer, synchronization, guard time, actual worker samples,
startup cost and unsampled intervals visible. Count unique states and
work separately from repeats. Retain the original numerical, stability
and 1.5× native speed criteria before any use. These trials cannot
establish end-to-end speed, score a new transfer, validate a controller
response or justify a physical intervention.

Before the mug trials, the [plate comparison](PLATE_CONTACT.md)
passed the predeclared storage-layout check. Use the same dense
Jacobian representation as selected by native AUTO, with all
determinism options and the existing 144-row rejection. Keep CPU
controls and fixture bytes unchanged. The host controls integrate
at most 13,900 steps each. Only the GPU is timed repeatedly.

### Bounded interval capture

Both controls completed all 695 distinct predictions. Initialization
of the GPU graph with twenty copies of the solver stopped at the
2,304 MiB reserve guard. The final sample showed 1,622 MiB free,
5,834 MiB worker allocation, 53 °C package and 43 °C GPU. The guard
took 37.78 s, 337.84 s with admission. Five worker readings averaged
1.2% SM and peaked at 2%. No timed prediction survived. Counter
checks were unchanged and free memory returned above 7,400 MiB.

Replace unrolling with one conditional CUDA graph loop. The original
substep updates a loop flag after checking every world. Start with
zero completed steps and require twenty on exit, the original
per-world 5 ms clocks, all contact and constraint checks and all
numerical comparisons. Reserve 1,536 MiB for the loop's temporaries.
Assign disjoint 256-byte-aligned slices. Keep their backing array
alive until the graph is finished. Reject a capture that cannot fit,
before allocating more. Check headroom before and after reservation
and retain the independent live memory guard. No smaller batch,
reduced scene or alternate acceptance criterion.

## Recorded G8 results · 18 December UTC

The conditional graph fit in 1,314.96 MiB of the 1,536 MiB backing
allocation. The maximum occupied constraint count was 124 per world.
All ten timed forecasts of the 695 distinct states agreed bitwise in
positions, velocities and both vetoes. Each batch contains 13,900
unique world steps. Timing repetitions add no new states or actions.

| GPU submission | Five batches, s | Median batch wall, s | Median CUDA event, s | Measured CPU, s | World steps/s |
|---|---:|---:|---:|---:|---:|
| Twenty graph launches | 6.729 | 1.334 | 0.908 | 0.518 | 10,328 |
| One graph loop | 2.243 | 0.431 | 0.370 | 0.049 | 30,986 |

A 3.10× median batch gain held under the same pacing. The combined
139,000 timed steps across both methods took 8.984 s (15,471/s).
Including setup, readback and validation the guard took 68.04 s
(2,043/s), 368.09 s with cool entry (378/s). The 15 worker samples
during timing averaged 13.07% SM and peaked at 21%. Peak allocation
was 3,122 MiB with 4,332 MiB free, package peak 66 °C, GPU 50 °C.
Setup and warm-up in the worker took 23.61 s. On the independent
control passes, 13,900 steps each took 10.62 s on 3.3.7 and 6.12 s
on 4.1.0 inside their respective guards. These were one-pass controls.
No matched end-to-end timing comparison was made.

### Withhold the joint physics decision

Both CPU versions and both GPU submission paths used the same input
states. All failed endpoint tests were on angular velocity. Four
states exceeded the GPU versus 3.3.7 limit (peak 0.23267 rad/s).
Twelve exceeded the GPU versus 4.1 limit (peak 0.33683 rad/s). Their
union is the same 12 states disputed between native versions (peak
0.33522 rad/s). These occurred at frames 154–158 and 282 with both
command sources. The transition rule referred 49 states, including
all 12, leaving 646 without a measured violation. Referring all
fixed support left 214. Native solver disagreement remains a veto.

For the paired command question, 3.3.7 detected 18 changed responses,
4.1.0 and the GPU each detected 19. Frame 93 gave a different answer
despite acceptable individual predictions. Transition referral alone
withheld 25 of 347 pairs and retained that discrepancy. Adding fixed
support withheld 241, including frame 93. Neither rule can replace
a native decision. Retain the bounded GPU loop for parallel engineering
trials and preserve the original controls, timing and contact limits.
No claim about closed-loop behavior or a new placement.
