# cxthermal21 · Stop and requalify the host

At 03:56:36 UTC on 17 December 2026, both guards ended their own
workloads. The owner requested a restart checkpoint and no additional
simulation before the laptop restart. All earlier instructions to
continue unattended or launch a companion are suspended through
that restart. After the restart, establish a **fresh** thermal
baseline and demonstrate sustained operation in isolation before
considering concurrency.

## What survived

[Read-only receipt](results/cxthermal21_stop.json), generated
using `python -I -B cx/restart_audit.py` in the original checkout.
The reader selects the first three launches and the first 22
cloth blocks. It remains valid after further results arrive.

* [cxrooms02](ROOMS.md) saved 160/300 runs, 32 per A, B, C, D and J.
  This counts finished requests, including refusals. The 20-case
  diagnostic and next 30 are included once. The latest process
  finished 110 of 250 requests before starting the J sink case
  `J-5902727713605902-same`. It has only a start record in this
  launch. Keep that start. The next original request remains this
  one, followed by 139 more in the recorded order. Never invent
  an outcome or add the interrupted request to the denominator.
* [cxcloth15](../cxcloth/protocol15.md) long0 Grip has three
  stopped launches, 1,882, 2,200 and 200 new durable exchanges.
  The 22 linked blocks cover ticks 37,519–41,800 inclusive.
  The next fresh tick is **41,801**, with 5,400 exchanges still
  required for Grip. No completed long0 Grip score or full carry
  result. Preserve the controller, setup, registration, reaction
  chain, previous scores and all three attempts.
* [cxjoin01](JOIN.md) retains the verified k, s and i table
  triplet, the failed observer start and the matching 348-frame
  recording. [cxjoin02](JOIN_RECOVERY.md), [cxjoin03](INTERACTIONS.md)
  and [cxtwin04](STRIDE.md) were registered. No executions
  of those three series preceded this stop.

## What the sensors show

The native supervisor reported +4 on logical CPUs 10 and 11,
both mapped to physical core 20. Treat this as one shared-core
observation. Do not sum the siblings. The native supervisor
requested rest at 03:56:35.811, saw 87 °C at 36.219, 93 °C
at 36.270 and 36.321, then stopped on the hardware counter
check. The companion requested rest at 36.086, still saw
53 °C at 36.191, then stopped at 93 °C at 36.242. At that
sample GPU temperature was 45 °C, guard and feeder cores
were 48 °C and 7,313 MiB was free. Neither rest state identifies
the process responsible or excludes residual heating. An earlier
process trace cannot identify the process at this incident.

A passive probe detected **one more increment on the same core**
between 03:58:15.869 and 03:58:52.050 UTC, with both simulators
off. Its 145 samples in this bracket reached only 81 °C. Sparse
samples can miss a transient. Inspection and ordinary host activity
continued. The large evidence copy started later. This demonstrates
recurrence without simulation and reinforces the need for the
hardware counters. Process attribution remains unresolved.

The last native invocation was unsuspended for 11.37% of
29,252.08 s. Across the three long0 invocations, time-weighted
whole-device utilization was 22.99%. Net progress was 5.43 saved
exchanges per guard second over 788.56 s, or 2.64/s across the
full 1,620.17 s span including cooling and review. These figures
include setup and reconstruction. Peak worker memory was 192 MiB.
The three stops and the new throttle event preclude a new rate
qualification. Preserve both boot epochs and distinguish cumulative
counters within one boot from new increments on the next.

## Restart protocol

The local checkpoint contains the full command sequence and private
evidence inventory. Begin at `.local/cx01/RESTART.md` in the owner
checkout. Verify the branch, tag, uncommitted work, archive hashes,
observed boot change, topology, locks, storage and runtime versions.
Keep the independent Fable checkout read-only. Use no reserved data.

The following are conservative engineering entry checks for this
incident. They retain all existing thermal, memory, pause, load,
hardware and single-worker protections. Record rejected runs as
well as successful runs.

1. Observe ten minutes with neither simulator active. Record
   per-core and package temperatures, load, thread samples,
   counters, cooling conditions, GPU state and any owner changes.
   Keep gaps and initialization costs. Give no credit to pre-reboot
   cool minutes. Require no increment and five consecutive complete
   cool minutes before the first isolated computation.
2. Start a short, single-worker, guarded native request at the
   fallback pace. Verify the frozen inputs, result, temperatures
   and counters. Extend in bounded steps. Separately verify a real
   CUDA result, then representative guarded GPU mechanics in
   isolation. Stop and inspect every thermal interruption or
   counter increment. Keep the two ledgers separate.
3. Before a concurrent trial, require at least 30 continuous
   measured minutes of useful isolated CPU work and, separately,
   30 minutes with the GPU as the only simulation worker. Require
   intact telemetry, no throttle, no abort, package peaks <85 °C,
   minute p95 ≤65 °C, worker peaks ≤68 °C and five final cool
   minutes. For GPU qualification require peak ≤67 °C and free
   memory ≥3,072 MiB. Include scheduled rests in timing. Idle
   time alone cannot qualify sustained work. Failure means
   stay with low-load work and investigate.
4. The old concurrent lease and clock ended. Validate new lease,
   clock and reader support before any overlap. Do not concatenate
   logs across the reboot, infer missing control windows or edit
   prior evidence. Recheck timing and numerical agreement before
   promoting a rate. Keep comparisons on like clocks and report
   separately every interruption, pause and missing request.

The clock interruption does not change any robotics score, qualify
the hardware, or identify a cause of laptop heating.
