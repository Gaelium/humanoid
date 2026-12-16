# cxcloth09 · Two-way pressure integration and opposing contact

## Decision and provenance

The [strip study](results08.md) eliminated complete pressure dropouts
above 2 mN in moving numerical controls. It could neither move the arm
under that load nor recruit a lower article. Restore all three textiles,
self-contact and native robot dynamics. Check whether improved pressure
integration survives feedback. Then test inward placement and added
compression separately. A more continuous signal can still accompany
total failure to pick up the sock.

Use the two dry nominal G3 pilelift development controls at
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. Their evidence originated
at `571035aa28a031a524d1b057d56d8bd48e84223e`. Read only the committed
[pilelift](../evidence/configs/pilelift.json) conditions and the original
locally authenticated journals for `pilelift-0000-acd8cae3` (R2) and
`pilelift-0001-2214c8c0` (R8). No reserved seeds, new rooms, physical
operations or cameras. All controllers use scene truth in M mode.
Repeats and time samples from this single stack give no independent
household denominator or reliability interval.

## Fixed controls

Use [the separate worker](coupled_study.py) and unchanged
[checkpoint kernels](../robot/coupling.py). The mobile machine,
rigid XML, initial state and three meshes must match the original.
Use 4 mm nominal pitch, 10,644 inertial vertices, 4 kHz native rigid
updates, 60 Warp steps per update, 10-step refits, fixed accumulation,
128 vertex–face and edge–edge candidates, the same gravity, damping,
penalties, masses, contact thicknesses and friction coefficients as
the archive. No pins or assistance. The original controller closes
from 36 mm at 2.3 N. Preserve motion durations and arm B. Retain
reference refusals, numerical faults and all safety and collision events.

| Name plus radius | Hand sites | Aim from cuff, mm | Compression command, mm |
|---|---|---:|---:|
| nodes | Original 41,883 | 1 | 0.85 |
| stagger | Stagger12 48,153 | 1 | 0.85 |
| aim | Stagger12 48,153 | 5.5 R2 or 11.5 R8 | 0.85 |
| deep | Stagger12 48,153 | 1 | 1.10 |
| both | Stagger12 48,153 | 5.5 R2 or 11.5 R8 | 1.10 |

Use the same [56 mm material focus](coupled_plan.md#inboard-coverage)
for each stagger12 cell. Only hand contact with the leading top faces
changes. Preserve each shape function's total area and all lower sites.
Each hand site carries its own tangential history. The newly allocated
arrays must match the CPU stencil digest before graph capture, pass
the original fixed-sum bound and have zero initial memory. The changed
path uses [target_rows](moving.py) at the named endpoints. Recompute
the program and keep the original joint feasibility gates. No adaptive
choice of offsets, pose corrections or weaker acquisition threshold.

## Gates and order

1. Verify native setup on CPU, including the archived actuator and
   geometry hashes and feasibility of all ten paths. An infeasible
   changed path counts as a refusal. Exercise the exact production
   hand kernel on CPU with the matching four stencils and both
   radii. Use a 0.1 mm overlap, axial relative velocity 0.05 m/s, two
   consecutive elastic shear updates and complete separation.
   Compare against an independent double precision barrel evaluation
   with the independently accumulated shear spring, moment and
   per-vertex forces. Require relative tolerance 0.0005 plus absolute
   5 µN for loads and 0.5 µN·m for moments, force balance within 1 µN
   per component, no load on the opposing end or lower layers, and
   zero shear memory and load after separation. These are unit
   controls before any measured GPU run.
2. Profile `nodes2` through two blocks. Stop after ticks 37,600
   and 37,800 have been saved. This measures 282 live exchanges, not
   an acquisition. Verify a complete restart and proceed through
   first Lift at tick 47,200 only after thermal and storage review.
   For original-site controls require byte-identical reductions over
   the entire overlap with the 33,482 archived exchanges. Require
   identical initial and final rigid hashes, failure flags, event
   timestamps and interfering pair for a completed full control.
   Report any mismatch and stop dependent interpretation.
3. At R2 run `stagger2` through first Lift on the same settings.
   The numerical question uses the fixed 4,978 closure exchanges
   from tick 40,800 through 45,777 inclusive, before the historical
   first mapped pad collision. Count complete inboard dropouts
   ≤10⁻¹² N, ticks above 1 mN, peak and integrated load, and any
   adverse outboard, lower-layer, safety or coverage changes.
   Require at least a 75% reduction of complete inboard dropouts
   versus the paired original, no new monitor events through first
   Lift and a positive sampled coverage margin to claim continuity
   improved under feedback. Increased coverage alone gives no
   physical accuracy or acquisition credit.
4. With the same-radius control and staggered prefix available,
   run the changed paths in order `aim2`, `deep2`, `both2` through
   first Lift subject to the shared resource window. Report every
   attempted cell, including incomplete ones. Compare each factor
   while holding the other fixed. The 8 mm end is a conditional
   replication in the same order, after reviewing stability, elapsed
   cost and headroom. No substitution between radii. A scheduler
   stop leaves unrun cells open. Never transfer a shell state or
   reaction prefix between different cells.
5. Only a cell clearing all original acquisition and early machine
   gates merits priority for a full trial. Complete its controls
   under matched settings. Original failures may also be continued
   for replay and failure footage. The Grip prefix is a diagnostic.
   An acquisition failure is final for that criterion even if the
   continuation later makes contact. Report full attempts and prefix
   diagnostics in separate denominators.

## Motion and task scores

At each 200 Hz observation from 9.55 s until Lift sample the top
positions and velocities before exchange, pad packet and exchange
force. Use [the registered observer limits](pickup.md#time-resolved-instrumentation),
with the actual hand sites for that cell. Separate sustained edge or
body motion ≥4 mm over 20 ms from travel of loaded sites relative to
the pad. Require ≥90% impulse coverage and ≥20 ms of paired valid
intervals to interpret local travel. Preserve both directions and
the lower lift and drag. Mark ambiguous measurements. A different
loaded site can contribute at each time.

At 200 Hz across the active simulation, bound the omitted top faces
by all their vertices against each pad's enclosing box with skin.
Test the post-exchange positions against the start-of-step pad frame.
A nonpositive separation is inconclusive. Withhold localized contact
claims if it occurs. Positive samples cannot exclude unsampled motion.

Keep the full 4 kHz normal histories, first mapped rigid pad contact
and 200 Hz historical [pickup evaluator](../robot/laundry_contact.py).
During the last 120 ms before Lift require both top loads ≥0.05 N in
at least 90% of 24 samples. Also report the corresponding count over
480 exchanges and full Grip occupancy. Preserve 90% bilateral duty
in carry and Hold, minimum 40 mm lift with ≥5% of mass raised ≥25 mm
throughout Hold, ≤12 mm tracked slip, lower Hold load <0.05 N, lower
lift <8 mm and drag <10 mm. Require original release, retreat, settle,
strain, penetration, interlayer, machine, motor and monitor gates.
A numerical exception or early stop cannot earn a full pass. A later
matched mesh refinement and physical benchmarks remain necessary.

## Execution and resumption

Use the accelerated lock (CPython 3.12.16, native MuJoCo 4.1.0, Warp
1.20.1+cu12). One CPU lane for the worker. The supervisor has a
separate lane. Before bulk work check both project roots, monitored
locks, GPU processes, VRAM, temperature and storage headroom. Allow
2 GB JIT and up to 0.6 GB additional local data per full cell.
Keep the 80 GB normal combined target and 20 GB headroom.

```bash
source scripts/gpu-env.sh
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool unittest \
  tests.test_cxcloth_coupled_setup tests.test_cxcloth_coupled_log
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.coupled_study --check
taskset -c 28 nice -n 10 "$GPU_PYTHON" -m cx.cool cxcloth.coupled_study --kernel-check
```

For GPU runs use only the named jobs in [cx.device](../cx/device.py)
through the owner's centralized project scheduler. Its fixed module
is `cxcloth.coupled_study` with the following argument tuples.

| Job | Worker arguments after the module |
|---|---|
| Profile | `--cell nodes2 --max-blocks 2` |
| Resume control to first Lift | `--cell nodes2 --through grip --resume` |
| New comparison prefix | `--cell CELL --through grip` |
| Complete from saved prefix | `--cell CELL --through full --resume` |

For example, after the stated checks each job is a separate supervised
launch. Add `-resume` to a fresh job label only to continue an
interrupted job.

```bash
bash cx/gpu.sh cloth-nodes2-pilot
bash cx/gpu.sh cloth-nodes2-grip-resume
bash cx/gpu.sh cloth-stagger2-grip
```

Require 5,376 MiB free before launch. Keep at least 1,332 MiB free
under the external guard. Abort at 85 °C. The external guard monitors
continuously, including JIT, CPU pauses and teardown. It stops new
submissions at 81 °C and resumes after cooling to 74 °C. Keep the
original device meter and software throttling policy, with internal
checks at least every four newly submitted exchanges. Report the
supervisor logs, rest intervals, GPU and package peaks, setup,
invocation and CUDA timing, restored and new steps separately.

Store data only under `.local/cxcloth/cxcloth09/CELL`. Every 200
ticks after the first sampled boundary flush a new [state
block](coupled_log.py) and link it to an unused name. Blocks include
the reaction segment, full shell and friction state, pickup state,
observer rows and 25 Hz geometry for continuous local rendering.
Keep all partial files and invocation starts. An interrupted stage
takes the same arguments plus `--resume` once, with the same source
and inputs. Verify the full digest chain and reconstruct the original
rigid prefix through those same conditions. Verify the saved state
hash and exact shell clock before any fresh exchange. Count the
prefix once. Never overwrite a completed stage. Keep raw journals,
render states and local telemetry outside Git.
