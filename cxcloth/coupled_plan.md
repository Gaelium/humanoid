# Coupled pile acquisition · proposed implementation

[The moving cuff](results08.md) makes a stronger case for changing
where the hand samples pressure than for changing the hand itself.
Test that one change with freely moving lower articles and feedback
into the arm. Next separate an inward approach from a change in
compression. This proposal guides implementation. The scored campaign
needs a separate registered protocol and guarded launch.

## First decision and controls

1. Keep the unmodified checkout solver runnable. Derive a separate
   worker from [hybrid_pick](../robot/hybrid_pick.py). Check rigid XML,
   material charts, original program, environment, site IDs and live
   reaction stream against the two archived 4 mm pilelift controls.
   Reproduce the original failure before interpreting a change.
2. On the same state, hardware, pose program and material grid compare
   order-two sites against stagger12 on the leading 56 mm of the top
   only. Keep table, interlayer, edge and through-face contact, friction,
   integration rates, fixed accumulation, motor limits and scoring.
   Record arm feedback and both loaded and unloaded material motions.
   Disagreement with the original result, new contact faults or a
   shifted load outside the focus require investigation.
3. At each radius cross the original 1 mm aim and 0.85 mm compression
   with the [proposed](pickup.md) inward aim and extra 0.25 mm of
   compression. Keep 36 mm starting opening and 2.3 N effort. R2 uses
   5.5 mm and R8 uses 11.5 mm for the alternative aim. A [planar
   bound](results06.md#additional-geometric-bound) suggests moving
   inward alone may still give too little load. Check both relative
   slide and material displacement before recommending any change.
4. Separate the acquisition prefix through first Lift from the
   complete movement through release and settling. Keep every refusal
   and failure. A prefix can disprove a required condition or expose
   an unresolved mechanism. Only full attempts can earn pickup credit.
   Before hardware advice repeat the best and its controls at matched
   finer mesh, check sensitivity to site density and validate against
   measured textiles. These are mechanical-mode development starts.

## Inboard coverage

The furthest nominal R8 center with an 11.5 mm aim at the 36 mm
opening is 11.5 + 18 + 8 = 37.5 mm inboard. Allow 2 mm tracking error,
10 mm radius plus skin and 4 mm outward material travel. That gives
53.5 mm even before adding end-cap projection up to 34|axis_x| mm.
A 32 mm focus worked at the original aim. Use **56 mm** for every new
stagger12 arm including the control. This is a nominal design margin.
Rotation, folding, larger transport or other parts of the pad can
exhaust it. Monitor the unrefined region. Retain any case involving
contact there and withhold a localized convergence claim.

On the original 52 × 22 vertex chart, 15 of 51 longitudinal strips
fall in the focus. The prediction is 15 × 42 × 12 = 7,560 sites plus
73 × 43 = 3,139 remaining top sites and 37,454 below. That totals
48,153 versus 41,883, about 15% more. A whole-top check would reach
63,158, just above the previous 1.5× site cap. Recheck the actual
site count and the [sum bound](../robot/reduction.py) before launch.
This change preserves all masses and degrees of freedom. The original
2 mm [material mesh](../robot/coupled_room.py) uses a separate local
window of ±38 mm around the nominal aim. For a later refinement study
extend that window identically across paired arms and rerun its
control. Record the modified mesh separately from historical pileband.

## Runtime and interruption budget

- One CPU core and one CUDA worker for the [accelerated
  lock](../accelerated/requirements.lock). The original [environment
  record](../evidence/configs/pilelift.json) uses CPython 3.12.16,
  native MuJoCo 4.1.0 for the arms, Warp 1.20.1+cu12 for the custom
  shell, Newton 1.9.0 installed, NumPy 2.2.6 and SciPy 1.15.3.
  Native MuJoCo 3.3.7 flex on CPU is a distinct historical control.
  Use 4.1.0 for the CPU setup checks and the paired GPU study.
- Keep 4 kHz rigid exchange and 60 shell steps per exchange. The
  program takes 17.93 simulated seconds including 2,052,060 shell
  steps starting at 9.37975 s. In the [historical
  table](../evidence/coupled.csv) both 4 mm records cover resumed
  tails. The complete 2 mm cases took 1,114 and 1,122 s. Those rates
  suggest ~5.3 minutes to Lift or ~19 minutes to finish, plus setup,
  compilation, new instrumentation and cooling. Profile a short
  prefix first. Log process and guarded wall time separately, CUDA
  event interval, setup, new and replayed ticks, device memory,
  thermal pauses and peak package and GPU temperatures.
- Reserve 3,731 MiB for 10,644 vertices by the original estimate
  plus 64 MiB for growth and 1,280 MiB to keep free. Require at least
  5,075 MiB initially and monitor continuously. Budget 2 GB JIT and
  about 0.6 GB worst-case new local storage per cell for immutable
  restart blocks, 25 Hz render states and reaction journals. Account
  for both workspaces, all environments and existing artifacts.
- Use the centralized Codex supervisor with an exclusive lease and
  independent NVML and CPU package polling through setup and teardown.
  A local accelerator lock alone cannot cover the other checkout.
  Decline concurrent compute clients. Keep the original device guard,
  check between bounded exchange groups, cool at 82 °C, resume at or
  below 77 °C and abort at 85 °C or inadequate free memory. Retain
  the existing earlier thermal-flag responses. Keep telemetry running
  through pauses. The CPU-only launcher hides CUDA and suspends the
  whole process on warm readings.
- Store fresh, linked blocks under the ignored cxcloth campaign.
  Every 200 rigid ticks after the first sampled boundary, preserve
  shell state, friction, material observer, pickup state, reaction
  journal segment and synchronized views. Flush before linking.
  Rebuild the rigid trajectory with the saved reductions as in
  [shell_resume](../robot/shell_resume.py), verify arm and clock
  digests and restore the exact shell before issuing another graph.
  Preserve the prefix on interruption and return to the first missing
  block. Exercise a short forced split before launching the main job.
