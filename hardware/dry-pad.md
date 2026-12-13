# Does the real implement compress like the simulation?

This is an unperformed, passive screening test. The [paired wipes](../evidence/wipe.md)
switch from 0/10 to 10/10 when nine normal sliders replace the rigid
sponge underside. Both models are hypothetical. Establish whether a
real household pad could plausibly behave like either one before
changing the wrist. The brush has a separate return-placement problem.

## Cost and setup

Use the existing dry tool, two stiff flat lids or boards, a kitchen
scale, a depth gauge or caliper, and removable masses. Borrow the
equipment where possible. Provisionally allow $0 if available, $10–20
for a simple 1 g scale and $12–20 for calipers if missing. These are
planning ranges. No robot parts, printed jig, purchase or actuation
are required. Keep the original object and support intact.

1. Mark the working face, outline, mass, thickness and sample condition.
   Use a fresh dry baseline. Keep water, solvents and powered tools
   out of the test. Check that the pad lies flat without hand pressure.
2. Center the pad on the lower plate. Set the lightest rigid flat
   cover on the area where a hand transmits load. For a brush, load
   the handle through a centered flat cap and keep the bristle face
   free. Do not let a cap press a dispenser. Stop if any load shifts.
   Report rocking or local crushing as a failed planar assumption.
3. Tare below the sample. Record the cover plus added mass and
   measure the distance between plates at two opposite edges without
   squeezing them. Use a stable scale readout with 2 g or finer
   resolution and repeatable height readings to 0.10 mm or better.
   Check tilt. Reject a reading if opposite changes differ by >0.25 mm.
   If only a ruler is available, screen gross travel and leave the
   stiffness estimate open.

## Five slow cycles

Record at a small preload near 0.3 N, then about 2, 4 and 6 N, then
4, 2 and preload. Use the measured loads, allowing ±0.15 N at each
step. Rough total added masses are 31, 204, 408 and 612 g including
the cover. Support the stack on a stable bench and stay within the
scale rating. At each step measure after 2 s. At each 4 N step
measure again after 10 s. Wait 30 s unloaded between cycles. Repeat
five times, keeping the same orientation. Record dimensions and
timing privately. Use the header below, one row per measurement.

```csv
cycle,branch,seconds,load_g,left_mm,right_mm
```

Use `up` or `down` for branch. Within a cycle define travel as initial
mean plate spacing minus current mean spacing. Let F be the recorded
mass in grams times 0.00981 N/g. For that branch estimate the effective
stiffness between 2 and 6 N as (F₆ − F₂) / (travel₆ − travel₂). Use the
same 6 N turnaround reading for both branches. Nonpositive or
unresolved travel means the simple spring test failed. Keep the
original readings. Separate the hysteresis at 4 N (absolute up versus
down difference at 2 s) from creep (change at constant load from 2 to
10 s) and permanent set (return to preload at 2 s).

## Decision before a wrist build

- The dry sponge hypothesis is 2.2 N/mm. At 2, 4 and 6 N relative
  to 0.3 N preload it predicts 0.77, 1.68 and 2.59 mm of travel.
  The brush hypothesis is 2.45 N/mm in parallel, with respective
  travel of 0.69, 1.51 and 2.33 mm.
- Require all five cycles, a median rising stiffness within 20% of
  the respective assumption, each estimate within 25% of that
  median, maximum 4 N hysteresis and creep ≤0.35 mm, and residual
  set ≤0.25 mm at the end of each cycle. Check the bounds again
  with spacing uncertainty. If a decision changes or an instrument
  falls short, mark it unresolved. These are engineering screens.
- Failure rejects the simple normal spring for the sample. Use the
  observed loading and unloading curves and repeat the same arm
  motions before considering an alternative mounting or wrist.
  If both pass, keep the lower press and prefer the ordinary handle
  for the next manipulation trial. Check brush return after release.
- Even a match only retains a candidate. This setup cannot measure
  high-frequency bounce, damping, contact area, dragging friction,
  contamination or cleaning. A subsequent low-force manual drag
  across a disposable sample surface can check visible lift and
  slip. Record a separate force trace before evaluating the 4 kHz
  predictions. Never credit simulated strokes as physical cleaning.
