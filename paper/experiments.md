# Experiment registry

## Common rules · 2026-12-12 UTC, before data

Use SI units and fresh seeded resets. Freeze the controller and parameter
ranges before each held-out comparison. Match inputs across strategies.
Exploratory trials guide design only. After iteration take at least 100
fresh random seeds **per task** for initial evaluation. Stratify by assistance,
start, material and evaluation mode. Count any incomplete stage or intervention
as failure. No trimming of hard cases. Log interruptions, solver failures
and invalid fixtures separately and rerun interrupted seeds with a parent ID.
Never discard a failed run on retry. Publish denominators, Wilson 95% intervals,
worst cases and exclusions. Target 95% complete initially, then 99% with
bounded recovery. Neither applies to development sweeps.

M uses exact initial state and feasible references with finite drives and
contact. Validate unloaded motion and joint limits first. E uses the same
references under realistic sampling, noise, delays and disturbances.
A sees deployable observations only. Truth is for scoring. Re-run errors
with known state and feasible feedback before assigning perception or planning
causes. Default recovery budget is one retry, no extra human help, within
twice the nominal duration. Separate conflicts, saturation, slip and heat
from trajectory errors and numerical artifacts.

### F1 · floor tool, prepared start, development

First qualification is a partial stroke, tool between jaws and head on ground.
No claim about retrieval, trigger or parking. Compare one hand with fixed base,
two spaced hands with fixed base, and two with coordinated drive. Keep head
reference identical. Compare the Aha reconstruction with a higher-capacity
candidate. Smooth forward push crossing the transition, reverse, turn at least
10 degrees and return to the starting side. Score the **actual head**.
Run a low drag pilot, then 2, 5, 10, 15, 20, 30, 40 N at nominal geometry.
Repeat on a lighter, freer-swiveling Swiffer including wet pad drag. Vary grip
diameter, friction, articulation and mass in follow-ups. Stress upright and
trailing hose separately. High resistance is an input, measure realized load.

* Stay within 60 mm horizontal centerline error (roughly a quarter head width),
  finish within 40 mm, reach the far side, reverse at least 50 mm, turn at
  least 10 degrees and regain the starting side. Require ground contact for
  ≥98% of the scored interval. Maximum grip displacement 10 mm from settled
  grasp (20 mm reserve on each side of pad). A dropped tool always fails.
* Require wheel longitudinal slip travel ≤30 mm per stroke and conservative
  tip margin ≥30 mm to support boundary. Record out-of-range commands,
  contact with robot beyond fingers, snag exposure, joint peaks, wrist load
  and RMS/assumed continuous rating. Reject sustained duty ratio >1 and
  any hard joint violation. Report peak saturation separately. A cord-free
  scenario cannot establish cable safety.
* Record failures before redesign. Test half timestep and alternate contact
  parameters on paired cases. Treat threshold changes as new protocols.
  Plot every eligible force and strategy. Estimate usable range only from
  passing points, never interpolate through a failure.
* Before recording, plan a wide uninterrupted view showing seam and wheel
  motion, a close contact view and metric overlays. Retain the median path
  error among passing nominal cases and first failure by ascending force per
  featured strategy, plus matched counterexamples. A replay must reproduce
  the outcome and metrics. Preserve originals when recording live.

### F2 · opposing demands, development

Compare reconstructed Aha, strengthened independent SCARAs, independent
Cartesian booms and articulated gravity-loaded arms under identical target
poses, loads, approaches and clearances. Include bearing, wrist, lift,
base and grip limits. Start with a wet plate at a lower rack, full-depth
pressure scrub and a two-hand cloth fold. Do not select actuators or draw
production parts until the limiting motions are screened. Require a feasible
inverse solution, no joint overload, positive grip reserve, available speed,
collision clearance and task-specific accuracy at every waypoint. A
necessary-condition screen cannot qualify a contact task. Register detailed
scene criteria and holdout ranges before those runs.
