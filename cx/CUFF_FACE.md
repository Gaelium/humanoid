# cxcloth19 · Does more fingertip traction retain a fold through release?

A hand can acquire a textile, lift part of it and still lose it.
Keep the original [public pattern panel](../cxcloth/results15.md).
The revised Short acquired and held pressure but exceeded the 12 mm
limit by 0.781 mm. Its tracked patch deformed during lift. The revised
Long exhibited inter-pad contact and then lost support. Use the
original higher motion on both for a controlled comparison. Keep the
separate smaller-lift, inboard-aim and opening experiments independent.

## Fixed interventions

Use every original R2 geometry, mass, actuator, 36 mm opening, 5.5 mm
inboard aim, 1.10 mm nominal compression, 2.3 N effort command, time,
pose, gravity and geometry check. Keep the exact Short and Long stacks
and lower articles. Change only the two fingers' interaction with
textile in the existing Warp hand exchange. All contact sites on
both fingers use the named effective parameters. This bounds a
uniform-face design. It cannot identify the effect of a small local
patch. The rigid collision model, textile elasticity, lower-layer,
floor and self-contact laws are unchanged.

| Pattern | Case | Effective μ | Pressure stiffness N/m³ | Purpose |
|---|---|---:|---:|---|
| Short | short1 | 0.780 | 50,000,000 | Sealed original |
| Short | fricshort | 0.975 | 50,000,000 | Increase friction limit alone |
| Short | softshort | 0.780 | 40,000,000 | Increase contact compliance alone |
| Short | wrapshort | 0.975 | 40,000,000 | Test the combination |
| Long | long1 | 0.780 | 50,000,000 | Sealed original |
| Long | friclong | 0.975 | 50,000,000 | Transfer the same friction change |

The two perturbations separately raise the force ratio or compliance
per unit area by 25%. The combined case preserves μ times pressure
stiffness at fixed indentation under static loading. It can still
change indentation, contact distribution, damping and the gathered
fold. The model ties shear stiffness to half the normal stiffness.
Hold the damping ratio at 0.35. This parameterization describes
effective contact. It gives no durometer or friction assignment to
PLA, tape, silicone, nitrile rubber, urethane or silk. Manual lift
observations supply a design direction only. See the
[replaceable face study](../hardware/cx_gripper/FACES.md).

## Controls before motion

* Require the original signed pattern setup and results. Rebuild
  the complete original input first. Match the original asset,
  material, stencil, initial-state and command digests. Bind the
  distinct hand contact settings in every new registration and
  recheck them against the loaded exchange before use. Keep the
  order-independent integer sum check. Give the barrel observer
  the same stiffness as the hand.
* On CPU run the actual two-step Warp hand operator and the
  independent double-precision calculation in
  [kernel_control](../cxcloth/kernel_control.py). Include force,
  moment, vertex, balance, memory and separation checks at their
  original tolerances. Also test a saturated axial stroke on the
  same barrel, compare the summed tangential load with μ times
  normal load and require shear to clear on separation. This is
  a small numerical control. It rules out an unused friction knob.
  No CPU dynamics queue. A failed control or refused trajectory
  disqualifies the affected intervention.
* Use the existing isolated GPU admission, locks, full thermal
  limits, CPU feeder cap, sample rates, numerical gates, fixed
  accumulation, device and storage checks. Adaptive pacing remains
  limited to qualified full stages. Keep exact block chains and
  review any stop before resuming only a valid prefix. Never reuse
  an acquisition between different contact models.

## Decision before seeing results

Run new grips in table order, then complete the same four motions
in order even after a failed acquisition if numerically valid.
Require independent CPU verification of 296 and 449 frames, 49
and 172 blocks, 9,682 and 34,201 exchanges. Keep every original
[gate](../cxcloth/protocol09.md), including the original **unaligned**
12 mm patch slip maximum, 40 mm minimum held rise, 5% raised mass,
contact duty, lower layers, interference, free separation and settling.
A recovered event later in the motion still counts. No retuning.

Report separately the last 480 bilateral pressure checks, carry
and hold counts, minimum cloth height, peak patch displacement,
hold duration, withdrawal clearance and any residual load or
release failure. Slip includes shape change. A contact that stays
loaded alone cannot pass. Compare each Short condition to the
same sealed original. Compare the combination to both single
changes. Require a new full pass and clean release for a development
gain. Require both pattern passes to advance the common friction
change. A failure on Long keeps the acquisition issue open even
if Short improves. Reuse no trial as an independent repeat.

The Coulomb law drops traction at separation. It cannot predict
sticking after unloading, peel, adhesive transfer, abrasion, surface
aging or a slippery second ply. Keep independent physical validation
open. No new geometry, material selection, hardware operation or
purchase is authorized by these simulations.

### Can the cap cover the relevant contact region?

Before motion, read both original complete recordings. At each
25 Hz frame with at least 1 mN of top load on a finger reconstruct
its upper textile quadrature sites and the actual relative pose of
the heel and strip. Bound the distance to the 44 mm heel and to the
two exposed core end faces. Enclose each 1 mm radius end in a box
at the end of the 64 mm span, then subtract the 2 mm textile radius
from the minimum distance. Count clearances at or below 0.02 mm
as unresolved. Repeat this calculation during the new independent
frame reads. The nearest record gives tick, pad index, heel margin
and side margin in mm. A close site need not carry pressure. Even
a clear sample cannot exclude contact between frames. The 4 kHz
loads and original full slip measure remain authoritative.
